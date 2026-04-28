// Copyright 2026 University of Bologna
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//

use std::io::Write;
use std::time::{Duration, Instant};

use chrono::Local;
use rand::RngExt;

use lora::{self, LoraDevice, Result};

// -- Default values -----------------------------------------------------
const DEFAULT_SF: u8 = 7;
const DEFAULT_FREQ: u32 = 868_100_000;
const DEFAULT_POWER: i8 = 14;
const DEFAULT_PAYLOAD_LEN: usize = 12;
const DEFAULT_WAIT_MS: u64 = 41_000;
const DEFAULT_NBPKT: u32 = 1000;
const DEFAULT_DEV_ID: u16 = 0x0001;

// -- Sync word ----------------------------------------------------------
// 0x34 = LoRaWAN public   -> accepted by the gateway
// 0x12 = LoRaWAN private  -> ignored by the gateway
const SYNC_WORD: u8 = lora::LORAWAN_PUBLIC_SYNC_WORD;

const BANDWIDTH: lora::Bandwidth = lora::Bandwidth::KHz125;
const CODING_RATE: lora::CodingRate = lora::CodingRate::CR4_5; // CR 4/5
const PREAMBLE_LEN: u16 = 8;

// -- Payload idenfitication header --------------------------------------
// Structure: [MAGIC 2B] [DEV_ID 2B] [PKT_COUNT 4B] [random...]
//             0xCA 0xFE   variable     big-endian
const MAGIC: [u8; 2] = [0xCA, 0xFE];
const HEADER_LEN: usize = 2 + 2 + 4; // MAGIC(2) + DEV_ID(2) + PKT_COUNT(4) = 8

// -- Helpers ------------------------------------------------------------

/// Builds the payload with header identifiant + counter + random bytes
fn build_payload(dev_id: u16, pkt_count: u32, total_len: usize, rng: &mut impl RngExt) -> Vec<u8> {
    let mut payload = Vec::with_capacity(total_len);

    // Header : MAGIC (2B) + DEV_ID (2B) + PKT_COUNT (4B)
    payload.extend_from_slice(&MAGIC);
    payload.extend_from_slice(&dev_id.to_be_bytes());
    payload.extend_from_slice(&pkt_count.to_be_bytes());

    // Fill the rest with random bytes
    let random_len = total_len.saturating_sub(HEADER_LEN);
    for _ in 0..random_len {
        payload.push(rng.random());
    }

    // Truncate if total_len < HEADER_LEN (small payload)
    payload.truncate(total_len);

    payload
}

// -- CLI Parameters -----------------------------------------------------

struct CliOptions {
    sf: u8,
    freq: u32,
    power: i8,
    boost: bool,
    payload_len: usize,
    wait: Duration,
    nb_pkt: u32,
    jammer: bool,
    down: bool,
    rx: bool,
    dev_id: u16,
    log_file: Option<String>,
}

#[inline]
fn print_usage() {
    println!(
        r"
Usage: lora_phy [OPTIONS]

Send raw LoRa packets (PHY layer) without LoRaWAN join.
Each payload contains a header [CAFE][DEV_ID][PKT_COUNT]
to identify the end device on the gateway side.

OPTIONS:
    --sf <7..12>        Spreading Factor                (default: {DEFAULT_SF})
    --freq <Hz>         Frequency in Hz                 (default: {DEFAULT_FREQ})
    --power <-4..15>    TX power in dBm                 (default: {DEFAULT_POWER})
    --boost             Enable TX power <2..17> dBm range
    --payload <1..255>  Payload size in bytes           (default: {DEFAULT_PAYLOAD_LEN})
    --wait <ms>         Wait between TX in ms           (default: {DEFAULT_WAIT_MS})
    --nbpkt <n>         Stop after n packets            (default: {DEFAULT_NBPKT})
    --devid <0..65535>  Device identifier               (default: {DEFAULT_DEV_ID})
    --log <file>        Activate CSV logging
    --jammer            Jammer mode: wait=0, infinite loop
    --down              Inverts I/Q for downchirp generation/reception
    --rx                Continuous reception mode
    --help              Print this help message

PAYLOAD FORMAT:
    Bytes 0-1:  MAGIC  = 0xCAFE (fixed signature)
    Bytes 2-3:  DEV_ID = device identifier (big-endian)
    Bytes 4-7:  PKT_COUNT = packet counter (big-endian)
    Bytes 8+:   random data

PYTHON POST-PROCESSING:
    raw = base64.b64decode(pkt['data'])
    is_mine = raw[:2] == b'\xCA\xFE' and raw[2:4] == b'\x00\x01'"
    );
}

fn parse_args() -> CliOptions {
    let mut config = CliOptions {
        sf: DEFAULT_SF,
        freq: DEFAULT_FREQ,
        power: DEFAULT_POWER,
        boost: false,
        payload_len: DEFAULT_PAYLOAD_LEN,
        wait: Duration::from_millis(DEFAULT_WAIT_MS),
        nb_pkt: DEFAULT_NBPKT,
        jammer: false,
        down: false,
        rx: false,
        dev_id: DEFAULT_DEV_ID,
        log_file: None,
    };

    let mut args = std::env::args().skip(1);

    fn parse_arg<T>(k: &str, v: Option<String>) -> T
    where
        T: std::str::FromStr,
        T::Err: std::fmt::Debug,
    {
        v.expect(&format!("{k} value not found"))
            .parse()
            .expect(&format!("invalid {k} value"))
    }

    while let Some(arg) = args.next() {
        match &arg[..] {
            "--sf" => config.sf = parse_arg(&arg, args.next()),
            "--freq" => config.freq = parse_arg(&arg, args.next()),
            "--power" => config.power = parse_arg(&arg, args.next()),
            "--boost" => config.boost = true,
            "--payload" => config.payload_len = parse_arg(&arg, args.next()),
            "--wait" => config.wait = Duration::from_millis(parse_arg(&arg, args.next())),
            "--nbpkt" => config.nb_pkt = parse_arg(&arg, args.next()),
            "--devid" => config.dev_id = parse_arg(&arg, args.next()),
            "--log" => config.log_file = Some(parse_arg(&arg, args.next())),
            "--jammer" => config.jammer = true,
            "--down" => config.down = true,
            "--rx" => config.rx = true,
            "--help" | "-h" => {
                print_usage();
                std::process::exit(0);
            }
            other => {
                eprintln!("Unknown option: {}", other);
                print_usage();
                std::process::exit(1);
            }
        }
    }

    if config.jammer {
        config.wait = Duration::ZERO;
    }

    // Notice user if the payload len is too small to fully contain the header
    if config.payload_len < HEADER_LEN {
        eprintln!(
            "WARN: payload ({} B) < header ({} B) : header will be truncated!",
            config.payload_len, HEADER_LEN
        );
        eprintln!("  Minimum recommended: --payload {}", HEADER_LEN);
    }

    config
}

// -- Main ---------------------------------------------------------------

pub fn main() -> Result<()> {
    let config = parse_args();
    if config.rx {
        continuous_receive(config)
    } else {
        periodic_send(config)
    }
}

fn continuous_receive(config: CliOptions) -> Result<()> {
    let rx_params = lora::Params {
        mod_params: lora::ModParams {
            sf: config.sf.into(),
            bw: BANDWIDTH,
            cr: CODING_RATE,
            low_data_rate_optimize: matches!(config.sf, 11 | 12),
        },
        pkt_params: lora::PktParams {
            preamble_len_in_symb: PREAMBLE_LEN,
            implicit_header: false,
            pld_len_in_bytes: 255,
            crc_on: false,
            invert_iq: config.down,
        },
        rf_freq_in_hz: config.freq,
        output_pwr_in_dbm: config.power,
        sync_word: SYNC_WORD,
        symb_nb_timeout: 0,
    };

    let mut lora = LoraDevice::init(rx_params, false)?;

    println!(".--------------------------.");
    println!("|  lora_phy - RX LoRa PHY  |");
    println!("'--------------------------'");
    println!(
        "  SF{}  |  {:.3} MHz  |  BW=125kHz  |  CR=4/5",
        config.sf,
        config.freq as f64 / 1e6,
    );
    println!("------------------------------------------");

    loop {
        // Blocking reception
        let rx_result = lora.receive_blocking();
        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();
        println!("{timestamp} - RX: {rx_result:X?}");
    }
}

fn periodic_send(config: CliOptions) -> Result<()> {
    let tx_params = lora::Params {
        mod_params: lora::ModParams {
            sf: config.sf.into(),
            bw: BANDWIDTH,
            cr: CODING_RATE,
            low_data_rate_optimize: matches!(config.sf, 11 | 12),
        },
        pkt_params: lora::PktParams {
            preamble_len_in_symb: PREAMBLE_LEN,
            implicit_header: false,
            pld_len_in_bytes: config.payload_len as u8,
            crc_on: true,
            invert_iq: config.down,
        },
        rf_freq_in_hz: config.freq,
        output_pwr_in_dbm: config.power,
        sync_word: SYNC_WORD,
        symb_nb_timeout: 0,
    };

    let toa = lora::compute_time_on_air(
        tx_params.mod_params.sf,
        tx_params.mod_params.bw,
        tx_params.mod_params.cr,
        tx_params.mod_params.low_data_rate_optimize,
        tx_params.pkt_params.preamble_len_in_symb,
        tx_params.pkt_params.pld_len_in_bytes,
        tx_params.pkt_params.implicit_header,
        tx_params.pkt_params.crc_on,
    );
    let tx_timeout = toa * 2 + Duration::from_millis(100);

    // -- Init radio - no join, no LoRaWAN, direct PHY --
    let mut lora = LoraDevice::init(tx_params, config.boost)?;

    // -- Display --
    println!(".------------------------------------.");
    println!("|  lora_phy - TX LoRa PHY (no join)  |");
    println!("'------------------------------------'");
    if config.jammer {
        println!("  WARN: JAMMER MODE (infinite loop, wait=0)");
    }
    println!(
        "  SF{}  |  {:.3} MHz  |  {}dBm  |  {}B payload",
        config.sf,
        config.freq as f64 / 1e6,
        config.power,
        config.payload_len
    );
    println!("  BW=125kHz  |  CR=4/5  |  sync={SYNC_WORD:#04X}  |  CRC=on",);
    println!(
        "  DEV_ID={:#06X}  |  MAGIC=0x{:02X}{:02X}",
        config.dev_id, MAGIC[0], MAGIC[1]
    );
    println!(
        "  ToA={} ms  |  timeout={} ms  |  wait={} ms",
        toa.as_millis(),
        tx_timeout.as_millis(),
        config.wait.as_millis()
    );
    if !config.jammer {
        println!("  Stopping {} packets", config.nb_pkt);
    }
    match &config.log_file {
        Some(f) => println!("  Log: {}", f),
        None => println!("  Log: disabled"),
    }
    println!(
        "  Header: [CAFE][{:04X}][pkt_count_4B][random...]",
        config.dev_id
    );
    println!("------------------------------------------");

    // -- CSV file --
    let mut file = config.log_file.as_ref().map(|path| {
        std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .expect("Unable to open log file")
    });
    if let Some(ref mut f) = file {
        if f.metadata().map(|m| m.len() == 0).unwrap_or(true) {
            writeln!(
                f,
                "event,timestamp,dev_id,pkt_count,sf,power_dbm,freq_hz,\
                 payload_len,toa_ms,tx_duration_ms,status,payload_hex"
            )
            .unwrap();
        }
    }

    // -- TX loop --
    let mut rng = rand::rng();
    let mut pkt_count: u32 = 0;
    let mut tx_fail_count: u32 = 0;

    loop {
        if !config.jammer && pkt_count >= config.nb_pkt {
            println!(
                "==> {} packets sent ({} tries), stopping.",
                config.nb_pkt, tx_fail_count
            );
            break Ok(());
        }

        pkt_count += 1;

        // Build payload with header identifier
        let payload = build_payload(config.dev_id, pkt_count, config.payload_len, &mut rng);

        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();

        // Blocking transmission (wait TxDone on DIO0)
        let tx_start = Instant::now();
        let tx_result = lora.transmit_blocking(&payload, tx_timeout);
        let tx_duration = tx_start.elapsed();

        let status = match &tx_result {
            Ok(()) => "OK",
            Err(e) => {
                eprintln!("  WARN pkt #{}: {}", pkt_count, e);
                tx_fail_count += 1;
                "FAIL"
            }
        };

        println!(
            "[pkt #{:>5}] {} | dev=0x{:04X} | TX {:>5}ms | {}",
            pkt_count,
            timestamp,
            config.dev_id,
            tx_duration.as_millis(),
            status
        );

        // Log CSV
        if let Some(ref mut f) = file {
            let hex: String = payload.iter().map(|b| format!("{:02X}", b)).collect();
            writeln!(
                f,
                "TX,{},0x{:04X},{},{},{},{},{},{},{},{},{}",
                timestamp,
                config.dev_id,
                pkt_count,
                config.sf,
                config.power,
                config.freq,
                config.payload_len,
                toa.as_millis(),
                tx_duration.as_millis(),
                status,
                hex
            )
            .unwrap();
            f.flush().unwrap();
        }

        // Inter-packet delay AFTER TxDone confirmation
        if config.wait > tx_duration {
            std::thread::sleep(config.wait - tx_duration);
        }
    }
}
