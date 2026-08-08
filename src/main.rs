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

mod cli;
mod error;
mod log;

use std::process::ExitCode;
use std::time::{Duration, Instant};

use chrono::Local;
use rand::RngExt;

use cli::{CliOptions, Mode};
use error::Error;

// -- Sync word ----------------------------------------------------------
// 0x34 = LoRaWAN public   -> accepted by the gateway
// 0x12 = LoRaWAN private  -> ignored by the gateway
const SYNC_WORD: u8 = lora::LORAWAN_PUBLIC_SYNC_WORD;

const BANDWIDTH: lora::Bandwidth = lora::Bandwidth::KHz125;
const CODING_RATE: lora::CodingRate = lora::CodingRate::CR4_5; // CR 4/5
const PREAMBLE_LEN: u16 = 8;

// -- Payload identification header --------------------------------------
// Structure: [MAGIC 2B] [DEV_ID 2B] [PKT_COUNT 4B] [random...]
//             0xCA 0xFE   variable     big-endian
const MAGIC: [u8; 2] = [0xCA, 0xFE];
const HEADER_LEN: u8 = 2 + 2 + 4; // MAGIC(2) + DEV_ID(2) + PKT_COUNT(4) = 8

// -- Helpers ------------------------------------------------------------

/// Builds the payload with header identifier + counter + random bytes
fn build_payload(dev_id: u16, pkt_count: u32, total_len: u8, rng: &mut impl RngExt) -> Vec<u8> {
    let mut payload = Vec::with_capacity(total_len.into());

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
    payload.truncate(total_len.into());

    payload
}

type Result<T> = std::result::Result<T, Error>;

// -- Main ---------------------------------------------------------------

pub fn main() -> Result<ExitCode> {
    let config = match cli::parse_args() {
        Ok(Some(cli_params)) => cli_params,
        Ok(None) => {
            cli::print_usage();
            return Ok(ExitCode::SUCCESS);
        }
        Err(e) => {
            eprintln!("Error: {e}");
            cli::print_usage();
            return Ok(ExitCode::FAILURE);
        }
    };

    if matches!(config.mode, Mode::ContinuousReceive) {
        continuous_receive(&config)?;
    } else {
        periodic_send(&config)?;
    }
    Ok(ExitCode::SUCCESS)
}

fn continuous_receive(config: &CliOptions) -> Result<()> {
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

    let mut lora = lora::LoraDevice::init(rx_params, false)?;

    log::display_rx_config(config);

    loop {
        // Blocking reception
        let rx_result: Result<Vec<u8>> = lora.receive_blocking().map_err(Error::LoraError);
        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();
        log::display_rx_result(&rx_result, &timestamp);
    }
}

fn periodic_send(config: &CliOptions) -> Result<()> {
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
            pld_len_in_bytes: config.payload_len,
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
    let tx_timeout = toa
        .saturating_mul(2)
        .saturating_add(Duration::from_millis(100));

    // -- Init radio - no join, no LoRaWAN, direct PHY --
    let mut lora = lora::LoraDevice::init(tx_params, config.boost)?;

    // -- Display --
    log::display_tx_config(config, &toa);

    // -- CSV file --
    let mut logger = log::Logger::new(config.log_file.as_deref());

    // -- TX loop --
    let mut rng = rand::rng();
    let mut pkt_count: u32 = 0;
    let mut tx_fail_count: u32 = 0;

    loop {
        if matches!(config.mode, Mode::PeriodicSend) && pkt_count >= config.nb_pkt {
            println!(
                "==> {} packets sent ({} errors), stopping.",
                config.nb_pkt, tx_fail_count
            );
            break Ok(());
        }

        pkt_count = pkt_count.saturating_add(1);

        // Build payload with header identifier
        let payload = build_payload(config.dev_id, pkt_count, config.payload_len, &mut rng);

        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();

        // Blocking transmission (wait TxDone on DIO0)
        let tx_start = Instant::now();
        let tx_result = lora
            .transmit_blocking(&payload, tx_timeout)
            .map_err(Error::LoraError);
        let tx_duration = tx_start.elapsed();

        let status = match &tx_result {
            Ok(()) => "OK",
            Err(e) => {
                eprintln!("  WARN pkt #{pkt_count}: {e}");
                tx_fail_count = tx_fail_count.saturating_add(1);
                "FAIL"
            }
        };

        let tx_record = &log::TxRecord {
            pkt_count,
            payload: &payload,
            timestamp: &timestamp,
            tx_duration: &tx_duration,
            status,
        };

        log::display_tx_record(config.dev_id, tx_record);

        // Log CSV
        logger.log_tx(config, &toa, tx_record);

        // Inter-packet delay AFTER TxDone confirmation
        if let Some(sleep_duration) = config.wait.checked_sub(tx_duration) {
            std::thread::sleep(sleep_duration);
        }
    }
}
