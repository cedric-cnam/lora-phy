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

// LoRa modem TX example

use std::{env, process, thread, time};

use lora::{self, LoraModem, Result, RxType};

const PAYLOAD: &str = "##### TEST MESSAGE ####";
const SLEEP_DURATION: time::Duration = time::Duration::from_secs(3);

fn transmit(lora: &mut LoraModem, args: Args) -> () {
    println!("TRANSMIT");
    println!("--------");

    println!("payload: {PAYLOAD}");

    let params = lora::Params {
        mod_params: lora::ModParams {
            sf: args.sf.into(),
            low_data_rate_optimize: matches!(args.sf, 11 | 12),
            ..Default::default()
        },
        pkt_params: lora::PktParams {
            pld_len_in_bytes: PAYLOAD.len() as u8,
            preamble_len_in_symb: 8,
            invert_iq: args.invert_iq, // TX uplink
            crc_on: true,
            ..Default::default()
        },
        rf_freq_in_hz: args.freq,
        output_pwr_in_dbm: 14, // min=-4, max=15
        sync_word: lora::LORAWAN_SYNC_WORD,
        ..Default::default()
    };
    println!("{params:#?}");

    let mut count: u32 = 0;
    loop {
        println!("Start TX attempt #{count}...");
        let start = time::Instant::now();
        let out = lora.transmit(params, PAYLOAD.as_bytes());
        let duration = start.elapsed();
        print!("TX ended in {duration:?}");
        count += 1;

        match out {
            Ok(()) => println!(),
            Err(e) => println!(", Error: {e}"),
        }
        if SLEEP_DURATION > duration {
            thread::sleep(SLEEP_DURATION - duration);
        }
        if args.test {
            break;
        }
    }
}

fn receive(lora: &mut LoraModem, args: Args) -> () {
    println!("RECEIVE");
    println!("-------");
    let params = lora::Params {
        mod_params: lora::ModParams {
            sf: args.sf.into(),
            low_data_rate_optimize: matches!(args.sf, 11 | 12),
            ..Default::default()
        },
        pkt_params: lora::PktParams {
            pld_len_in_bytes: 255, // cut RX early
            preamble_len_in_symb: 8,
            invert_iq: !args.invert_iq, // RX downlink
            ..Default::default()
        },
        rf_freq_in_hz: args.freq,
        sync_word: lora::LORAWAN_SYNC_WORD,
        symb_nb_timeout: 6, // if rx single
        ..Default::default()
    };
    println!("{params:#?}");

    let mut count: u32 = 0;
    loop {
        let rx_type = if args.test {
            RxType::Single
        } else {
            RxType::Continuous
        };
        println!("Start RX attempt #{count}...");
        let start = time::Instant::now();
        let out = lora.receive(params, rx_type);
        let duration = start.elapsed();
        print!("Ended RX in {duration:?}");
        count += 1;

        match out {
            Ok(v) => match String::from_utf8(v.clone()) {
                Ok(s) => println!(", received utf-8: \"{s}\""),
                Err(_) => println!(", received: {v:02X?}"),
            },
            Err(lora::Error::CrcError) => println!(", CRC error"),
            Err(lora::Error::RxTimeout) => println!(", RX timeout"),
            Err(e) => println!(", Error: {e}"),
        }
        if args.test {
            break;
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Args {
    pub rx: bool,
    pub invert_iq: bool,
    pub test: bool,
    pub sf: u8,
    pub freq: u32,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            rx: Default::default(),
            invert_iq: Default::default(),
            test: Default::default(),
            sf: 7,
            freq: 868100000,
        }
    }
}

fn main() -> Result<()> {
    let mut args = Args::default();

    for arg in env::args().skip(1) {
        match arg.as_str() {
            "--rx" => args.rx = true,
            "--invert" => args.invert_iq = true,
            "--test" => args.test = true,
            _ if arg.contains("--sf=") => {
                args.sf = match arg.split('=').skip(1).next() {
                    Some(v) => v.parse::<u8>().unwrap(),
                    None => help(),
                };
            }
            _ if arg.contains("--freq=") => {
                args.freq = match arg.split('=').skip(1).next() {
                    Some(v) => v.parse().unwrap(),
                    None => help(),
                };
            }
            _ => help(),
        }
    }

    let mut lora = LoraModem::init()?;

    if args.test {
        transmit(&mut lora, args);
        receive(&mut lora, args);
    } else if args.rx {
        receive(&mut lora, args);
    } else {
        transmit(&mut lora, args);
    }
    Ok(())
}

fn help() -> ! {
    println!("Usage: lora_phy [--rx] [--invert] [--test] [--sf=<N>] [--freq=<Hz>]");
    process::exit(1)
}
