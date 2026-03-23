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

const SF: lora::SpreadingFactor = lora::SpreadingFactor::SF7;

const PAYLOAD: &str = "TEST MESSAGE";

const SLEEP_DURATION: time::Duration = time::Duration::from_secs(3);

fn ldro(sf: lora::SpreadingFactor) -> bool {
    sf == lora::SpreadingFactor::SF11 || sf == lora::SpreadingFactor::SF12
}

fn transmit(lora: &mut LoraModem) -> ! {
    println!("TRANSMIT");
    println!("--------");
    println!("payload: {PAYLOAD}");
    let params = lora::Params {
        mod_params: lora::ModParams {
            sf: SF,
            low_data_rate_optimize: ldro(SF),
            ..Default::default()
        },
        pkt_params: lora::PktParams {
            pld_len_in_bytes: PAYLOAD.len() as u8,
            invert_iq: false,
            ..Default::default()
        },
        rf_freq_in_hz: 868100000,
        output_pwr_in_dbm: 14,
        sync_word: lora::LORAWAN_SYNC_WORD,
        ..Default::default()
    };
    println!("{params:#?}");

    let mut count: u32 = 0;
    loop {
        print!("Start TX #{count}...");
        let start = time::Instant::now();
        let out = lora.transmit(params, PAYLOAD.as_bytes());
        let duration = start.elapsed();
        print!(" ended in {duration:?}");
        count += 1;
        match out {
            Ok(()) => println!(),
            Err(e) => println!(", Error: {e}"),
        }
        assert!(SLEEP_DURATION > duration);
        thread::sleep(SLEEP_DURATION - duration);
    }
}

fn receive(lora: &mut LoraModem) -> ! {
    println!("RECEIVE");
    println!("-------");
    let params = lora::Params {
        mod_params: lora::ModParams {
            sf: SF,
            low_data_rate_optimize: ldro(SF),
            ..Default::default()
        },
        pkt_params: lora::PktParams {
            pld_len_in_bytes: 128,
            invert_iq: true,
            ..Default::default()
        },
        rf_freq_in_hz: 868100000,
        sync_word: lora::LORAWAN_SYNC_WORD,
        symb_nb_timeout: 26,
        ..Default::default()
    };
    println!("{params:#?}");

    let mut count: u32 = 0;
    loop {
        print!("Start RX #{count}...");
        let start = time::Instant::now();
        let out = lora.receive(params, RxType::Continuous);
        let duration = start.elapsed();
        print!(" ended in {duration:?}");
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
    }
}

fn main() -> Result<()> {
    let mut rx = false;

    for arg in env::args().skip(1) {
        match arg.as_str() {
            "--rx" => rx = true,
            _ => help(),
        }
    }

    let mut lora = LoraModem::init()?;

    if rx {
        receive(&mut lora)
    } else {
        transmit(&mut lora)
    }
}

fn help() -> ! {
    println!("Usage: lora_phy [--rx]");
    process::exit(1)
}
