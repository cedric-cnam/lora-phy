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

use std::time::{Duration, Instant};

use lora::{self, LoraModem, Result};

#[derive(Debug, Clone)]
struct Args {
    // pub rx: bool,
    pub invert_iq: bool,
    pub sf: u8,
    pub freq: u32,
    pub power: i8,
    pub period: Duration,
    pub payload: String,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            // rx: false,
            invert_iq: false,
            sf: 7,
            freq: 868_100_000,
            power: 14,
            period: Duration::from_secs(3),
            payload: "##### TEST MESSAGE ####".into(),
        }
    }
}

fn parse_value<T>(arg: &str) -> T
where
    T: std::str::FromStr,
    T::Err: std::fmt::Debug,
{
    match arg.split('=').skip(1).next() {
        Some(v) => v.parse().unwrap(),
        None => help(),
    }
}

fn help() -> ! {
    println!(
        "Usage: lora_phy [--sf=<7..12>] [--freq=<Hz>] [--power=<-4..15>] [--period=<seconds>] [--payload=<string>] [--invert]"
    );
    std::process::exit(1)
}

fn main() -> Result<()> {
    let mut args = Args::default();

    for arg in std::env::args().skip(1) {
        match &arg[..] {
            // "--rx" => args.rx = true,
            _ if arg.starts_with("--sf=") => args.sf = parse_value(&arg),
            _ if arg.starts_with("--freq=") => args.freq = parse_value(&arg),
            _ if arg.starts_with("--power=") => args.power = parse_value(&arg),
            _ if arg.starts_with("--period=") => {
                args.period = Duration::from_secs(parse_value(&arg))
            }
            _ if arg.starts_with("--payload=") => args.payload = parse_value(&arg),
            "--invert" => args.invert_iq = true,
            _ => help(),
        }
    }

    let mut lora = LoraModem::init()?;
    transmit(&mut lora, args);

    Ok(())
}

fn transmit(lora: &mut LoraModem, args: Args) -> () {
    println!("TRANSMIT");
    println!("------------------------------------");

    println!("Payload: \"{}\"", args.payload);

    let params = lora::Params {
        mod_params: lora::ModParams {
            sf: args.sf.into(),
            bw: lora::Bandwidth::KHz125,
            cr: lora::CodingRate::CR4_5,
            low_data_rate_optimize: matches!(args.sf, 11 | 12),
        },
        pkt_params: lora::PktParams {
            preamble_len_in_symb: 8,
            implicit_header: false,
            pld_len_in_bytes: args.payload.len() as u8,
            crc_on: true,
            invert_iq: args.invert_iq,
        },
        rf_freq_in_hz: args.freq,
        output_pwr_in_dbm: args.power,
        sync_word: lora::LORAWAN_SYNC_WORD,
        symb_nb_timeout: 0,
    };
    println!("{params:#?}");

    let mut count: u32 = 0;
    loop {
        println!("Start TX #{count}...");
        let start = Instant::now();
        let out = lora.lr1_stack_mac_tx_lora(params, args.payload.as_bytes());
        let duration = start.elapsed();
        print!("TX ended in {duration:?}");
        count += 1;

        match out {
            Ok(()) => println!(),
            Err(e) => println!(", Error: {e}"),
        }

        if args.period > duration {
            std::thread::sleep(args.period - duration);
        }
    }
}
