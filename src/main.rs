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

use std::{thread, time};

use lora::{self, LoraModem, Result};

const PAYLOAD: &str = "TEST MESSAGE";

const SLEEP_DURATION: time::Duration = time::Duration::from_secs(1);

fn main() -> Result<()> {
    let mut lora = LoraModem::init()?;

    let tx_params = lora::Params {
        mod_params: lora::ModParams {
            sf: lora::SpreadingFactor::SF7,
            ..Default::default()
        },
        pkt_params: lora::PktParams {
            pld_len_in_bytes: PAYLOAD.len() as u8,
            ..Default::default()
        },
        rf_freq_in_hz: 868100000,
        output_pwr_in_dbm: 14,
        sync_word: lora::LORAWAN_SYNC_WORD,
        ..Default::default()
    };

    let mut count: u32 = 0;
    loop {
        print!("Start TX num {count}...");
        let start = time::Instant::now();
        lora.send(tx_params, PAYLOAD.as_bytes())?;
        let duration = start.elapsed();
        println!(" ended in {duration:?}");
        count += 1;
        assert!(SLEEP_DURATION > duration);
        thread::sleep(SLEEP_DURATION - duration);
    }
}
