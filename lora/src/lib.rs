// Copyright 2024 University of Bologna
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

mod error;
mod hal;
mod ral;

pub type Result<T> = std::result::Result<T, Error<RpiHal, Sx1276Ral<RpiHal>>>;

// HAL for the Raspberry Pi's Dragino LoRa GPS HAT module
//
// Sources:
//  - [https://github.com/dragino/rpi-lora-tranceiver.git]
//  - [SX1276/7/8/9 Datasheet Rev.7]
//

use std::time;

use error::Error;
use ral::{LoraModParams, LoraPktParams, ParamsLora, Ral};

use hal::drpi::RpiHal;
use ral::sx1276::Sx1276Ral;

const LORAWAN_SYNC_WORD: u8 = 0x34;

pub struct LoraModem {
    ral: Sx1276Ral<RpiHal>,
}

impl LoraModem {
    pub fn init() -> Result<Self> {
        let hal = RpiHal::init()?;

        let mut ral = Sx1276Ral::new(hal);
        ral.reset()?;
        ral.init()?;
        ral.set_sleep()?;

        Ok(LoraModem { ral })
    }

    pub fn send(&mut self, data: &[u8]) -> Result<()> {
        if data.len() > 255 {
            return Err(Error::PayloadLenOver255);
        }

        let tx_params = ParamsLora {
            mod_params: LoraModParams {
                sf: ral::SpreadingFactor::SF7,
                ..Default::default()
            },
            pkt_params: LoraPktParams {
                pld_len_in_bytes: data.len() as u8,
                ..Default::default()
            },
            rf_freq_in_hz: 868100000,
            output_pwr_in_dbm: 14,
            sync_word: LORAWAN_SYNC_WORD,
            ..Default::default()
        };

        self.ral.setup_lora(tx_params)?;
        self.ral.set_dio_irq_params(vec![ral::IrqFlag::TxDone])?;
        self.ral.set_pkt_payload(data)?;
        self.ral.set_tx()?;

        if let Some(outcome) = self
            .ral
            .poll_interrupts(false, Some(time::Duration::from_secs(2)))?
        {
            match outcome {
                ral::IrqOutcome::TxDone => Ok(()), // Tx finished correctly.
                _ => Err(Error::UnexpectedOutcome(outcome)),
            }
        } else {
            Err(Error::NoOutcome)
        }
    }
}
