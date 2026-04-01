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

pub use error::Error;
pub use ral::defs::*;

// HAL for the Raspberry Pi's Dragino LoRa GPS HAT module
//
// Sources:
//  - [https://github.com/dragino/rpi-lora-tranceiver.git]
//  - [SX1276/7/8/9 Datasheet Rev.7]
//

use std::time;

use hal::drpi::RpiHal;
use ral::{Ral, sx1276::Sx1276Ral};

pub type Result<T> = std::result::Result<T, Error<RpiHal, Sx1276Ral<RpiHal>>>;

pub const LORAWAN_SYNC_WORD: u8 = 0x34;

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

    /// blocking 1:1 replica of the SWL2001 MAC layer TX function
    pub fn lr1_stack_mac_tx_lora(&mut self, params: Params, data: &[u8]) -> Result<()> {
        if data.len() > 255 {
            return Err(Error::PayloadLenOver255);
        }

        self.ral.setup_lora(params)?;
        self.ral.set_dio_irq_params(vec![IrqFlag::TxDone])?;
        self.ral.set_pkt_payload(data)?;
        self.ral.set_tx()?;

        let out = if let Some(outcome) = self
            .ral
            .poll_interrupts(false, Some(time::Duration::from_secs(10)))?
        {
            match outcome {
                ral::IrqOutcome::TxDone => Ok(()), // Tx finished correctly.
                _ => Err(Error::UnexpectedOutcome(outcome)),
            }
        } else {
            Err(Error::NoOutcome)
        };

        self.ral.set_sleep()?;
        out
    }

    /// blocking 1:1 replica of the SWL2001 MAC layer RX function
    pub fn lr1_stack_mac_rx_lora(&mut self, params: Params, rx_type: RxType) -> Result<Vec<u8>> {
        let timeout = match rx_type {
            RxType::TimeoutMs(t) => Some(time::Duration::from_millis(t.into())),
            _ => None,
        };

        self.ral.setup_lora(params)?;
        self.ral.set_dio_irq_params(vec![
            IrqFlag::RxDone,
            IrqFlag::RxTimeout,
            IrqFlag::PayloadCrcError,
        ])?;
        self.ral.set_rx(rx_type)?;

        let out = if let Some(outcome) = self.ral.poll_interrupts(false, timeout)? {
            match outcome {
                ral::IrqOutcome::RxDone(data) => Ok(data), // Rx finished correctly.
                ral::IrqOutcome::RxTimeout => Err(Error::RxTimeout),
                ral::IrqOutcome::PayloadCrcError => Err(Error::CrcError),
                _ => Err(Error::UnexpectedOutcome(outcome)),
            }
        } else {
            Err(Error::NoOutcome)
        };

        self.ral.set_sleep()?;
        out
    }
}
