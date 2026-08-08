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

pub use ral::defs::*;

// HAL for the Raspberry Pi's Dragino LoRa GPS HAT module
//
// Sources:
//  - [https://github.com/dragino/rpi-lora-tranceiver.git]
//  - [SX1276/7/8/9 Datasheet Rev.7]
//

use std::time::Duration;

use hal::drpi::RpiHal;
use ral::{Ral, sx1276::Sx1276Ral};

pub type Error = error::Error<RpiHal, Sx1276Ral<RpiHal>>;
type Result<T> = std::result::Result<T, Error>;

pub const LORAWAN_PRIVATE_SYNC_WORD: u8 = 0x12;
pub const LORAWAN_PUBLIC_SYNC_WORD: u8 = 0x34;

/// see, Semtech AN1200.13
#[allow(clippy::too_many_arguments)]
pub fn compute_time_on_air(
    sf: SpreadingFactor,
    bw: Bandwidth,
    cr: CodingRate,
    low_data_rate_optimize: bool,
    preamble_len_in_symb: u16,
    pld_len_in_bytes: u8,
    implicit_header: bool,
    crc_on: bool,
) -> Duration {
    let sf = sf as u8;
    let bw: u32 = bw.into();
    let n_preamble = preamble_len_in_symb;

    let t_sym = (1u64 << sf) as f64 / bw as f64;

    let pl = pld_len_in_bytes;
    let cr = cr as u8;

    let ih: f64 = implicit_header.into();
    let de: f64 = low_data_rate_optimize.into();
    let crc: f64 = crc_on.into();

    let numerator = 8.0 * pl as f64 - 4.0 * sf as f64 + 28.0 + 16.0 * crc - 20.0 * ih;
    let denominator = 4.0 * (sf as f64 - 2.0 * de);
    let n_payload_symb = 8.0 + f64::max((numerator / denominator).ceil() * (cr as f64 + 4.0), 0.0);

    let t_preamble = (n_preamble as f64 + 4.25) * t_sym;
    let t_payload = n_payload_symb * t_sym;

    Duration::from_secs_f64(t_preamble + t_payload)
}

pub struct LoraModem {
    ral: Sx1276Ral<RpiHal>,
}

impl LoraModem {
    pub fn init() -> Result<Self> {
        let hal = RpiHal::init(false)?;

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

        let timeout = compute_time_on_air(
            params.mod_params.sf,
            params.mod_params.bw,
            params.mod_params.cr,
            params.mod_params.low_data_rate_optimize,
            params.pkt_params.preamble_len_in_symb,
            params.pkt_params.pld_len_in_bytes,
            params.pkt_params.implicit_header,
            params.pkt_params.crc_on,
        ) + Duration::from_millis(10);
        let out = if let Some(outcome) = self.ral.poll_interrupts(false, Some(timeout))? {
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
            RxType::TimeoutMs(t) => Some(Duration::from_millis(t.into())),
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
                ral::IrqOutcome::PayloadCrcError => Err(Error::PayloadCrc),
                _ => Err(Error::UnexpectedOutcome(outcome)),
            }
        } else {
            Err(Error::NoOutcome)
        };

        self.ral.set_sleep()?;
        out
    }
}

pub struct LoraDevice {
    ral: Sx1276Ral<RpiHal>,
}

impl LoraDevice {
    pub fn init(params: Params, boost: bool) -> Result<Self> {
        let hal = RpiHal::init(boost)?;

        let mut ral = Sx1276Ral::new(hal);
        ral.reset()?;
        ral.init()?;
        ral.set_sleep()?;

        // config tx params once for faster consecutive txs/rxs
        ral.setup_lora(params)?;

        Ok(LoraDevice { ral })
    }

    pub fn transmit_blocking(&mut self, payload: &[u8], timeout: Duration) -> Result<()> {
        if payload.len() > 255 {
            return Err(Error::PayloadLenOver255);
        }

        self.ral.set_dio_irq_params(vec![IrqFlag::TxDone])?;
        self.ral.set_pkt_payload(payload)?;
        self.ral.set_tx()?;

        if let Some(outcome) = self.ral.poll_interrupts(false, Some(timeout))? {
            match outcome {
                ral::IrqOutcome::TxDone => Ok(()), // Tx finished correctly.
                _ => Err(Error::UnexpectedOutcome(outcome)),
            }
        } else {
            Err(Error::NoOutcome)
        }
    }

    pub fn receive_blocking(&mut self) -> Result<Vec<u8>> {
        self.ral.set_dio_irq_params(vec![
            IrqFlag::RxDone,
            IrqFlag::RxTimeout,
            IrqFlag::PayloadCrcError,
        ])?;
        self.ral.set_rx(RxType::Continuous)?;

        if let Some(outcome) = self.ral.poll_interrupts(false, None)? {
            match outcome {
                ral::IrqOutcome::RxDone(data) => Ok(data), // Rx finished correctly.
                ral::IrqOutcome::PayloadCrcError => Err(Error::PayloadCrc),
                _ => Err(Error::UnexpectedOutcome(outcome)),
            }
        } else {
            Err(Error::NoOutcome)
        }
    }
}
