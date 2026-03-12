// Copyright 2026 CNAM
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

mod sx1276; // SX1276 Semtech LoRa chip

////////////////////////////
// Radio Abstraction Layer

// expose RAL implementations (this should be a feature)
pub use sx1276::{Error, Sx1276, registers};

use std::{fmt, time};

use crate::hal;

use registers as reg;

// Input types

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PacketType {
    Lora,
    #[default]
    Gfsk,
    Ook,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct LoraModParams {
    pub sf: reg::SpreadingFactor,
    pub bw: reg::Bandwidth,
    pub cr: reg::CodingRate,
    pub low_data_rate_optimize: bool,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct LoraPktParams {
    pub preamble_len_in_symb: u16,
    pub implicit_header: bool,
    pub pld_len_in_bytes: u8,
    pub crc_on: bool,
    pub invert_iq: bool, // this may allow downchirp generation
}

impl Default for LoraPktParams {
    fn default() -> Self {
        Self {
            preamble_len_in_symb: 8,
            implicit_header: Default::default(),
            pld_len_in_bytes: 1,
            crc_on: Default::default(),
            invert_iq: Default::default(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ParamsLora {
    pub mod_params: LoraModParams,
    pub pkt_params: LoraPktParams,
    pub rf_freq_in_hz: u32,
    pub output_pwr_in_dbm: i8,
    pub sync_word: u8,
    pub symb_nb_timeout: u8, // Rx only parameter
}

impl Default for ParamsLora {
    fn default() -> Self {
        Self {
            mod_params: Default::default(),
            pkt_params: Default::default(),
            rf_freq_in_hz: reg::RegFrf::default().freq_in_hz,
            output_pwr_in_dbm: reg::OutputPower::default() as i8,
            sync_word: reg::RegSyncWord::default().0,
            symb_nb_timeout: u16::from(reg::SymbTimeout::default()) as u8,
        }
    }
}

pub use reg::IrqFlag; // expose

// Output types

type Result<T> = std::result::Result<T, Error>;

#[derive(Debug)]
pub enum IrqOutcome {
    PayloadCrcError,
    RxDone(Vec<u8>),
    RxTimeout,
    TxDone,
    CadDetected,
    CadDone,
}

impl fmt::Display for IrqOutcome {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            IrqOutcome::PayloadCrcError => write!(f, "Payload CRC error"),
            IrqOutcome::RxDone(_) => write!(f, "Reception complete"),
            IrqOutcome::RxTimeout => write!(f, "Reception timeout"),
            IrqOutcome::TxDone => write!(f, "Transmission complete"),
            IrqOutcome::CadDetected => write!(f, "Channel activity present"),
            IrqOutcome::CadDone => write!(f, "CAD complete"),
        }
    }
}

// RAL interface

pub trait Ral<T: hal::Hal> {
    fn new(hal: T) -> Self;
    fn reset(&mut self) -> Result<()>;
    fn init(&mut self) -> Result<()>;
    fn set_sleep(&mut self) -> Result<()>;

    fn setup_lora(&mut self, params: ParamsLora) -> Result<()>;
    fn set_dio_irq_params(&mut self, irq: Vec<IrqFlag>) -> Result<()>;
    fn set_pkt_payload(&mut self, buffer: &[u8]) -> Result<()>;
    fn set_tx(&mut self) -> Result<()>;

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<IrqOutcome>>;
}
