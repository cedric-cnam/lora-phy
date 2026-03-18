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

pub mod sx1276; // SX1276 Semtech LoRa chip

////////////////////////////
// Radio Abstraction Layer

use std::result::Result;
use std::{fmt, time};

use crate::hal::Hal;

// Input types

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PacketType {
    Lora,
    #[default]
    Gfsk,
    Ook,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum SpreadingFactor {
    SF6 = 6,
    #[default]
    SF7,
    SF8,
    SF9,
    SF10,
    SF11,
    SF12,
}

impl SpreadingFactor {
    fn from(value: u8) -> Self {
        match value {
            6 => SpreadingFactor::SF6,
            7 => SpreadingFactor::SF7,
            8 => SpreadingFactor::SF8,
            9 => SpreadingFactor::SF9,
            10 => SpreadingFactor::SF10,
            11 => SpreadingFactor::SF11,
            12 => SpreadingFactor::SF12,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Bandwidth {
    KHz7_8,
    KHz10_4,
    KHz15_6,
    KHz20_8,
    KHz31_25,
    KHz41_7,
    KHz62_5,
    #[default]
    KHz125,
    KHz250,
    KHz500,
}

impl Bandwidth {
    fn from(value: u8) -> Self {
        match value {
            0 => Bandwidth::KHz7_8,
            1 => Bandwidth::KHz10_4,
            2 => Bandwidth::KHz15_6,
            3 => Bandwidth::KHz20_8,
            4 => Bandwidth::KHz31_25,
            5 => Bandwidth::KHz41_7,
            6 => Bandwidth::KHz62_5,
            7 => Bandwidth::KHz125,
            8 => Bandwidth::KHz250,
            9 => Bandwidth::KHz500,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum CodingRate {
    #[default]
    CR4_5 = 0x01,
    CR4_6,
    CR4_7,
    CR4_8,
}

impl CodingRate {
    fn from(value: u8) -> Self {
        match value {
            0x01 => CodingRate::CR4_5,
            0x02 => CodingRate::CR4_6,
            0x03 => CodingRate::CR4_7,
            0x04 => CodingRate::CR4_8,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum IrqFlag {
    CadDetected,       // Timeout interrupt
    FhssChangeChannel, // Packet reception complete interrupt
    CadDone,           // Payload CRC error interrupt
    TxDone,            // Valid header received in Rx
    ValidHeader,       // FIFO Payload transmission complete interrupt
    PayloadCrcError,   // CAD complete
    RxDone,            // FHSS change channel interrupt
    RxTimeout,         // Valid Lora signal detected during CAD operation
}

impl IrqFlag {
    fn from(value: u8) -> Self {
        match value {
            0 => IrqFlag::CadDetected,
            1 => IrqFlag::FhssChangeChannel,
            2 => IrqFlag::CadDone,
            3 => IrqFlag::TxDone,
            4 => IrqFlag::ValidHeader,
            5 => IrqFlag::PayloadCrcError,
            6 => IrqFlag::RxDone,
            7 => IrqFlag::RxTimeout,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct LoraModParams {
    pub sf: SpreadingFactor,
    pub bw: Bandwidth,
    pub cr: CodingRate,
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
            rf_freq_in_hz: 434000000,
            output_pwr_in_dbm: Default::default(),
            sync_word: 0x12,
            symb_nb_timeout: 0x64,
        }
    }
}

// Output types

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

pub trait Ral<T: Hal> {
    type Error: std::fmt::Display;

    fn new(hal: T) -> Self;
    fn reset(&mut self) -> Result<(), Self::Error>;
    fn init(&mut self) -> Result<(), Self::Error>;
    fn set_sleep(&mut self) -> Result<(), Self::Error>;

    fn setup_lora(&mut self, params: ParamsLora) -> Result<(), Self::Error>;
    fn set_dio_irq_params(&mut self, irq: Vec<IrqFlag>) -> Result<(), Self::Error>;
    fn set_pkt_payload(&mut self, buffer: &[u8]) -> Result<(), Self::Error>;
    fn set_tx(&mut self) -> Result<(), Self::Error>;

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<IrqOutcome>, Self::Error>;
}
