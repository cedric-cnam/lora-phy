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

pub mod defs; // Common definitions
pub mod sx1276; // SX1276 Semtech LoRa chip

////////////////////////////
// Radio Abstraction Layer

use std::{fmt, time};

use crate::hal;

use defs::*;

// Output types

#[derive(Debug, Clone)]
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
    type Error: std::fmt::Display;

    fn new(hal: T) -> Self;
    fn reset(&mut self) -> Result<(), Self::Error>;
    fn init(&mut self) -> Result<(), Self::Error>;
    fn set_sleep(&mut self) -> Result<(), Self::Error>;

    fn setup_lora(&mut self, params: Params) -> Result<(), Self::Error>;
    fn set_dio_irq_params(&mut self, irq: Vec<IrqFlag>) -> Result<(), Self::Error>;

    fn set_pkt_payload(&mut self, buffer: &[u8]) -> Result<(), Self::Error>;
    fn set_tx(&mut self) -> Result<(), Self::Error>;

    fn set_rx(&mut self, rx_type: RxType) -> Result<(), Self::Error>;

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<IrqOutcome>, Self::Error>;
}
