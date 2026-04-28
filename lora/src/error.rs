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

use std::fmt;

use super::{hal, ral};

#[derive(Debug)]
pub enum Error<H: hal::Hal, R: ral::Ral<H>> {
    HalError(H::Error),
    RalError(R::Error),
    UnknownTransceiver,
    PayloadCrcError,
    PayloadLenOver255,
    UnexpectedOutcome(ral::IrqOutcome),
    NoOutcome,
    RxTimeout,
    CrcError,
}

impl<H: hal::Hal, R: ral::Ral<H>> fmt::Display for Error<H, R> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::HalError(err) => write!(f, "HAL error: {err}"),
            Error::RalError(err) => write!(f, "RAL error: {err}"),
            Error::UnknownTransceiver => write!(f, "Unrecognized transceiver."),
            Error::PayloadCrcError => write!(f, "CRC error during Rx"),
            Error::PayloadLenOver255 => write!(f, "Tx payload length exceeds 255 bytes."),
            Error::UnexpectedOutcome(out) => write!(f, "Unexpected IRQ outcome: {out}"),
            Error::NoOutcome => write!(f, "No IRQ outcome returned"),
            Error::RxTimeout => write!(f, "Reception timeout, no packet detected"),
            Error::CrcError => write!(f, "Reception error during cyclic redundancy check"),
        }
    }
}

// Sx1276 RAL + RPi HAL error conversion

use hal::drpi::{Error as RpiError, RpiHal};
use ral::sx1276::{Error as Sx1276Error, Sx1276Ral};

impl From<RpiError> for Error<RpiHal, Sx1276Ral<RpiHal>> {
    fn from(value: RpiError) -> Self {
        Self::HalError(value)
    }
}

impl From<Sx1276Error<RpiHal>> for Error<RpiHal, Sx1276Ral<RpiHal>> {
    fn from(value: Sx1276Error<RpiHal>) -> Self {
        Self::RalError(value)
    }
}
