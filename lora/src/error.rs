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
}

impl<H: hal::Hal, R: ral::Ral<H>> fmt::Display for Error<H, R> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::HalError(ref err) => write!(f, "HAL error: {err}"),
            Error::RalError(ref err) => write!(f, "RAL error: {err}"),
            Error::UnknownTransceiver => write!(f, "Unrecognized transceiver."),
            Error::PayloadCrcError => write!(f, "CRC error during Rx"),
            Error::PayloadLenOver255 => write!(f, "Tx payload length exceeds 255 bytes."),
        }
    }
}

impl From<hal::drpi::Error>
    for Error<hal::drpi::RpiHal, ral::sx1276::Sx1276Ral<hal::drpi::RpiHal>>
{
    fn from(value: hal::drpi::Error) -> Self {
        Self::HalError(value)
    }
}

impl From<ral::sx1276::Error<hal::drpi::RpiHal>>
    for Error<hal::drpi::RpiHal, ral::sx1276::Sx1276Ral<hal::drpi::RpiHal>>
{
    fn from(value: ral::sx1276::Error<hal::drpi::RpiHal>) -> Self {
        Self::RalError(value)
    }
}
