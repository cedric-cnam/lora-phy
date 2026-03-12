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

use std::fmt;

use super::{gpio, spi};

#[derive(Debug)]
pub enum Error {
    Gpio(gpio::Error),
    Spi(spi::Error),
    PartialRW,
    GpioModeMismatch,
    GpioNotInit,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::Gpio(ref err) => write!(f, "GPIO error: {err}"),
            Error::Spi(ref err) => write!(f, "SPI error: {err}"),
            Error::PartialRW => write!(f, "SPI error: Partial read/write"),
            Error::GpioModeMismatch => write!(f, "GPIO error: Mode mismatch"),
            Error::GpioNotInit => write!(f, "GPIO error: Pin not initialized"),
        }
    }
}

impl From<gpio::Error> for Error {
    fn from(err: gpio::Error) -> Self {
        Error::Gpio(err)
    }
}

impl From<spi::Error> for Error {
    fn from(err: spi::Error) -> Self {
        Error::Spi(err)
    }
}
