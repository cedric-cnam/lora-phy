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

use super::registers;
use crate::hal;

#[derive(Debug)]
pub enum Error<T: hal::Hal> {
    Hal(T::Error),
    Register(registers::Error),
    UnexpectedIrqPin(u8),
    PollIrqTimeout,
    RxSingleTimeoutGfsk,
}

impl<T: hal::Hal> fmt::Display for Error<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Hal(ref err) => write!(f, "HAL error: {err}"),
            Self::Register(ref err) => write!(f, "Register error: {err}"),
            Self::PollIrqTimeout => write!(f, "Expected IRQ from chip but none found"),
            Self::UnexpectedIrqPin(p) => write!(f, "IRQ found on unhandled pin {p}"),
            Self::RxSingleTimeoutGfsk => write!(f, "Rx Single timeout not possible in GFSK"),
        }
    }
}

impl<T: hal::Hal> From<registers::Error> for Error<T> {
    fn from(err: registers::Error) -> Self {
        Self::Register(err)
    }
}

// RPi HAL error conversion

use hal::drpi::{Error as RpiError, RpiHal};

impl From<RpiError> for Error<RpiHal> {
    fn from(value: RpiError) -> Self {
        Self::Hal(value)
    }
}
