// Copyright 2024 CNAM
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

use super::{hal, opcodes};

#[derive(Debug)]
pub enum Error {
    HalError(hal::Error),
    OpCode(opcodes::Error),
    UnknownTransceiver,
    PayloadCrcError,
    PayloadLenOver255,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::HalError(ref err) => write!(f, "HAL error: {err}"),
            Error::OpCode(ref err) => write!(f, "OpCode error: {err}"),
            Error::UnknownTransceiver => write!(f, "Unrecognized transceiver."),
            Error::PayloadCrcError => write!(f, "CRC error during Rx"),
            Error::PayloadLenOver255 => write!(f, "Tx payload length exceeds 255 bytes."),
        }
    }
}

impl From<hal::Error> for Error {
    fn from(err: hal::Error) -> Self {
        Error::HalError(err)
    }
}
