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

// Radio Abstraction Layer

use std::fmt;

use crate::hal;
use crate::regs::{self, *};

#[derive(Debug)]
pub enum Error {
    Hal(hal::Error),
    Reg(regs::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::Hal(ref err) => write!(f, "HAL error: {err}"),
            Error::Reg(ref err) => write!(f, "Register error: {err}"),
        }
    }
}

impl From<hal::Error> for Error {
    fn from(err: hal::Error) -> Self {
        Error::Hal(err)
    }
}

impl From<regs::Error> for Error {
    fn from(err: regs::Error) -> Self {
        Error::Reg(err)
    }
}

type Result<T> = std::result::Result<T, Error>;

/* Functions that go here are ral_ */

pub struct Sx1276 {
    hal: hal::Sx1276Hal,
}

impl Sx1276 {
    pub fn new(hal: hal::RpiHal) -> Self {
        // wrap the provided base HAL with chip-specific impl of primitives
        let hal = hal::Sx1276Hal::new(hal);
        Sx1276 { hal }
    }

    pub fn reset(&mut self) {
        self.hal.reset();
    }

    pub fn init(&mut self) {
        self.hal.dio_irq_attach();
    }

    fn read_register<R, const L: usize>(&mut self) -> Result<R>
    where
        R: Register<L>,
    {
        let bytes = self.hal.read(R::ADDRESS)?;
        Ok(R::decode(&bytes))
    }

    fn write_register<R, const L: usize>(&mut self, reg: R) -> Result<()>
    where
        R: Register<L>,
    {
        let bytes = reg.encode()?;
        self.hal.write(R::ADDRESS, &bytes)?;
        Ok(())
    }

    fn get_pkt_type(&mut self) -> Result<()> {
        todo!()
    }

    fn set_pkt_type(&mut self) -> Result<()> {
        todo!()
    }

    fn init_reg_defaults(&mut self) -> Result<()> {
        self.write_register(Lna {
            lna_gain: LnaGain::G1,
            lna_boost_lf: LnaBoostLf::Default,
            reserved: 0x00,
            lna_boost_hf: LnaBoostHf::Boost,
        })?;
        self.write_register(DioMapping1 {
            dio0_mapping: Dio0::RxDone,
            dio1_mapping: Dio1::RxTimeout,
            dio2_mapping: Dio2::FhssChangeChannel,
            dio3_mapping: Dio3::CadDone,
        })?;
        self.write_register(DioMapping2 {
            dio4_mapping: Dio4::CadDetected,
            dio5_mapping: Dio5::Nop,
            reserved: 0x00,
            map_preamble_detect: false,
        })?;
        Ok(())
    }
}
