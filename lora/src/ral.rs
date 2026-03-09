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
use std::{thread, time};

use crate::hal::{self, Hal};
use crate::pinout;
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

/* Functions that go here are sx127x_hal_ */

const SX1276_VERSION: u8 = 0x12;

pub struct Sx1276Hal<T: Hal> {
    hal: T,
}

impl<T: Hal> Sx1276Hal<T> {
    fn new(hal: T) -> Self {
        Sx1276Hal { hal }
    }

    pub fn version() -> u8 {
        SX1276_VERSION
    }

    pub fn dio_irq_attach(&mut self) {
        todo!()
    }

    pub fn write(&mut self, addr: RegAddress, data: &[u8]) -> Result<()> {
        self.hal.gpio_set_value(pinout::NSS, 0)?;
        self.hal.spi_write(&[addr as u8 | 0x80])?;
        self.hal.spi_write(data)?;
        self.hal.gpio_set_value(pinout::NSS, 1)?;
        Ok(())
    }

    pub fn read<const L: usize>(&mut self, addr: RegAddress) -> Result<[u8; L]> {
        let mut buffer = [0u8; L];
        self.hal.gpio_set_value(pinout::NSS, 0)?;
        self.hal.spi_write(&[addr as u8 & !0x80])?;
        self.hal.spi_read(&mut buffer)?;
        self.hal.gpio_set_value(pinout::NSS, 1)?;
        Ok(buffer)
    }

    pub fn reset(&mut self) -> Result<()> {
        self.hal.gpio_init_out(pinout::NRESET, 0)?;
        thread::sleep(time::Duration::from_micros(1000));
        self.hal.gpio_init_in(
            pinout::NRESET,
            hal::PullMode::Off,
            hal::IrqMode::Disabled,
            None,
        )?;
        thread::sleep(time::Duration::from_micros(6000));
        Ok(())
    }
}

/* Functions that go here are ral_ */

pub trait Ral<T: Hal> {
    fn new(hal: T) -> Self;
    fn reset(&mut self) -> Result<()>;
    fn init(&mut self) -> Result<()>;
    fn set_pkt_type(&mut self) -> Result<()>;
    fn get_pkt_type(&mut self) -> Result<()>;
}

pub struct Sx1276<T: Hal> {
    hal: Sx1276Hal<T>,
}

impl<T: Hal> Sx1276<T> {
    fn read_register<R: Register<L>, const L: usize>(&mut self) -> Result<R> {
        let bytes = self.hal.read(R::ADDRESS)?;
        Ok(R::decode(&bytes))
    }

    fn write_register<R: Register<L>, const L: usize>(&mut self, reg: R) -> Result<()> {
        let bytes = reg.encode()?;
        self.hal.write(R::ADDRESS, &bytes)?;
        Ok(())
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

impl<T: Hal> Ral<T> for Sx1276<T> {
    fn new(hal: T) -> Self {
        // wrap the provided base HAL with chip-specific impl of primitives
        let hal = Sx1276Hal::new(hal);
        Sx1276 { hal }
    }

    fn reset(&mut self) -> Result<()> {
        self.hal.reset()?;
        Ok(())
    }

    fn init(&mut self) -> Result<()> {
        self.hal.dio_irq_attach();
        todo!()
    }

    fn set_pkt_type(&mut self) -> Result<()> {
        todo!()
    }

    fn get_pkt_type(&mut self) -> Result<()> {
        todo!()
    }
}
