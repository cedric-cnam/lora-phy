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

// Hardware Abstraction Layer

use std::fmt;
use std::{thread::sleep, time::Duration};

use rppal::{gpio, spi};

use crate::pinout;
use crate::regs::RegAddress;

#[derive(Debug)]
pub enum Error {
    Gpio(gpio::Error),
    Spi(spi::Error),
    PartialRW,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::Gpio(ref err) => write!(f, "GPIO error: {err}"),
            Error::Spi(ref err) => write!(f, "SPI error: {err}"),
            Error::PartialRW => write!(f, "SPI error: Partial read/write"),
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

type Result<T> = std::result::Result<T, Error>;

/* Functions that go here are hal_ */

pub struct RpiHal {
    nss: gpio::OutputPin,
    dio0: gpio::InputPin,
    dio1: gpio::InputPin,
    dio2: gpio::InputPin,
    nrst: gpio::IoPin,
    spi: spi::Spi,
}

impl RpiHal {
    pub fn init() -> Result<Self> {
        // Get the necessary GPIO pins handles
        let gpio = gpio::Gpio::new()?;
        let nss = gpio.get(pinout::NSS)?.into_output_high();
        let dio0 = gpio.get(pinout::DIO0)?.into_input_pulldown();
        let dio1 = gpio.get(pinout::DIO1)?.into_input_pulldown();
        let dio2 = gpio.get(pinout::DIO2)?.into_input_pulldown();
        let nrst = gpio.get(pinout::NRESET)?.into_io(gpio::Mode::Input);

        // Get the SPI interface handle
        let spi = spi::Spi::new(
            spi::Bus::Spi0,
            spi::SlaveSelect::Ss0,
            500000,
            spi::Mode::Mode0,
        )?;

        Ok(RpiHal {
            nss,
            nrst,
            dio0,
            dio1,
            dio2,
            spi,
        })
    }
}

/* Functions that go here are sx127x_hal_ */

const SX1276_VERSION: u8 = 0x12;

pub struct Sx1276Hal {
    hal: RpiHal,
}

impl Sx1276Hal {
    pub fn new(hal: RpiHal) -> Self {
        Sx1276Hal { hal }
    }

    pub fn version() -> u8 {
        SX1276_VERSION
    }

    pub fn write(&mut self, addr: RegAddress, data: &[u8]) -> Result<()> {
        let mut ok = true;
        self.hal.nss.set_low();
        ok &= self.hal.spi.write(&[addr as u8 | 0x80])? == 1;
        ok &= self.hal.spi.write(data)? == data.len();
        self.hal.nss.set_high();
        ok.then_some(()).ok_or(Error::PartialRW)
    }

    pub fn read<const L: usize>(&mut self, addr: RegAddress) -> Result<[u8; L]> {
        let mut buffer = [0u8; L];
        let mut ok = true;
        self.hal.nss.set_low();
        ok &= self.hal.spi.write(&[addr as u8 & !0x80])? == 1;
        ok &= self.hal.spi.read(&mut buffer)? == L;
        self.hal.nss.set_high();
        ok.then_some(buffer).ok_or(Error::PartialRW)
    }

    pub fn reset(&mut self) {
        self.hal.nrst.set_mode(gpio::Mode::Output);
        self.hal.nrst.set_low();
        sleep(Duration::from_micros(1000));
        self.hal.nrst.set_mode(gpio::Mode::Input);
        sleep(Duration::from_micros(6000));
    }

    pub fn dio_irq_attach(&mut self) {
        todo!()
    }
}
