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

mod pinout;

use std::fmt;
use std::{thread::sleep, time::Duration};

use rppal::{gpio, spi};

use super::opcodes::Reg;

#[derive(Debug)]
pub enum Error {
    Spi(spi::Error),
    Gpio(gpio::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::Spi(ref err) => write!(f, "SPI error: {err}"),
            Error::Gpio(ref err) => write!(f, "GPIO error: {err}"),
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;

pub fn init() -> Result<Hal> {
    Hal::init()
}

pub struct Hal {
    nss: gpio::OutputPin,
    dio0: gpio::InputPin,
    rst: gpio::OutputPin,
    spi: spi::Spi,
}

impl Hal {
    pub fn init() -> Result<Hal> {
        // PowerOn-Reset SPI access prevention
        sleep(Duration::from_millis(10));

        // Get the necessary GPIO pins handles
        let gpio = gpio::Gpio::new().map_err(Error::Gpio)?;
        let nss = gpio.get(pinout::NSS).map_err(Error::Gpio)?.into_output();
        let dio0 = gpio.get(pinout::DIO0).map_err(Error::Gpio)?.into_input();
        let rst = gpio.get(pinout::RST).map_err(Error::Gpio)?.into_output();

        // Get the SPI interface handle
        let spi = spi::Spi::new(
            spi::Bus::Spi0,
            spi::SlaveSelect::Ss0,
            500000,
            spi::Mode::Mode0,
        )
        .map_err(Error::Spi)?;

        Ok(Hal {
            nss,
            rst,
            dio0,
            spi,
        })
    }

    pub fn rx_done(&self) -> bool {
        self.dio0.is_low()
    }

    pub fn reset(&mut self) {
        // Manual reset of the chip
        self.rst.set_low();
        sleep(Duration::from_micros(101));
        self.rst.set_high();
        sleep(Duration::from_millis(5));
    }

    // FIFO read, see [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    pub fn fifo_read(&mut self, len: u8) -> Result<Vec<u8>> {
        self.burst_read(Reg::Fifo, len)
    }

    // FIFO read, see [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    pub fn fifo_write(&mut self, values: &[u8]) -> Result<usize> {
        self.burst_write(Reg::Fifo, values)
    }

    // SINGLE read, see [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    pub fn single_read(&mut self, addr: Reg) -> Result<u8> {
        Ok(self.burst_read(addr, 1)?[0])
    }

    // SINGLE write, see [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    pub fn single_write(&mut self, addr: Reg, value: u8) -> Result<()> {
        self.burst_write(addr, &[value])?;
        Ok(())
    }

    // BURST read, see [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    fn burst_read(&mut self, addr: Reg, len: u8) -> Result<Vec<u8>> {
        let mut read_buffer = vec![0u8; 1 + len as usize]; // Instantiate empty buffer
        let mut write_buffer = vec![0x7F & addr as u8]; // read: first bit 0
        write_buffer.extend(vec![0u8; read_buffer.len()].iter()); // match len
        self.transfer(&mut read_buffer, &write_buffer)?;
        Ok(read_buffer[1..].to_vec())
    }

    // BURST write, see [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    fn burst_write(&mut self, addr: Reg, values: &[u8]) -> Result<usize> {
        let mut write_buffer = vec![0x80 | addr as u8]; // write: first bit 1
        write_buffer.extend(values.iter()); // append values to write
        let mut read_buffer = vec![0u8; write_buffer.len()]; // match len
        self.transfer(&mut read_buffer, &write_buffer)
    }

    // This is a generic full-duplex BURST access to the SPI interface
    // as defined in [SX1276/7/8/9 Datasheet Rev.7, Sec. 4.3]
    fn transfer(&mut self, read_buffer: &mut [u8], write_buffer: &[u8]) -> Result<usize> {
        self.nss.set_low();
        let result = self
            .spi
            .transfer(read_buffer, write_buffer)
            .map_err(Error::Spi);
        self.nss.set_high();
        result
    }
}
