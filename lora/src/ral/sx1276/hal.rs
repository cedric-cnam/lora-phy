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

use std::{thread, time};

use crate::hal;

use super::registers::RegAddress;

/* Functions that go here are sx127x_hal_ */

const SX1276_VERSION_1B: u8 = 0x12;

// private radio hardware abstraction layer implementation
#[derive(Debug)]
pub struct Sx1276Hal<T>(pub T);

impl<T: hal::Hal> Sx1276Hal<T> {
    #[allow(dead_code)]
    fn version() -> u8 {
        SX1276_VERSION_1B
    }

    pub fn write(&mut self, addr: RegAddress, data: &[u8]) -> Result<(), T::Error> {
        let hal = &mut self.0;
        hal.gpio_set_value(T::NSS, 0)?;
        hal.spi_write(&[addr as u8 | 0x80])?;
        hal.spi_write(data)?;
        hal.gpio_set_value(T::NSS, 1)?;
        Ok(())
    }

    pub fn read(&mut self, addr: RegAddress, data: &mut [u8]) -> Result<(), T::Error> {
        let hal = &mut self.0;
        hal.gpio_set_value(T::NSS, 0)?;
        hal.spi_write(&[addr as u8 & !0x80])?;
        hal.spi_read(data)?;
        hal.gpio_set_value(T::NSS, 1)?;
        Ok(())
    }

    pub fn reset(&mut self) -> Result<(), T::Error> {
        let hal = &mut self.0;
        hal.gpio_init_out(T::NRST, 0)?;
        thread::sleep(time::Duration::from_micros(1000));
        hal.gpio_init_in(T::NRST, hal::PullMode::Off, hal::IrqMode::Disabled)?;
        thread::sleep(time::Duration::from_micros(6000));
        Ok(())
    }

    pub fn get_dio_1_pin_state(&mut self) -> Result<u8, T::Error> {
        self.0.gpio_get_value(T::DIO_1)
    }

    pub fn dio_irq_attach(&mut self) -> Result<(), T::Error> {
        let hal = &mut self.0;
        hal.gpio_irq_attach(T::DIO_0)?;
        hal.gpio_irq_attach(T::DIO_1)?;
        hal.gpio_irq_attach(T::DIO_2)?;
        Ok(())
    }

    pub fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<u8>, T::Error> {
        self.0.poll_interrupts(reset_pending, timeout)
    }
}
