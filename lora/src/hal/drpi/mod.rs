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

mod bsp;
mod error;
mod pinout;

pub use error::Error;

////////////////////////////////////////////////////
// HAL for the Dragino LoRa GPS HAT for Raspberry Pi

use std::collections::HashMap;
use std::sync::OnceLock;
use std::time::Duration;

use rppal::{gpio, spi};

use super::{Hal, IrqMode, PullMode};

type Result<T> = std::result::Result<T, Error>;

static BOOST: OnceLock<()> = OnceLock::new();

#[derive(Debug)]
struct InputPin {
    internal: gpio::InputPin,
    irq_mode: IrqMode,
}

#[derive(Debug)]
struct OutputPin {
    internal: gpio::OutputPin,
}

#[derive(Debug)]
pub struct RpiHal {
    spi: spi::Spi,
    gpio: gpio::Gpio,
    output_pins: HashMap<u8, OutputPin>,
    input_pins: HashMap<u8, InputPin>,
}

impl RpiHal {
    pub fn init(boost: bool) -> Result<Self> {
        if boost {
            BOOST.set(()).expect("HAL should be uninitialized");
        }

        let mut rpi = RpiHal {
            spi: spi::Spi::new(
                spi::Bus::Spi0,
                spi::SlaveSelect::Ss0,
                500000,
                spi::Mode::Mode0,
            )?,
            gpio: gpio::Gpio::new()?,
            output_pins: HashMap::new(),
            input_pins: HashMap::new(),
        };

        rpi.gpio_init_out(pinout::NSS, 1)?;
        rpi.gpio_init_in(pinout::DIO_0, PullMode::Down, IrqMode::RisingEdge)?;
        rpi.gpio_init_in(pinout::DIO_1, PullMode::Down, IrqMode::Both)?;
        rpi.gpio_init_in(pinout::DIO_2, PullMode::Down, IrqMode::RisingEdge)?;
        rpi.gpio_init_in(pinout::NRST, PullMode::Off, IrqMode::Disabled)?;

        Ok(rpi)
    }
}

impl From<PullMode> for gpio::Bias {
    fn from(value: PullMode) -> Self {
        match value {
            PullMode::Off => gpio::Bias::Off,
            PullMode::Down => gpio::Bias::PullDown,
            PullMode::Up => gpio::Bias::PullUp,
        }
    }
}

impl From<IrqMode> for gpio::Trigger {
    fn from(value: IrqMode) -> Self {
        match value {
            IrqMode::Disabled => gpio::Trigger::Disabled,
            IrqMode::RisingEdge => gpio::Trigger::RisingEdge,
            IrqMode::FallingEdge => gpio::Trigger::FallingEdge,
            IrqMode::Both => gpio::Trigger::Both,
        }
    }
}

impl Hal for RpiHal {
    type Error = Error;
    type Sx1276Bsp = bsp::DraginoHat;

    const NRST: u8 = pinout::NRST;
    const DIO_0: u8 = pinout::DIO_0;
    const DIO_1: u8 = pinout::DIO_1;
    const DIO_2: u8 = pinout::DIO_2;
    const NSS: u8 = pinout::NSS;

    fn spi_write(&mut self, buffer: &[u8]) -> Result<()> {
        (self.spi.write(buffer)? == buffer.len())
            .then_some(())
            .ok_or(Error::PartialRW)
    }

    fn spi_read(&mut self, buffer: &mut [u8]) -> Result<()> {
        (self.spi.read(buffer)? == buffer.len())
            .then_some(())
            .ok_or(Error::PartialRW)
    }

    // NSS init and NRST pull to 0
    // Always works. Overwrites any previous pin config.
    fn gpio_init_out(&mut self, pin: u8, value: u8) -> Result<()> {
        self.input_pins.remove(&pin); // drop (reset) if was prev init as input
        let mut pin = self.gpio.get(pin)?.into_output();
        pin.write(value.into());
        self.output_pins
            .insert(pin.pin(), OutputPin { internal: pin });
        Ok(())
    }

    // only NRST reset
    // Always works. Overwrites any previous pin config.
    fn gpio_init_in(&mut self, pin: u8, pull_mode: PullMode, irq_mode: IrqMode) -> Result<()> {
        self.output_pins.remove(&pin); // drop (reset) if was prev init as output
        let mut pin = self.gpio.get(pin)?.into_input();
        pin.set_bias(pull_mode.into());
        self.input_pins.insert(
            pin.pin(),
            InputPin {
                internal: pin,
                irq_mode,
            },
        );
        Ok(())
    }

    fn gpio_irq_deinit(&mut self) -> Result<()> {
        for pin in self.input_pins.values_mut() {
            pin.internal.clear_interrupt()?;
        }
        Ok(())
    }

    // DIO0 DIO1 DIO2
    // Only works for input pins.
    fn gpio_irq_attach(&mut self, pin: u8) -> Result<()> {
        if let Some(pin) = self.input_pins.get_mut(&pin) {
            pin.internal.set_interrupt(pin.irq_mode.into(), None)?;
            Ok(())
        } else if self.output_pins.contains_key(&pin) {
            Err(Error::GpioModeMismatch)
        } else {
            Err(Error::GpioNotInit)
        }
    }

    fn gpio_irq_detach(&mut self, pin: u8) -> Result<()> {
        if let Some(pin) = self.input_pins.get_mut(&pin) {
            pin.internal.clear_interrupt()?;
        }
        Ok(())
    }

    // only NSS for reset purposes
    // Only works for out pins.
    fn gpio_set_value(&mut self, pin: u8, value: u8) -> Result<()> {
        if let Some(pin) = self.output_pins.get_mut(&pin) {
            pin.internal.write(value.into());
            Ok(())
        } else if self.input_pins.contains_key(&pin) {
            Err(Error::GpioModeMismatch)
        } else {
            Err(Error::GpioNotInit)
        }
    }

    // only DIO1 to monitor RxTimeout state.
    // Always works.
    fn gpio_get_value(&mut self, pin: u8) -> Result<u8> {
        let value = if let Some(pin) = self.input_pins.get(&pin) {
            pin.internal.read() as u8
        } else if let Some(pin) = self.output_pins.get(&pin) {
            pin.internal.is_set_high() as u8
        } else {
            self.gpio.get(pin)?.read() as u8 // not initialized
        };
        Ok(value)
    }

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<Duration>,
    ) -> Result<Option<u8>> {
        let pins: Vec<&gpio::InputPin> = self.input_pins.values().map(|p| &p.internal).collect();
        match self.gpio.poll_interrupts(&pins, reset_pending, timeout)? {
            Some((pin, _)) => Ok(Some(pin.pin())),
            None => Ok(None), // timeout
        }
    }
}
