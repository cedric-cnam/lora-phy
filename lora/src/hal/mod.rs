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

mod drpi; // Dragino LoRa GPS HAT

//////////////////////////////
// Hardware Abstraction Layer

// expose HAL implementation (this should be a feature)
pub use drpi::{Error, RpiHal, pinout};

use std::time::Duration;

// Input types

#[derive(Clone, Copy, Debug)]
pub enum PullMode {
    Off = 0b00,
    Down = 0b01,
    Up = 0b10,
}

#[derive(Clone, Copy, Debug)]
pub enum IrqMode {
    Disabled = 0,
    RisingEdge = 1,
    FallingEdge = 2,
    Both = 3,
}

// Output types

type Result<T> = std::result::Result<T, Error>;

/* Functions that go here are hal_ */

pub trait Hal {
    fn spi_write(&mut self, buffer: &[u8]) -> Result<()>;
    fn spi_read(&mut self, buffer: &mut [u8]) -> Result<()>;

    fn gpio_init_out(&mut self, pin: u8, value: u8) -> Result<()>;
    fn gpio_init_in(&mut self, pin: u8, pull_mode: PullMode, irq_mode: IrqMode) -> Result<()>;
    fn gpio_irq_deinit(&mut self) -> Result<()>;

    fn gpio_irq_attach(&mut self, pin: u8) -> Result<()>;
    fn gpio_irq_detach(&mut self, pin: u8) -> Result<()>;

    // With sync irq mgmt no need for this, irq blocking is managed externally with poll
    // Originally, only used for safe concurrent access (read/write) to downlink fifo buffer
    // fn gpio_irq_enable(&mut self);
    // fn gpio_irq_disable(&mut self);

    fn gpio_set_value(&mut self, pin: u8, value: u8) -> Result<()>;
    fn gpio_get_value(&mut self, pin: u8) -> Result<u8>;

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<Duration>,
    ) -> Result<Option<u8>>;
}
