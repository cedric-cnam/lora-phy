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

use std::collections::HashMap;
use std::fmt;
use std::{thread, time};

use crate::hal::{self, Hal, IrqMode, PullMode};
use crate::pinout as pins;
use crate::regs::{self, *};

#[derive(Debug)]
pub enum Error {
    Hal(hal::Error),
    Reg(regs::Error),
    PayloadCrcError,
    RxTimeout,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::Hal(ref err) => write!(f, "HAL error: {err}"),
            Error::Reg(ref err) => write!(f, "Register error: {err}"),
            Error::PayloadCrcError => write!(f, "Payload CRC Error"),
            Error::RxTimeout => write!(f, "RxTimeout Error"),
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

#[derive(Debug)]
pub enum IrqOutcome {
    PayloadCrcError,
    RxDone(Vec<u8>),
    RxTimeout,
    TxDone,
    CadDetected,
    CadDone,
}

impl fmt::Display for IrqOutcome {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            IrqOutcome::PayloadCrcError => write!(f, "Payload CRC error"),
            IrqOutcome::RxDone(_) => write!(f, "Reception complete"),
            IrqOutcome::RxTimeout => write!(f, "Reception timeout"),
            IrqOutcome::TxDone => write!(f, "Transmission complete"),
            IrqOutcome::CadDetected => write!(f, "Channel activity present"),
            IrqOutcome::CadDone => write!(f, "CAD complete"),
        }
    }
}

type IrqCallback<A> = fn(&mut A) -> Result<Option<IrqOutcome>>;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum PacketType {
    Lora,
    Gfsk,
    Ook,
}

pub trait Ral<T: Hal> {
    fn new(hal: T) -> Self;
    fn reset(&mut self) -> Result<()>;
    fn init(&mut self) -> Result<()>;
    fn set_pkt_type(&mut self, packet_type: PacketType) -> Result<()>;
    fn get_pkt_type(&mut self) -> Result<PacketType>;
    fn set_sleep(&mut self) -> Result<()>;

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<u8>>;
}

/* Functions that go here are sx127x_hal_ */

const SX1276_VERSION: u8 = 0x12;

// private radio hardware abstraction layer implementation
struct Sx1276Hal<T>(T);

impl<T: Hal> Sx1276Hal<T> {
    fn version() -> u8 {
        SX1276_VERSION
    }

    fn write(&mut self, addr: RegAddress, data: &[u8]) -> Result<()> {
        let hal = &mut self.0;
        hal.gpio_set_value(pins::NSS, 0)?;
        hal.spi_write(&[addr as u8 | 0x80])?;
        hal.spi_write(data)?;
        hal.gpio_set_value(pins::NSS, 1)?;
        Ok(())
    }

    fn read(&mut self, addr: RegAddress, data: &mut [u8]) -> Result<()> {
        let hal = &mut self.0;
        hal.gpio_set_value(pins::NSS, 0)?;
        hal.spi_write(&[addr as u8 & !0x80])?;
        hal.spi_read(data)?;
        hal.gpio_set_value(pins::NSS, 1)?;
        Ok(())
    }

    fn reset(&mut self) -> Result<()> {
        let hal = &mut self.0;
        hal.gpio_init_out(pins::NRST, 0)?;
        thread::sleep(time::Duration::from_micros(1000));
        hal.gpio_init_in(pins::NRST, PullMode::Off, IrqMode::Disabled)?;
        thread::sleep(time::Duration::from_micros(6000));
        Ok(())
    }

    fn get_dio_1_pin_state(&mut self) -> Result<u8> {
        Ok(self.0.gpio_get_value(pins::DIO_1)?)
    }

    fn dio_irq_attach(&mut self) -> Result<()> {
        let hal = &mut self.0;
        hal.gpio_irq_attach(pins::DIO_0)?;
        hal.gpio_irq_attach(pins::DIO_1)?;
        hal.gpio_irq_attach(pins::DIO_2)?;
        Ok(())
    }

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<u8>> {
        Ok(self.0.poll_interrupts(reset_pending, timeout)?)
    }
}

/* Functions that go here are ral_ */

pub struct Sx1276<T> {
    hal: Sx1276Hal<T>,
    op_mode: Mode,
    callbacks: HashMap<u8, IrqCallback<Self>>,
    packet_type: PacketType,
    is_ook_on: bool,
}

impl<T: Hal> Sx1276<T> {
    fn read_register<R: Register<L>, const L: usize>(&mut self) -> Result<R> {
        let mut buffer = [0u8; L];
        self.hal.read(R::ADDRESS, &mut buffer)?;
        Ok(R::decode(&buffer))
    }

    fn write_register<R: Register<L>, const L: usize>(&mut self, reg: R) -> Result<()> {
        let buffer = reg.encode()?;
        self.hal.write(R::ADDRESS, &buffer)
    }

    fn clear_lora_irq_status(&mut self, flags: &[IrqFlag]) -> Result<()> {
        let flags: Vec<IrqFlag> = flags.iter().cloned().collect();
        self.write_register(flags)
    }

    fn get_lora_irq_status(&mut self) -> Result<IrqFlags> {
        self.read_register()
    }

    fn get_and_clear_lora_irq_status(&mut self) -> Result<IrqFlags> {
        let irq_mask: Vec<IrqFlag> = self.read_register()?;
        if irq_mask.len() != 0 {
            self.write_register(irq_mask.clone())?;
        }
        Ok(irq_mask.into())
    }

    fn get_mode(&mut self) -> Result<Mode> {
        let op_mode: LoraOpMode = self.read_register()?;
        Ok(op_mode.mode)
    }

    fn set_mode(&mut self, mode: Mode) -> Result<()> {
        // The original lib overwrites the full RegOpMode with the input, practically setting to 0 everithing apart the Mode field.
        // I don't think it is intentional, the internal call to get_op_mode may indicate an attempt to partial overwrite
        match self.get_pkt_type()? {
            PacketType::Lora => {
                let mut op_mode: LoraOpMode = self.read_register()?;
                op_mode.mode = mode;
                self.write_register(op_mode)
            }
            PacketType::Gfsk | PacketType::Ook => {
                let mut op_mode: GfskOpMode = self.read_register()?;
                op_mode.mode = mode;
                self.write_register(op_mode)
            }
        }
    }

    fn read_fifo(&mut self, data: &mut [u8]) -> Result<()> {
        self.hal.read(RegAddress::Fifo, data)
    }

    fn write_fifo(&mut self, data: &[u8]) -> Result<()> {
        self.hal.write(RegAddress::Fifo, data)
    }

    fn init_reg_defaults(&mut self) -> Result<()> {
        self.set_pkt_type(PacketType::Gfsk)?;
        self.write_register(Lna {
            lna_gain: LnaGain::G1,
            lna_boost_lf: LnaBoostLf::Default,
            reserved: 0x00,
            lna_boost_hf: LnaBoostHf::Boost,
        })?;
        self.set_pkt_type(PacketType::Gfsk)?;
        self.write_register(DioMapping {
            dio0_mapping: Dio0::RxDone,
            dio1_mapping: Dio1::RxTimeout,
            dio2_mapping: Dio2::FhssChangeChannel,
            dio3_mapping: Dio3::CadDone,
            dio4_mapping: Dio4::CadDetected,
            dio5_mapping: Dio5::Nop,
            map_preamble_detect: MapPreambleDetect::Rssi,
        })
    }
}

impl<T: Hal> Ral<T> for Sx1276<T> {
    fn new(hal: T) -> Self {
        // wrap the provided base HAL with chip-specific impl of primitives
        Sx1276 {
            hal: Sx1276Hal(hal),
            op_mode: Mode::Stdby,
            callbacks: HashMap::new(),
            packet_type: PacketType::Gfsk,
            is_ook_on: false,
        }
    }

    fn reset(&mut self) -> Result<()> {
        self.hal.reset()?;
        Ok(())
    }

    fn init(&mut self) -> Result<()> {
        // get_radio_id: unneeded?
        // set timer_handler (not for lora)
        self.callbacks.insert(pins::DIO_0, dio_0_irq_lora_handler);
        self.callbacks.insert(pins::DIO_1, dio_1_irq_lora_handler);
        self.callbacks.insert(pins::DIO_2, dio_2_irq_lora_handler);
        self.hal.dio_irq_attach()?; // store them in sx1276_hal?
        self.init_reg_defaults()?;
        Ok(())
    }

    fn set_sleep(&mut self) -> Result<()> {
        self.set_mode(Mode::Sleep)
    }

    fn set_pkt_type(&mut self, packet_type: PacketType) -> Result<()> {
        if packet_type == self.get_pkt_type()? {
            return Ok(());
        }
        self.set_sleep()?;
        let dio_mapping: DioMapping;
        match packet_type {
            PacketType::Gfsk => {
                let mut op_mode: GfskOpMode = self.read_register()?;
                op_mode.long_range_mode = false;
                op_mode.modulation_type = GfskModulationType::Fsk;
                self.write_register(op_mode)?;

                dio_mapping = DioMapping {
                    dio0_mapping: Dio0::RxDone,
                    dio1_mapping: Dio1::RxTimeout,
                    dio2_mapping: Dio2::FhssChangeChannel,
                    dio3_mapping: Dio3::CadDone,
                    dio4_mapping: Dio4::CadDetected,
                    dio5_mapping: Dio5::Nop,
                    map_preamble_detect: MapPreambleDetect::Rssi,
                };
            }
            PacketType::Ook => {
                let mut op_mode: GfskOpMode = self.read_register()?;
                op_mode.long_range_mode = false;
                op_mode.modulation_type = GfskModulationType::Ook;
                self.write_register(op_mode)?;

                dio_mapping = DioMapping {
                    dio0_mapping: Dio0::RxDone,
                    dio1_mapping: Dio1::RxTimeout,
                    dio2_mapping: Dio2::FhssChangeChannel,
                    dio3_mapping: Dio3::CadDone,
                    dio4_mapping: Dio4::CadDetected,
                    dio5_mapping: Dio5::Nop,
                    map_preamble_detect: MapPreambleDetect::Rssi,
                };
            }
            PacketType::Lora => {
                let mut op_mode: LoraOpMode = self.read_register()?;
                op_mode.long_range_mode = true;
                self.write_register(op_mode)?;

                dio_mapping = DioMapping {
                    dio0_mapping: Dio0::RxDone,
                    dio1_mapping: Dio1::RxTimeout,
                    dio2_mapping: Dio2::FhssChangeChannel,
                    dio3_mapping: Dio3::CadDone,
                    dio4_mapping: Dio4::CadDetected,
                    dio5_mapping: Dio5::ModeReady,
                    map_preamble_detect: MapPreambleDetect::Rssi,
                };
            }
        }

        self.write_register(dio_mapping)?;

        self.packet_type = packet_type;
        self.is_ook_on = packet_type == PacketType::Ook;
        Ok(())
    }

    fn get_pkt_type(&mut self) -> Result<PacketType> {
        let op_mode: GfskOpMode = self.read_register()?;
        if op_mode.long_range_mode {
            self.packet_type = PacketType::Lora;
        } else if op_mode.modulation_type == GfskModulationType::Fsk {
            self.packet_type = PacketType::Gfsk;
            self.is_ook_on = false;
        } else {
            self.packet_type = PacketType::Ook;
            self.is_ook_on = true;
        }
        Ok(self.packet_type)
    }

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<u8>> {
        self.hal.poll_interrupts(reset_pending, timeout)
    }
}

fn dio_0_irq_lora_handler<T: Hal>(ral: &mut Sx1276<T>) -> Result<Option<IrqOutcome>> {
    match ral.op_mode {
        Mode::Rx | Mode::RxSingle => {
            // RxDone interrupt
            ral.clear_lora_irq_status(&[IrqFlag::RxDone])?;

            if ral.get_lora_irq_status()?.payload_crc_error {
                ral.clear_lora_irq_status(&[IrqFlag::PayloadCrcError])?;
                // sx127x_hal_timer_stop: managed by poll_interrrupts
                return Ok(Some(IrqOutcome::PayloadCrcError));
            }

            let RxNbBytes(n) = ral.read_register()?;

            let FifoRxCurrentAddr(reg_value) = ral.read_register()?;
            ral.write_register(FifoAddrPtr(reg_value))?;

            let mut data = vec![0u8; n];
            ral.read_fifo(&mut data)?;

            // sx127x_hal_timer_stop: managed by poll_interrrupts
            Ok(Some(IrqOutcome::RxDone(data)))
        }
        Mode::Tx => {
            // TxDone interrupt
            // sx127x_hal_timer_stop: managed by poll_interrrupts
            ral.clear_lora_irq_status(&[IrqFlag::TxDone])?;
            Ok(Some(IrqOutcome::TxDone))
        }
        Mode::Cad => {
            let flags = ral.get_and_clear_lora_irq_status()?;
            if flags.cad_detected {
                Ok(Some(IrqOutcome::CadDetected))
            } else if flags.cad_done {
                Ok(Some(IrqOutcome::CadDone))
            } else {
                Ok(None)
            }
        }
        _ => Ok(None),
    }
}

fn dio_1_irq_lora_handler<T: Hal>(ral: &mut Sx1276<T>) -> Result<Option<IrqOutcome>> {
    if ral.hal.get_dio_1_pin_state()? == 0 {
        return Ok(None);
    }
    match ral.op_mode {
        Mode::Rx | Mode::RxSingle => {
            // Sync time out
            // sx127x_hal_timer_stop: managed by poll_interrrupts
            ral.clear_lora_irq_status(&[IrqFlag::RxTimeout])?;
            Ok(Some(IrqOutcome::RxTimeout))
        }
        _ => Ok(None),
    }
}

fn dio_2_irq_lora_handler<T: Hal>(_: &mut Sx1276<T>) -> Result<Option<IrqOutcome>> {
    Ok(None)
}
