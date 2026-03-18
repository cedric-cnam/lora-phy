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

mod error;
mod registers;

pub mod bsp;
pub use error::Error;

///////////////////////////////////
// SX1276 RAL implementation

use std::result::Result;
use std::{thread, time};

use crate::hal::{Hal, IrqMode, PullMode};

use super::{IrqFlag, IrqOutcome, ParamsLora, Ral};
use super::{LoraModParams, LoraPktParams, PacketType, SpreadingFactor};

use bsp::Bsp;
use registers::*;

const SX1276_VERSION: u8 = 0x12;

/// Threshold between low and high RF bands (i.e.: 433 MHz and 868/915 MHz)
pub const RF_FREQUENCY_MID_BAND_THRESHOLD: u32 = 525000000;

/* Functions that go here are sx127x_hal_ */

// private radio hardware abstraction layer implementation
struct Sx1276Hal<T>(T);

impl<T> Sx1276Hal<T>
where
    T: Hal,
    Error<T>: From<T::Error>,
{
    fn version() -> u8 {
        SX1276_VERSION
    }

    fn write(&mut self, addr: RegAddress, data: &[u8]) -> Result<(), Error<T>> {
        let hal = &mut self.0;
        hal.gpio_set_value(T::NSS, 0)?;
        hal.spi_write(&[addr as u8 | 0x80])?;
        hal.spi_write(data)?;
        hal.gpio_set_value(T::NSS, 1)?;
        Ok(())
    }

    fn read(&mut self, addr: RegAddress, data: &mut [u8]) -> Result<(), Error<T>> {
        let hal = &mut self.0;
        hal.gpio_set_value(T::NSS, 0)?;
        hal.spi_write(&[addr as u8 & !0x80])?;
        hal.spi_read(data)?;
        hal.gpio_set_value(T::NSS, 1)?;
        Ok(())
    }

    fn reset(&mut self) -> Result<(), Error<T>> {
        let hal = &mut self.0;
        hal.gpio_init_out(T::NRST, 0)?;
        thread::sleep(time::Duration::from_micros(1000));
        hal.gpio_init_in(T::NRST, PullMode::Off, IrqMode::Disabled)?;
        thread::sleep(time::Duration::from_micros(6000));
        Ok(())
    }

    fn get_dio_1_pin_state(&mut self) -> Result<u8, Error<T>> {
        Ok(self.0.gpio_get_value(T::DIO_1)?)
    }

    fn dio_irq_attach(&mut self) -> Result<(), Error<T>> {
        let hal = &mut self.0;
        hal.gpio_irq_attach(T::DIO_0)?;
        hal.gpio_irq_attach(T::DIO_1)?;
        hal.gpio_irq_attach(T::DIO_2)?;
        Ok(())
    }

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<u8>, Error<T>> {
        Ok(self.0.poll_interrupts(reset_pending, timeout)?)
    }
}

/* Functions that go here are ral_ */

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PaSelect {
    #[default]
    Rfo,
    PaBoost,
}

impl PaSelect {
    fn from(value: u8) -> Self {
        match value {
            0 => PaSelect::Rfo,
            1 => PaSelect::PaBoost,
            _ => unreachable!(),
        }
    }
}

/// Trimming of OCP current in mA
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum OcpTrim {
    MA45, // I_max = 45 + 5 * OcpTrim as u8 [mA] up to 120mA
    MA50,
    MA55,
    MA60,
    MA65,
    MA70,
    MA75,
    MA80,
    MA85,
    MA90,
    MA95,
    #[default]
    MA100,
    MA105,
    MA110,
    MA115,
    MA120,
    MA130, // I_max = -30 + 10 * OcpTrim as u8 [mA] up to 240mA
    MA140,
    MA150,
    MA160,
    MA170,
    MA180,
    MA190,
    MA200,
    MA210,
    MA220,
    MA230,
    MA240, // I_max = 240mA for higher register values
    MAX,
}

impl OcpTrim {
    fn from(value: u8) -> Self {
        match value {
            0 => OcpTrim::MA45,
            1 => OcpTrim::MA50,
            2 => OcpTrim::MA55,
            3 => OcpTrim::MA60,
            4 => OcpTrim::MA65,
            5 => OcpTrim::MA70,
            6 => OcpTrim::MA75,
            7 => OcpTrim::MA80,
            8 => OcpTrim::MA85,
            9 => OcpTrim::MA90,
            10 => OcpTrim::MA95,
            11 => OcpTrim::MA100,
            12 => OcpTrim::MA105,
            13 => OcpTrim::MA110,
            14 => OcpTrim::MA115,
            15 => OcpTrim::MA120,
            16 => OcpTrim::MA130,
            17 => OcpTrim::MA140,
            18 => OcpTrim::MA150,
            19 => OcpTrim::MA160,
            20 => OcpTrim::MA170,
            21 => OcpTrim::MA180,
            22 => OcpTrim::MA190,
            23 => OcpTrim::MA200,
            24 => OcpTrim::MA210,
            25 => OcpTrim::MA220,
            26 => OcpTrim::MA230,
            27 => OcpTrim::MA240,
            _ => OcpTrim::MAX,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PaRampTime {
    MS3_4,
    MS2,
    MS1,
    US500,
    US250,
    US125,
    US100,
    US62,
    US50,
    #[default]
    US40,
    US31,
    US25,
    US20,
    US15,
    US12,
    US10,
}

impl PaRampTime {
    fn from(value: u8) -> Self {
        match value {
            0 => PaRampTime::MS3_4,
            1 => PaRampTime::MS2,
            2 => PaRampTime::MS1,
            3 => PaRampTime::US500,
            4 => PaRampTime::US250,
            5 => PaRampTime::US125,
            6 => PaRampTime::US100,
            7 => PaRampTime::US62,
            8 => PaRampTime::US50,
            9 => PaRampTime::US40,
            10 => PaRampTime::US31,
            11 => PaRampTime::US25,
            12 => PaRampTime::US20,
            13 => PaRampTime::US15,
            14 => PaRampTime::US12,
            15 => PaRampTime::US10,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct PaCfgParams {
    pub pa_select: PaSelect,
    pub is_20_dbm_output_on: bool,
}

pub struct Sx1276Ral<T> {
    hal: Sx1276Hal<T>,
    // Public API handling state
    pkt_type: PacketType,
    pa_cfg_params: PaCfgParams,
    rf_freq_in_hz: u32,
    lora_mod_params: LoraModParams,
    lora_pkt_params: LoraPktParams,
    // Private API handling state
    op_mode: OpMode,
    is_ook_on: bool,
    invert_iq_is_on: bool,
    // LoRa
    lora_timeout_nb_of_symbols: u16,
    // Registers
    reg_dio_mapping: RegDioMapping,
    reg_pa_config: RegPaConfig,
    reg_ocp: RegOcp,
    reg_pa_dac: RegPaDac,
    reg_lora_sync_word: RegSyncWord,
}

impl<T> Sx1276Ral<T>
where
    T: Hal,
    Error<T>: From<T::Error> + From<registers::Error>,
{
    fn read_register<R: Register<L>, const L: usize>(&mut self) -> Result<R, Error<T>> {
        let mut buffer = [0u8; L];
        self.hal.read(R::ADDRESS, &mut buffer)?;
        Ok(R::decode(&buffer))
    }

    fn write_register<R: Register<L>, const L: usize>(&mut self, reg: R) -> Result<(), Error<T>> {
        let buffer = reg.encode();
        self.hal.write(R::ADDRESS, &buffer)
    }

    fn read_fifo(&mut self, data: &mut [u8]) -> Result<(), Error<T>> {
        self.hal.read(RegAddress::Fifo, data)
    }

    fn write_fifo(&mut self, data: &[u8]) -> Result<(), Error<T>> {
        self.hal.write(RegAddress::Fifo, data)
    }

    fn clear_lora_irq_status(&mut self, flags: &[IrqFlag]) -> Result<(), Error<T>> {
        let flags: Vec<IrqFlag> = flags.iter().cloned().collect();
        self.write_register(RegIrqFlags::from(flags))
    }

    fn get_lora_irq_status(&mut self) -> Result<RegIrqFlags, Error<T>> {
        self.read_register()
    }

    fn get_and_clear_lora_irq_status(&mut self) -> Result<RegIrqFlags, Error<T>> {
        let irq_mask: RegIrqFlags = self.read_register()?;
        if Vec::<IrqFlag>::from(irq_mask).len() != 0 {
            self.write_register(irq_mask)?;
        }
        Ok(irq_mask)
    }

    fn get_pkt_type(&mut self) -> Result<PacketType, Error<T>> {
        let op_mode: GfskRegOpMode = self.read_register()?;
        if op_mode.long_range_mode {
            self.pkt_type = PacketType::Lora;
        } else if op_mode.modulation_type == GfskModulationType::Fsk {
            self.pkt_type = PacketType::Gfsk;
            self.is_ook_on = false;
        } else {
            self.pkt_type = PacketType::Ook;
            self.is_ook_on = true;
        }
        Ok(self.pkt_type)
    }

    fn get_op_mode(&mut self) -> Result<OpMode, Error<T>> {
        let op_mode: LoraRegOpMode = self.read_register()?;
        Ok(op_mode.mode)
    }

    fn set_op_mode(&mut self, mode: OpMode) -> Result<(), Error<T>> {
        // The original lib overwrites the full RegOpMode with the input, practically setting to 0 everithing apart the Mode field.
        // I don't think it is intentional, the internal call to get_op_mode may indicate an attempt to partial overwrite
        match self.get_pkt_type()? {
            PacketType::Lora => {
                let mut op_mode: LoraRegOpMode = self.read_register()?;
                op_mode.mode = mode;
                self.write_register(op_mode)
            }
            PacketType::Gfsk | PacketType::Ook => {
                let mut op_mode: GfskRegOpMode = self.read_register()?;
                op_mode.mode = mode;
                self.write_register(op_mode)
            }
        }
    }

    fn set_ocp_value(&mut self, ocp_trim_value: OcpTrim) -> Result<(), Error<T>> {
        let reg_ocp = RegOcp {
            ocp_on: true,
            ocp_trim: ocp_trim_value,
        };
        self.write_register(reg_ocp)?;
        self.reg_ocp = reg_ocp;
        Ok(())
    }

    fn set_pa_cfg(&mut self, params: PaCfgParams) {
        self.pa_cfg_params = params;
    }

    fn set_tx_params(&mut self, pwr_in_dbm: i8, pa_ramp: PaRampTime) -> Result<(), Error<T>> {
        let mut pa_config: RegPaConfig = self.read_register()?;
        let mut pa_dac: RegPaDac = self.read_register()?;

        // ! STATE DEPENDENT CONFIGS obtained by BSP get_tx_cfg, pass them by param?
        pa_config.pa_select = self.pa_cfg_params.pa_select;
        pa_dac.pa_dac = self.pa_cfg_params.is_20_dbm_output_on.into();

        match self.pa_cfg_params.pa_select {
            PaSelect::PaBoost => {
                if self.pa_cfg_params.is_20_dbm_output_on {
                    pa_config.output_power = (pwr_in_dbm - 5).try_into()?; // SX1276MB1LAS EU868: pwr ∈ [5,20] -> cfg=pwr-5
                } else {
                    pa_config.output_power = (pwr_in_dbm - 2).try_into()?; // SX1276MB1LAS EU433: pwr ∈ [2,17] -> cfg=pwr-2
                }
            }
            PaSelect::Rfo => {
                if pwr_in_dbm > 0 {
                    pa_config.max_power = MaxPower::DBM15;
                    pa_config.output_power = (pwr_in_dbm).try_into()?; // SX1276MB1MAS: pwr ∈ [1,15] -> cfg=pwr
                } else {
                    pa_config.max_power = MaxPower::DBM10_8;
                    pa_config.output_power = (pwr_in_dbm + 4).try_into()?; // SX1276MB1MAS: pwr ∈ [-4,0] -> cfg=pwr+4
                }
            }
        }

        // Always sets PaRampTime to 40us
        pa_config.pa_ramp_time = pa_ramp;

        self.write_register(pa_config)?;
        self.write_register(pa_dac)?;
        self.reg_pa_config = pa_config;
        self.reg_pa_dac = pa_dac;
        Ok(())
    }

    fn set_standby(&mut self) -> Result<(), Error<T>> {
        self.set_op_mode(OpMode::Stdby)?;
        self.op_mode = OpMode::Stdby;
        Ok(())
    }

    // init
    fn init_reg_defaults(&mut self) -> Result<(), Error<T>> {
        self.set_pkt_type(PacketType::Gfsk)?;
        self.write_register(RegLna {
            lna_gain: LnaGain::G1,
            lna_boost_lf: LnaBoostLf::Default,
            reserved: 0x00,
            lna_boost_hf: LnaBoostHf::Boost,
        })?;
        self.set_pkt_type(PacketType::Gfsk)?;
        self.write_register(RegDioMapping {
            dio0_mapping: Dio0::RxDone,
            dio1_mapping: Dio1::RxTimeout,
            dio2_mapping: Dio2::FhssChangeChannel,
            dio3_mapping: Dio3::CadDone,
            dio4_mapping: Dio4::CadDetected,
            dio5_mapping: Dio5::Nop,
            map_preamble_detect: MapPreambleDetect::Rssi,
        })
    }

    // setup_lora
    fn set_pkt_type(&mut self, pkt_type: PacketType) -> Result<(), Error<T>> {
        if pkt_type == self.get_pkt_type()? {
            return Ok(());
        }
        self.set_sleep()?;
        match pkt_type {
            PacketType::Gfsk => {
                let mut op_mode: GfskRegOpMode = self.read_register()?;
                op_mode.long_range_mode = false;
                op_mode.modulation_type = GfskModulationType::Fsk;
                self.write_register(op_mode)?;

                self.reg_dio_mapping = RegDioMapping {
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
                let mut op_mode: GfskRegOpMode = self.read_register()?;
                op_mode.long_range_mode = false;
                op_mode.modulation_type = GfskModulationType::Ook;
                self.write_register(op_mode)?;

                self.reg_dio_mapping = RegDioMapping {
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
                let mut op_mode: LoraRegOpMode = self.read_register()?;
                op_mode.long_range_mode = true;
                self.write_register(op_mode)?;

                self.reg_dio_mapping = RegDioMapping {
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

        self.write_register(self.reg_dio_mapping)?;

        self.pkt_type = pkt_type;
        self.is_ook_on = pkt_type == PacketType::Ook;
        Ok(())
    }

    fn set_rf_freq(&mut self, freq_in_hz: u32) -> Result<(), Error<T>> {
        self.write_register(RegFrf { freq_in_hz })?;
        self.rf_freq_in_hz = freq_in_hz;
        Ok(())
    }

    fn set_tx_cfg(&mut self, output_pwr_in_dbm: i8, rf_freq_in_hz: u32) -> Result<(), Error<T>> {
        // SX1276MB1LAS: in EU868 pa_select=BOOST, is_20_dbm_output_on=true, caps pwr values between 5 and 20
        // SX1276MB1MAS: pa_select=RFO, is_20_dbm_output_on=false, always caps pwr values between -4 and 15
        // Always sets PaRampTime to 40us
        let tx_cfg_output_params = T::Sx1276Bsp::get_tx_cfg(self, output_pwr_in_dbm, rf_freq_in_hz);

        // Store pa_cfg (i.e., pa_select, is_20_dbm_output_on) in RAL state
        self.set_pa_cfg(tx_cfg_output_params.pa_cfg);

        // Set non-default OCP trim if any
        let mut ocp_trim_value = OcpTrim::MA100;
        T::Sx1276Bsp::get_ocp_value(self, &mut ocp_trim_value);
        if ocp_trim_value != OcpTrim::MA100 {
            self.set_ocp_value(ocp_trim_value)?;
        }

        // SX1276MB1LAS: in EU caps pwr values between 5 and 20
        // SX1276MB1MAS: always caps pwr values between -4 and 15
        // Always sets PaRampTime to 40us
        self.set_tx_params(
            tx_cfg_output_params.chip_output_pwr_in_dbm_configured,
            tx_cfg_output_params.pa_ramp_time,
        )
    }

    fn set_lora_mod_params(&mut self, params: LoraModParams) -> Result<(), Error<T>> {
        let mut reg_config_1_2: RegModemConfig = self.read_register()?;
        let mut reg_config_3: RegModemConfig3 = self.read_register()?;
        reg_config_1_2.bw = params.bw;
        reg_config_1_2.coding_rate = params.cr;
        reg_config_1_2.sf = params.sf;
        reg_config_3.low_data_rate_optimize = params.low_data_rate_optimize;
        self.write_register(reg_config_1_2)?;
        self.write_register(reg_config_3)?;

        let mut reg_detect_optimize: RegDetectOptimize = self.read_register()?;
        let reg_detect_threshold = match params.sf {
            SpreadingFactor::SF6 => {
                reg_detect_optimize.detection_optimize = DetectionOptimize::SF6;
                RegDetectionThreshold::SF6
            }
            _ => {
                reg_detect_optimize.detection_optimize = DetectionOptimize::SF7ToSF12;
                RegDetectionThreshold::SF7ToSF12
            }
        };
        self.write_register(reg_detect_optimize)?;
        self.write_register(reg_detect_threshold)?;

        Ok(())
    }

    fn set_lora_pkt_params(&mut self, params: LoraPktParams) -> Result<(), Error<T>> {
        self.set_standby()?;

        self.write_register(RegFifoTxBaseAddr(0))?;

        let mut reg_config_1_2: RegModemConfig = self.read_register()?;
        reg_config_1_2.implicit_header_mode_on = params.implicit_header;
        reg_config_1_2.rx_payload_crc_on = params.crc_on;
        self.write_register(reg_config_1_2)?;

        self.write_register(RegPreambleLength(params.preamble_len_in_symb))?;
        self.write_register(RegPayloadLength(params.pld_len_in_bytes))?;

        self.invert_iq_is_on = params.invert_iq;
        self.lora_pkt_params = params;

        Ok(())
    }

    fn set_lora_symb_nb_timeout(&mut self, nb_of_symbs: u8) -> Result<(), Error<T>> {
        if nb_of_symbs != 0 {
            let mut reg_symb_timeout: RegSymbTimeout = self.read_register()?;
            reg_symb_timeout.symb_timeout = (nb_of_symbs as u16).try_into()?;
            self.write_register(reg_symb_timeout)?;
        }
        self.lora_timeout_nb_of_symbols = nb_of_symbs as u16;
        Ok(())
    }

    fn set_lora_sync_word(&mut self, sync_word: u8) -> Result<(), Error<T>> {
        self.write_register(RegSyncWord(sync_word))?;
        self.reg_lora_sync_word = RegSyncWord(sync_word);
        Ok(())
    }

    // set_tx
    fn update_lora_iq_inverted_regs(&mut self, is_tx_on: bool) -> Result<(), Error<T>> {
        let mut invert_iq: RegInvertIQ = self.read_register()?;
        let invert_iq2 = if self.invert_iq_is_on {
            if is_tx_on {
                invert_iq.invert_iq_rx = false; // receive Upchirps
                invert_iq.invert_iq_tx = false; // transmit Upchirps
            } else {
                invert_iq.invert_iq_rx = true; // receive Downchirps
                invert_iq.invert_iq_tx = true; // transmit Downchirps
            }
            RegInvertIQ2::Inverted
        } else {
            invert_iq.invert_iq_rx = true; // receive Downchirps
            invert_iq.invert_iq_tx = false; // transmit Upchirps
            RegInvertIQ2::Normal
        };
        self.write_register(invert_iq)?;
        self.write_register(invert_iq2)?;
        Ok(())
    }
}

// wrap the provided base HAL with chip-specific impl of primitives
impl<T> Ral<T> for Sx1276Ral<T>
where
    T: Hal,
    Error<T>: From<T::Error>,
{
    type Error = Error<T>;

    fn new(hal: T) -> Self {
        // default reg values
        Sx1276Ral {
            hal: Sx1276Hal(hal),
            pkt_type: Default::default(),
            pa_cfg_params: Default::default(),
            rf_freq_in_hz: RegFrf::default().freq_in_hz,
            lora_mod_params: Default::default(),
            lora_pkt_params: Default::default(),
            op_mode: Default::default(),
            is_ook_on: Default::default(),
            invert_iq_is_on: Default::default(),
            lora_timeout_nb_of_symbols: SymbTimeout::default().into(),
            reg_dio_mapping: Default::default(),
            reg_pa_config: Default::default(),
            reg_ocp: Default::default(),
            reg_pa_dac: Default::default(),
            reg_lora_sync_word: Default::default(),
        }
    }

    fn reset(&mut self) -> Result<(), Error<T>> {
        self.hal.reset()?;
        Ok(())
    }

    fn init(&mut self) -> Result<(), Error<T>> {
        // get_radio_id: unneeded?
        // set timer_handler (not for lora)
        self.hal.dio_irq_attach()?; // store them in sx1276_hal?
        self.init_reg_defaults()?;
        Ok(())
    }

    fn set_sleep(&mut self) -> Result<(), Error<T>> {
        self.set_op_mode(OpMode::Sleep)?;
        self.op_mode = OpMode::Sleep;
        Ok(())
    }

    fn setup_lora(&mut self, params: ParamsLora) -> Result<(), Error<T>> {
        self.set_pkt_type(PacketType::Lora)?;
        self.set_rf_freq(params.rf_freq_in_hz)?;
        self.set_tx_cfg(params.output_pwr_in_dbm, params.rf_freq_in_hz)?;
        self.set_lora_mod_params(params.mod_params)?;
        self.set_lora_pkt_params(params.pkt_params)?;
        self.set_lora_symb_nb_timeout(params.symb_nb_timeout)?;
        self.set_lora_sync_word(params.sync_word)?;
        Ok(())
    }

    fn set_dio_irq_params(&mut self, irq: Vec<IrqFlag>) -> Result<(), Error<T>> {
        if self.pkt_type == PacketType::Lora {
            self.write_register(RegIrqFlagsMask(irq.clone()))?;
        }
        Ok(())
    }

    fn set_pkt_payload(&mut self, buffer: &[u8]) -> Result<(), Error<T>> {
        // write_buffer
        match self.pkt_type {
            PacketType::Lora => {
                self.write_register(RegPayloadLength::try_from(buffer.len())?)?;
                self.write_register(RegFifoTxBaseAddr(0))?;
                self.write_register(RegFifoAddrPtr(0))?;
                self.write_fifo(buffer)?;
            }
            _ => unimplemented!(),
        }
        Ok(())
    }

    fn set_tx(&mut self) -> Result<(), Error<T>> {
        match self.pkt_type {
            PacketType::Lora => {
                self.update_lora_iq_inverted_regs(true)?;
                self.reg_dio_mapping.dio0_mapping = Dio0::TxDone;
            }
            _ => unimplemented!(),
        }
        self.write_register(self.reg_dio_mapping)?;
        self.op_mode = OpMode::Tx;
        self.set_op_mode(OpMode::Tx)
    }

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<IrqOutcome>, Error<T>> {
        if let Some(pin) = self.hal.poll_interrupts(reset_pending, timeout)? {
            match pin {
                x if x == T::DIO_0 => dio_0_irq_lora_handler(self),
                x if x == T::DIO_1 => dio_1_irq_lora_handler(self),
                x if x == T::DIO_2 => dio_2_irq_lora_handler(self),
                _ => Ok(None),
            }
        } else {
            Ok(None)
        }
    }
}

fn dio_0_irq_lora_handler<T>(ral: &mut Sx1276Ral<T>) -> Result<Option<IrqOutcome>, Error<T>>
where
    T: Hal,
    Error<T>: From<T::Error>,
{
    match ral.op_mode {
        OpMode::Rx | OpMode::RxSingle => {
            // RxDone interrupt
            ral.clear_lora_irq_status(&[IrqFlag::RxDone])?;

            if ral.get_lora_irq_status()?.payload_crc_error {
                ral.clear_lora_irq_status(&[IrqFlag::PayloadCrcError])?;
                // sx127x_hal_timer_stop: managed by poll_interrrupts
                return Ok(Some(IrqOutcome::PayloadCrcError));
            }

            let RegRxNbBytes(n) = ral.read_register()?;

            let RegFifoRxCurrentAddr(reg_value) = ral.read_register()?;
            ral.write_register(RegFifoAddrPtr(reg_value))?;

            let mut data = vec![0u8; n];
            ral.read_fifo(&mut data)?;

            // sx127x_hal_timer_stop: managed by poll_interrrupts
            Ok(Some(IrqOutcome::RxDone(data)))
        }
        OpMode::Tx => {
            // TxDone interrupt
            // sx127x_hal_timer_stop: managed by poll_interrrupts
            ral.clear_lora_irq_status(&[IrqFlag::TxDone])?;
            Ok(Some(IrqOutcome::TxDone))
        }
        OpMode::Cad => {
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

fn dio_1_irq_lora_handler<T: Hal>(ral: &mut Sx1276Ral<T>) -> Result<Option<IrqOutcome>, Error<T>>
where
    T: Hal,
    Error<T>: From<T::Error>,
{
    if ral.hal.get_dio_1_pin_state()? == 0 {
        return Ok(None);
    }
    match ral.op_mode {
        OpMode::Rx | OpMode::RxSingle => {
            // Sync time out
            // sx127x_hal_timer_stop: managed by poll_interrrupts
            ral.clear_lora_irq_status(&[IrqFlag::RxTimeout])?;
            Ok(Some(IrqOutcome::RxTimeout))
        }
        _ => Ok(None),
    }
}

fn dio_2_irq_lora_handler<T: Hal>(_: &mut Sx1276Ral<T>) -> Result<Option<IrqOutcome>, Error<T>>
where
    T: Hal,
    Error<T>: From<T::Error>,
{
    Ok(None)
}
