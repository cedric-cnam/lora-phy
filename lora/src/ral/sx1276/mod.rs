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
mod hal;
mod registers;

pub mod bsp;

///////////////////////////////////
// SX1276 RAL implementation

use std::result::Result;
use std::sync::OnceLock;
use std::time;

use crate::hal::Hal;

use super::defs;
use super::{IrqOutcome, Ral};

use bsp::Bsp;
use defs::*;
use registers::*;

pub use error::Error;

pub static LOG_REGISTERS: OnceLock<bool> = OnceLock::new();

/// Threshold between low and high RF bands (i.e.: 433 MHz and 868/915 MHz)
pub const RF_FREQUENCY_MID_BAND_THRESHOLD: u32 = 525000000;

/* Functions that go here are ral_ */

#[derive(Clone, Copy, PartialEq, Debug, Default)]
enum PacketType {
    Lora,
    #[default]
    Gfsk,
    Ook,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct PaCfgParams {
    pub pa_select: PaSelect,
    pub is_20_dbm_output_on: bool,
}

type IrqCallback<T> = fn(ral: &mut Sx1276Ral<T>) -> Result<Option<IrqOutcome>, Error<T>>;

#[derive(Debug)]
pub struct Sx1276Ral<T: Hal> {
    hal: hal::Sx1276Hal<T>,
    // Public API handling state
    pkt_type: PacketType,
    pa_cfg_params: PaCfgParams,
    rf_freq_in_hz: u32,
    lora_mod_params: ModParams,
    lora_pkt_params: PktParams,
    // Private API handling state
    op_mode: OpMode,
    is_ook_on: bool,
    is_rx_continuous: bool,
    invert_iq_is_on: bool,
    // LoRa
    lora_timeout_nb_of_symbols: u16,
    // Registers
    reg_dio_mapping: RegDioMapping,
    reg_pa_config: RegPaConfig,
    reg_ocp: RegOcp,
    reg_pa_dac: RegPaDac,
    reg_lora_sync_word: RegSyncWord,
    // poll IRQ timeout callback
    poll_irq_timeout_callback: IrqCallback<T>,
}

impl<T> Sx1276Ral<T>
where
    T: Hal,
    Error<T>: From<T::Error> + From<registers::Error>,
{
    fn read_register<R: Register<L>, const L: usize>(&mut self) -> Result<R, Error<T>> {
        let mut buffer = [0u8; L];
        self.hal.read(R::ADDRESS, &mut buffer)?;
        let reg = R::decode(&buffer);
        if LOG_REGISTERS.get().is_some_and(|&x| x) {
            println!("read:  {:#04x} {:?}", R::ADDRESS as u8, reg);
        }
        Ok(reg)
    }

    fn write_register<R: Register<L>, const L: usize>(&mut self, reg: R) -> Result<(), Error<T>> {
        if LOG_REGISTERS.get().is_some_and(|&x| x) {
            println!("write: {:#04x} {:?}", R::ADDRESS as u8, reg);
        }
        let buffer = reg.encode();
        Ok(self.hal.write(R::ADDRESS, &buffer)?)
    }

    fn read_fifo(&mut self, data: &mut [u8]) -> Result<(), Error<T>> {
        Ok(self.hal.read(RegAddress::Fifo, data)?)
    }

    fn write_fifo(&mut self, data: &[u8]) -> Result<(), Error<T>> {
        Ok(self.hal.write(RegAddress::Fifo, data)?)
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
        let op_mode: RegOpMode = self.read_register()?;
        if op_mode.long_range_mode {
            self.pkt_type = PacketType::Lora;
        } else if op_mode.modulation_type == ModulationType::Fsk {
            self.pkt_type = PacketType::Gfsk;
            self.is_ook_on = false;
        } else {
            self.pkt_type = PacketType::Ook;
            self.is_ook_on = true;
        }
        Ok(self.pkt_type)
    }

    fn get_op_mode(&mut self) -> Result<OpMode, Error<T>> {
        let op_mode: RegOpMode = self.read_register()?;
        Ok(op_mode.mode)
    }

    fn set_op_mode(&mut self, op_mode: OpMode) -> Result<(), Error<T>> {
        // The original lib overwrites the full RegOpMode with the input,
        // practically setting to 0 everything apart the Mode field...
        let _ = self.get_op_mode()?; // logging
        self.write_register(RegOpMode {
            mode: op_mode,
            ..Default::default()
        })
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
        // SX127X_REG_COMMON_LNA
        self.set_pkt_type(PacketType::Gfsk)?;
        self.write_register(RegLna {
            lna_gain: LnaGain::G1,
            lna_boost_lf: LnaBoostLf::Default,
            reserved: 0x00,
            lna_boost_hf: LnaBoostHf::Boost,
        })?;
        // SX127X_REG_GFSK_RX_CONFIG
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::FifoAddrPtr, &[0x1E])?;
        // SX127X_REG_GFSK_RSSI_CONFIG
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::FifoTxBaseAddr, &[0xD2])?;
        // SX127X_REG_GFSK_AFC_FEI
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::PktRssiValue, &[0x01])?;
        // SX127X_REG_GFSK_PREAMBLE_DETECT
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::SymbTimeoutLsb, &[0xAA])?;
        // SX127X_REG_GFSK_OSC
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::HopPeriod, &[0x07])?;
        // SX127X_REG_GFSK_SYNC_CONFIG
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::GfskSyncConfig, &[0x92])?;
        // SX127X_REG_GFSK_SYNC_VALUE_1
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::FeiMsb, &[0xC1])?;
        // SX127X_REG_GFSK_SYNC_VALUE_2
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::FeiMid, &[0x94])?;
        // SX127X_REG_GFSK_SYNC_VALUE_3
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::FeiLsb, &[0xC1])?;
        // SX127X_REG_GFSK_PACKET_CONFIG_1
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::IfFreq2, &[0xD8])?;
        // SX127X_REG_GFSK_FIFO_THRESH
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::GfskFifoThresh, &[0x9F])?;
        // SX127X_REG_GFSK_IMAGE_CAL
        self.set_pkt_type(PacketType::Gfsk)?;
        self.hal.write(RegAddress::InvertIQ2, &[0x02])?;
        // SX127X_REG_COMMON_DIO_MAPPING_1 SX127X_REG_COMMON_DIO_MAPPING_2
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
                let mut op_mode: RegOpMode = self.read_register()?;
                op_mode.long_range_mode = false;
                op_mode.modulation_type = ModulationType::Fsk;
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
                let mut op_mode: RegOpMode = self.read_register()?;
                op_mode.long_range_mode = false;
                op_mode.modulation_type = ModulationType::Ook;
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
                let mut op_mode: RegOpMode = self.read_register()?;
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

    fn set_lora_mod_params(&mut self, params: ModParams) -> Result<(), Error<T>> {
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
                RegDetectionThreshold(DetectionThreshold::SF6)
            }
            _ => {
                reg_detect_optimize.detection_optimize = DetectionOptimize::SF7ToSF12;
                RegDetectionThreshold(DetectionThreshold::SF7ToSF12)
            }
        };
        self.write_register(reg_detect_optimize)?;
        self.write_register(reg_detect_threshold)?;

        Ok(())
    }

    fn set_lora_pkt_params(&mut self, params: PktParams) -> Result<(), Error<T>> {
        self.set_standby()?;

        self.write_register(RegFifoTxBaseAddr(0))?;

        let mut reg_config_1_2: RegModemConfig = self.read_register()?;
        reg_config_1_2.implicit_header_mode_on = params.implicit_header;
        reg_config_1_2.rx_payload_crc_on = params.crc_on;
        self.write_register(reg_config_1_2)?;

        self.write_register(RegPreambleLength(params.preamble_len_in_symb))?;
        self.write_register(RegPayloadLength(params.pld_len_in_bytes))?;
        self.write_register(RegMaxPayloadLength(params.pld_len_in_bytes))?;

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
                invert_iq.invert_iq_tx = false; // transmit Downchirp
            } else {
                invert_iq.invert_iq_rx = true; // receive Downchirps -> RX default
                invert_iq.invert_iq_tx = true; // transmit Upchirps
            }
            RegInvertIQ2(InvertIQ2::Inverted)
        } else {
            invert_iq.invert_iq_rx = false; // receive Upchirps
            invert_iq.invert_iq_tx = true; // transmit Upchirps -> TX default
            RegInvertIQ2(InvertIQ2::Normal)
        };
        self.write_register(invert_iq)?;
        self.write_register(invert_iq2)?;
        Ok(())
    }

    // set_rx
    fn fix_lora_500_khz_bw_sensitivity(&mut self) -> Result<(), Error<T>> {
        // ERRATA 2.1 - Sensitivity Optimization with a 500 kHz Bandwidth
        if self.lora_mod_params.bw == Bandwidth::KHz500 {
            self.write_register(RegHighBwOptimize1(HighBwOptimize1::KHz500Bw))?;
            if self.rf_freq_in_hz > RF_FREQUENCY_MID_BAND_THRESHOLD {
                self.write_register(RegHighBwOptimize2(HighBwOptimize2::KHz500BwHighFreq))
            } else {
                self.write_register(RegHighBwOptimize2(HighBwOptimize2::KHz500BwLowFreq))
            }
        } else {
            // Only write RegHighBwOptimize2 when a bandwidth of 500 kHz is being used
            // For all other bandwidths this parameter is automatically selected by the radio
            self.write_register(RegHighBwOptimize1(HighBwOptimize1::Default))
        }
    }

    fn get_lora_bw_in_hz(&mut self, bw: Bandwidth) -> u32 {
        match bw {
            Bandwidth::KHz7_8 => 7812,
            Bandwidth::KHz10_4 => 10417,
            Bandwidth::KHz15_6 => 15625,
            Bandwidth::KHz20_8 => 20833,
            Bandwidth::KHz31_25 => 31250,
            Bandwidth::KHz41_7 => 41667,
            Bandwidth::KHz62_5 => 62500,
            Bandwidth::KHz125 => 125000,
            Bandwidth::KHz250 => 250000,
            Bandwidth::KHz500 => 500000,
        }
    }

    fn fix_lora_rx_spurious_signal(&mut self) -> Result<(), Error<T>> {
        let mut rf_freq_in_hz = self.rf_freq_in_hz;
        let mut is_auto_if_on = false;
        let mut if_freq = RegIfFreq::default();

        match self.lora_mod_params.bw {
            Bandwidth::KHz7_8 => {
                if_freq.0 = 0x48;
                rf_freq_in_hz += self.get_lora_bw_in_hz(self.lora_mod_params.bw);
            }
            Bandwidth::KHz10_4
            | Bandwidth::KHz15_6
            | Bandwidth::KHz20_8
            | Bandwidth::KHz31_25
            | Bandwidth::KHz41_7 => {
                if_freq.0 = 0x44;
                rf_freq_in_hz += self.get_lora_bw_in_hz(self.lora_mod_params.bw);
            }
            Bandwidth::KHz62_5 | Bandwidth::KHz125 | Bandwidth::KHz250 => {
                if_freq.0 = 0x40;
            }
            Bandwidth::KHz500 => {
                is_auto_if_on = true;
            }
        }

        let mut reg_value: RegDetectOptimize = self.read_register()?;
        reg_value.automatic_if_on = is_auto_if_on;
        self.write_register(reg_value)?;

        if !is_auto_if_on {
            self.write_register(if_freq)?;
            self.set_rf_freq(rf_freq_in_hz)?;
        }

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
            hal: hal::Sx1276Hal(hal),
            pkt_type: Default::default(),
            pa_cfg_params: Default::default(),
            rf_freq_in_hz: RegFrf::default().freq_in_hz,
            lora_mod_params: Default::default(),
            lora_pkt_params: Default::default(),
            op_mode: Default::default(),
            is_ook_on: Default::default(),
            is_rx_continuous: Default::default(),
            invert_iq_is_on: Default::default(),
            lora_timeout_nb_of_symbols: SymbTimeout::default().into(),
            reg_dio_mapping: Default::default(),
            reg_pa_config: Default::default(),
            reg_ocp: Default::default(),
            reg_pa_dac: Default::default(),
            reg_lora_sync_word: Default::default(),
            poll_irq_timeout_callback: default_poll_irq_timeout_handler,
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

    fn setup_lora(&mut self, params: Params) -> Result<(), Error<T>> {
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

    fn set_rx(&mut self, rx_type: RxType) -> Result<(), Self::Error> {
        // sx127x_hal_timer_stop: managed by poll_interrupts

        match self.pkt_type {
            PacketType::Lora => {
                self.update_lora_iq_inverted_regs(false)?;
                self.reg_dio_mapping.dio0_mapping = Dio0::RxDone;
            }
            PacketType::Gfsk | PacketType::Ook => unimplemented!(),
        }

        self.write_register(self.reg_dio_mapping)?;

        if self.pkt_type == PacketType::Lora {
            self.fix_lora_500_khz_bw_sensitivity()?;
            self.fix_lora_rx_spurious_signal()?;
            self.write_register(RegFifoAddrPtr(0))?;
        }

        self.is_rx_continuous = false;
        match rx_type {
            RxType::Single => {
                // Rx Single
                match self.pkt_type {
                    PacketType::Lora => {
                        // LoRa - Rx Single timeout is set by set_lora_symb_nb_timeout
                        self.op_mode = OpMode::RxSingle;
                    }
                    PacketType::Gfsk | PacketType::Ook => {
                        // GFSK/OOK - Rx Single timeout not possible in GFSK
                        return Err(Error::RxSingleTimeoutGfsk);
                    }
                }
            }
            RxType::Continuous => {
                // Rx continuous
                self.is_rx_continuous = true;
                self.op_mode = OpMode::Rx;
            }
            RxType::TimeoutMs(_) => {
                // Rx operation for given time period
                match self.pkt_type {
                    PacketType::Lora => {
                        if self.lora_timeout_nb_of_symbols == 0 {
                            // In case timeout number of symbols is 0 we set the radio in continuous reception
                            self.op_mode = OpMode::Rx;
                        } else {
                            // LoRa - Rx Single timeout is set by set_lora_symb_nb_timeout
                            self.op_mode = OpMode::RxSingle;
                        }
                    }
                    PacketType::Gfsk | PacketType::Ook => {
                        self.op_mode = OpMode::RxSingle;
                    }
                }
                // Setup and start a timer for the given time period
                // set callback executed by poll_interrupts timeout
                self.poll_irq_timeout_callback = rx_timer_irq_handler;
            }
        }

        self.set_op_mode(self.op_mode)
    }

    fn poll_interrupts(
        &mut self,
        reset_pending: bool,
        timeout: Option<time::Duration>,
    ) -> Result<Option<IrqOutcome>, Error<T>> {
        let out = if let Some(pin) = self.hal.poll_interrupts(reset_pending, timeout)? {
            match pin {
                p if p == T::DIO_0 => dio_0_irq_lora_handler(self),
                p if p == T::DIO_1 => dio_1_irq_lora_handler(self),
                p if p == T::DIO_2 => dio_2_irq_lora_handler(self),
                p => Err(Error::UnexpectedIrqPin(p)),
            }
        } else {
            (self.poll_irq_timeout_callback)(self)
        };
        // reset timeout callback
        self.poll_irq_timeout_callback = default_poll_irq_timeout_handler;
        out
    }
}

fn default_poll_irq_timeout_handler<T: Hal>(
    _: &mut Sx1276Ral<T>,
) -> Result<Option<IrqOutcome>, Error<T>> {
    Err(Error::PollIrqTimeout)
}

fn rx_timer_irq_handler<T>(ral: &mut Sx1276Ral<T>) -> Result<Option<IrqOutcome>, Error<T>>
where
    T: Hal,
    Error<T>: From<T::Error>,
{
    if ral.pkt_type == PacketType::Gfsk || ral.pkt_type == PacketType::Ook {
        unimplemented!()
    }
    Ok(Some(IrqOutcome::RxTimeout))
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
                // sx127x_hal_timer_stop: managed by poll_interrupts
                return Ok(Some(IrqOutcome::PayloadCrcError));
            }

            let RegRxNbBytes(n) = ral.read_register()?;

            let RegFifoRxCurrentAddr(reg_value) = ral.read_register()?;
            ral.write_register(RegFifoAddrPtr(reg_value))?;

            let mut data = vec![0u8; n];
            ral.read_fifo(&mut data)?;

            // sx127x_hal_timer_stop: managed by poll_interrupts
            Ok(Some(IrqOutcome::RxDone(data)))
        }
        OpMode::Tx => {
            // TxDone interrupt
            // sx127x_hal_timer_stop: managed by poll_interrupts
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
            // sx127x_hal_timer_stop: managed by poll_interrupts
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
