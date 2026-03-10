// Copyright 2024 University of Bologna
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

/*
Registers touched by SWL2001, in order:

- main_periodical_uplink
  - hal_mcu_init
    - mcu_gpio_init: init pigpio, NSS out 1, DIO1/DIO2/NRST in
    - hal_spi_init: init SPI
  - smtc_modem_init
    - ral_reset, ral_sx127x_reset, sx127x_reset
      - sx127x_hal_reset
    - ral_init, ral_sx127x_init, sx127x_init
      - sx127x_hal_dio_irq_attach: attach radio callbacks to DIO IRQs
      - sx127x_init_reg_defaults
        - [0x0C] RegLna -> 0x23: LnaGain G1, LnaBoostHf ON
        - [0x40] RegDioMapping1 -> 0x00 default, write 2 regs together
        - [0x41] RegDioMapping2 -> 0x30 DIO4 default, DIO5 disabled
    - ral_set_sleep, ral_sx127x_set_sleep, sx127x_set_sleep
      - sx127x_set_op_mode: reads curr values to only overwrite some bits
        - [0x01] RegOpMode -> (RegOpMode & 11111000) | (op_mode << 0) sleep
  - smtc_modem_run_engine
    - modem_supervisor_engine
      - supervisor_run_lorawan_engine
        - lorawan_api_process
          - lr1mac_core_process: lr1mac_state and radio_process_state switches
            * LWPSTATE_SEND
              - RADIOSTATE_IDLE
                - lr1_stack_mac_tx_radio_start: enqueques a rp_task with tx params and the following callback
                  - lr1_stack_mac_tx_lora_launch_callback_for_rp
                    - ralf_setup_lora, ralf_sx127x_setup_lora
                      - ral_set_pkt_type, ral_sx127x_set_pkt_type, sx127x_set_pkt_type
                        - sx127x_get_pkt_type: read (RegOpMode & 10000000) return if already set, else
                        - sx127x_set_sleep: see above
                        - [0x01] RegOpMode -> (RegOpMode & 01111111) | (1 << 7) LoRa
                        - [0x40] RegDioMapping1 -> 0x00 default, write 2 regs together
                        - [0x41] RegDioMapping2 -> 0x00 default
                      - ral_set_rf_freq, ral_sx127x_set_rf_freq, sx127x_set_rf_freq
                        - sx127x_convert_freq_in_hz_to_pll_step: review rust impl
                        - [0x06] RegFrfMsb -> (freq_in_pll_steps >> 16) & 0xFF, write 3 regs together
                        - [0x07] RegFrfMid -> (freq_in_pll_steps >> 8) & 0xFF
                        - [0x08] RegFrfLsb -> (freq_in_pll_steps >> 0) & 0xFF
                      - ral_set_tx_cfg, ral_sx127x_set_tx_cfg:
                        - ral_sx127x_bsp_get_tx_cfg: is our sx1276 chip's BSP MAS or LAS? assuming MAS (https://os.mbed.com/components/SX1276MB1xAS/)
                          * SX1276MB1LAS: pa_select=SX127X_PA_SELECT_BOOST, is_20_dbm_output_on=true, caps pwr between 5 and 20
                          * SX1276MB1MAS: pa_select=SX127X_PA_SELECT_RFO, is_20_dbm_output_on=false, caps pwr between -4 and 15
                          pa_ramp_time=SX127X_RAMP_40_US
                        - sx127x_set_tx_params, sx1276_set_tx_params: PaConfig and PaRamp can be written together
                          * SX1276MB1LAS: pwr-=5
                            - [0x09] RegPaConfig ->
                                (RegPaConfig & 01111111) | (1 << 7) PA_BOOST
                                (RegPaConfig & 11110000) | pwr & 0x0F
                            - [0x4D] RegPaDac -> (RegPaDac & 11111000) | (7 << 0) +20dBm on PA_BOOST when pwr=20
                          * SX1276MB1MAS: if pwr > 0 max_pwr=7, else max_pwr=0 and pwr+=4
                            - [0x09] RegPaConfig ->
                                (RegPaConfig & 01111111) | (0 << 7) RFO (default)
                                (RegPaConfig & 10001111 & 11110000) | (max_pwr << 4) | pwr & 0x0F
                            - [0x4D] RegPaDac -> (RegPaDac & 11111000) | (4 << 0) no PA_BOOST (default)
                          - [0x0A] RegPaRamp -> (RegPaRamp & 11110000) | (9 << 0) (default)
                      - ral_set_lora_mod_params, ral_sx127x_set_lora_mod_params, sx127x_set_lora_mod_params, sx1276_set_lora_mod_params
                        - [0x1D] RegModemConfig1 -> (RegModemConfig1 & 00001111 & 11110001) | 0111 << 4 | 001 << 1 BW and CR, write 2 regs together
                        - [0x1E] RegModemConfig2 -> (RegModemConfig2 & 00001111) | sf << 4 SF
                        - [0x26] RegModemConfig3 -> (RegModemConfig3 & 11110111) | ldro << 3 Low Datarate Optimization (used with SF11 and SF12)
                        - [0x31] RegDetectOptimize -> (RegDetectOptimize & 11111000) | 0x03 LoRa Detection Optimize SF7 to SF12 (default)
                        - [0x37] RegDetectionThreshold -> 0x0A LoRa detection threshold SF7 to SF12 (default)
                      - ral_set_lora_pkt_params, ral_sx127x_set_lora_pkt_params, sx127x_set_lora_pkt_params
                        - sx127x_set_standby
                          - sx127x_set_op_mode: see above, standby
                        - [0x0E] RegFifoTxBaseAddr -> 0x00, write 2 regs together
                        - [0x0F] RegFifoRxBaseAddr -> 0x00
                        - [0x1D] RegModemConfig1 -> (RegModemConfig1 & 11111110) | header_type Implicit/Explicit header, write 2 regs together
                        - [0x1E] RegModemConfig2 -> (RegModemConfig2 & 11111011) | crc << 2 CRC presence
                        - [0x20] RegPreambleMsb -> (preamble_len_in_symb >> 8) & 0xFF, write 2 regs together
                        - [0x21] RegPreambleLsb -> (preamble_len_in_symb >> 0) & 0xFF
                        - [0x22] RegPayloadLength -> pld_len_in_bytes
                        - [0x23] RegMaxPayloadLength -> pld_len_in_bytes
                      - ral_set_lora_symb_nb_timeout, ral_sx127x_set_lora_symb_nb_timeout, sx127x_set_lora_sync_timeout
                        - [0x1E] RegModemConfig2 -> (RegModemConfig2 & 11111100) | (nb_of_symbs >> 8 & 00000011) NSym 2 Msb, write 2 regs together
                        - [0x1F] RegSymbTimeoutLsb -> nb_of_symbs & 0xFF NSym 8 Lsb
                      - ral_set_lora_sync_word, ral_sx127x_set_lora_sync_word, sx127x_set_lora_sync_word
                        - [0x39] RegSyncWord -> sync_word 0x34 for LoRaWAN
                    - ral_set_dio_irq_params, ral_sx127x_set_dio_irq_params, sx127x_set_irq_mask
                      - [0x11] RegIrqFlagsMask -> (11111111 & IRQ & ...) Selectively enables interrupts, here only TX_DONE (11110111)
                    - ral_set_pkt_payload, ral_sx127x_set_pkt_payload
                      - sx127x_write_buffer
                        - [0x22] RegPayloadLength -> pld_len_in_bytes
                        - [0x0E] RegFifoTxBaseAddr -> 0x00
                        - [0x0D] RegFifoAddrPtr -> 0x00
                        - sx127x_write_fifo: sx127x_hal_write SPI buffer with payload
                    - ral_set_tx, ral_sx127x_set_tx, sx127x_set_tx
                      - sx127x_update_lora_iq_inverted_regs: normally invert_iq_is_on is true on RX, false on TX
                        * invert_iq_is_on = false
                          - [0x33] RegInvertIQ -> (RegInvertIQ & 10111111 & 11111110) | (0 << 6) | (1 << 0) Rx Normal and Tx Normal? IQ
                          - [0x3B] RegInvertIQ2 -> 0x1D Normal (default)
                        * invert_iq_is_on = true
                          - [0x33] RegInvertIQ -> (RegInvertIQ & 10111111 & 11111110) | (0 << 6) | (0 << 0) Rx Normal and Tx Inverted? IQ
                          - [0x3B] RegInvertIQ2 -> 0x19 Inverted
                      - [0x40] RegDioMapping1 -> (radio->reg_dio_mapping[0] & 00111111) | (1 << 6) link DIO0 to IRQ on TxDone, write 2 regs together
                      - [0x41] RegDioMapping2 -> radio->reg_dio_mapping[1]
                      - sx127x_set_op_mode: see above, tx
              * RADIOSTATE_TX_FINISHED: prepare RX1
                - lr1_stack_mac_rx_timer_configure
                  - lr1_stack_mac_rx_radio_start: enqueques a rp_task with rx params and the following callback
                    - lr1_stack_mac_rx_lora_launch_callback_for_rp
                      - ralf_setup_lora: see above
                      - ral_set_dio_irq_params, ral_sx127x_set_dio_irq_params, sx127x_set_irq_mask
                        - [0x11] RegIrqFlagsMask -> (11111111 & IRQ & ...) 0 selectively enables interrupts, here RX_DONE (10111111) | TIMEOUT (01111111) |   HEADER_VALID (11101111) | CRC_ERROR (11011111)
                      - ral_set_rx, ral_sx127x_set_rx, sx127x_set_rx
                        - sx127x_update_lora_iq_inverted_regs: normally invert_iq_is_on is true on RX, false on TX
                          * invert_iq_is_on = false
                            - [0x33] RegInvertIQ -> (RegInvertIQ & 10111111 & 11111110) | (0 << 6) | (1 << 0) Rx Normal and Tx Normal? IQ
                            - [0x3B] RegInvertIQ2 -> 0x1D Normal (default)
                          * invert_iq_is_on = true
                            - [0x33] RegInvertIQ -> (RegInvertIQ & 10111111 & 11111110) | (1 << 6) | (0 << 0) Rx Inverted and Tx Normal? IQ
                            - [0x3B] RegInvertIQ2 -> 0x19 Inverted
                        - [0x40] RegDioMapping1 -> (radio->reg_dio_mapping[0] & 00111111) | (0 << 6) link DIO0 to IRQ on RxDone, write 2 regs together
                        - [0x41] RegDioMapping2 -> radio->reg_dio_mapping[1]
                        - sx1276_fix_lora_500_khz_bw_sensitivity
                          - [0x36] HighBWOptimize1 -> 0x03
                        - sx1276_fix_lora_rx_spurious_signal
                          - [0x31] RegDetectOptimize -> (RegDetectOptimize & 01111111) | (0 << 7) Should be set to 0x0 after each reset
                        - [0x0D] RegFifoAddrPtr -> 0x00
                        - sx127x_set_op_mode: see above, either rx continuous or single
            * LWPSTATE_RX1: prepare RX2 if nothing or invalid reception
              - lr1_stack_mac_rx_timer_configure: see above
*/

// Simple HAL for the Raspberry Pi's Dragino LoRa GPS HAT module
//
// Sources:
//  - [https://github.com/dragino/rpi-lora-tranceiver.git]
//  - [SX1276/7/8/9 Datasheet Rev.7]
//

mod hal;
mod pinout;
mod ral;
mod regs;

use std::fmt;

use hal::RpiHal;
use ral::{Ral, Sx1276};

#[derive(Debug)]
pub enum Error {
    HalError(hal::Error),
    RalError(ral::Error),
    Register(regs::Error),
    UnknownTransceiver,
    PayloadCrcError,
    PayloadLenOver255,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::HalError(ref err) => write!(f, "HAL error: {err}"),
            Error::RalError(ref err) => write!(f, "RAL error: {err}"),
            Error::Register(ref err) => write!(f, "Register error: {err}"),
            Error::UnknownTransceiver => write!(f, "Unrecognized transceiver."),
            Error::PayloadCrcError => write!(f, "CRC error during Rx"),
            Error::PayloadLenOver255 => write!(f, "Tx payload length exceeds 255 bytes."),
        }
    }
}

impl From<hal::Error> for Error {
    fn from(err: hal::Error) -> Self {
        Error::HalError(err)
    }
}

impl From<ral::Error> for Error {
    fn from(err: ral::Error) -> Self {
        Error::RalError(err)
    }
}

type Result<T> = std::result::Result<T, Error>;

pub struct LoraModem {
    ral: Sx1276<RpiHal>,
}

impl LoraModem {
    pub fn init() -> Result<Self> {
        let hal = RpiHal::init()?;

        let mut ral = Sx1276::new(hal);
        ral.reset()?;
        ral.init()?;
        ral.set_sleep()?;

        Ok(LoraModem { ral })
    }

    pub fn send(&mut self) -> Result<()> {
        self.ral.setup_lora()?;
        self.ral.set_dio_irq_params()?;
        self.ral.set_pkt_payload()?;
        self.ral.set_tx()?;
        Ok(())
    }
}
