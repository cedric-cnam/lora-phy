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

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum IrqFlag {
    CadDetected,       // Timeout interrupt
    FhssChangeChannel, // Packet reception complete interrupt
    CadDone,           // Payload CRC error interrupt
    TxDone,            // Valid header received in Rx
    ValidHeader,       // FIFO Payload transmission complete interrupt
    PayloadCrcError,   // CAD complete
    RxDone,            // FHSS change channel interrupt
    RxTimeout,         // Valid Lora signal detected during CAD operation
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum SpreadingFactor {
    SF6 = 6,
    #[default]
    SF7,
    SF8,
    SF9,
    SF10,
    SF11,
    SF12,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Bandwidth {
    KHz7_8,
    KHz10_4,
    KHz15_6,
    KHz20_8,
    KHz31_25,
    KHz41_7,
    KHz62_5,
    #[default]
    KHz125,
    KHz250,
    KHz500,
}

impl From<Bandwidth> for u32 {
    fn from(value: Bandwidth) -> Self {
        match value {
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
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum CodingRate {
    #[default]
    CR4_5 = 0x01,
    CR4_6,
    CR4_7,
    CR4_8,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct ModParams {
    pub sf: SpreadingFactor,
    pub bw: Bandwidth,
    pub cr: CodingRate,
    pub low_data_rate_optimize: bool,
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct PktParams {
    /// set to 6/8 for rx single timeout;
    /// must be > 4
    pub preamble_len_in_symb: u16,
    pub implicit_header: bool,
    /// tx: size of the memory location to be transmitted;
    /// rx filter: if pkt header indicates it's larger throw CRC error;
    /// must be > 0
    pub pld_len_in_bytes: u8,
    /// mandatory in tx, rx derives it from explicit header
    pub crc_on: bool,
    /// allows downchirp generation & reception;
    /// in LoRaWAN, set to true for rx
    pub invert_iq: bool,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Params {
    pub mod_params: ModParams,
    pub pkt_params: PktParams,
    pub rf_freq_in_hz: u32,
    pub output_pwr_in_dbm: i8,
    pub sync_word: u8,
    pub symb_nb_timeout: u8, // Rx only parameter
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum RxType {
    Single,
    Continuous,
    TimeoutMs(u32),
}
