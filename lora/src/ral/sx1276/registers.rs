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

use std::fmt;

use super::defs::*;

#[derive(Debug)]
pub enum Error {
    // converstion from other type
    OutputPower(i8),
    SymbTimeout(u16),
    PayloadLength(usize),
    MaxPayloadLength(usize),
    // unexpected hw register value
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Error::OutputPower(v) => {
                write!(f, "Invalid OutputPower value (min: 0, max: 15): {v}")
            }
            Error::SymbTimeout(v) => {
                write!(f, "Invalid SymbTimeout value (max: 1023): {v})")
            }
            Error::PayloadLength(v) => {
                write!(f, "Payload length too big (max: 255): {v})")
            }
            Error::MaxPayloadLength(v) => {
                write!(f, "Max payload length too big (max: 255): {v})")
            }
        }
    }
}

type Result<T> = std::result::Result<T, Error>;

// #############################################
// LoRa SX1276 Registers
// #############################################

// see [SX1276/7/8/9 Datasheet Rev.7, Tab. 41]
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum RegAddress {
    Fifo = 0x00, //
    // Common Register Settings
    OpMode,       // Operating mode
    FrMsb = 0x06, // Carrier frequency
    FrMid,        //
    FrLsb,        //
    // Registers for RF blocks
    PaConfig, // Power Amplification
    PaRamp,   // Merged with PaConfig
    Ocp,      // Over Current Protection
    Lna,      // Low Noise Amplifier
    // LoRa page registers
    FifoAddrPtr,            // FIFO SPI pointer
    FifoTxBaseAddr,         // Start Tx data
    FifoRxBaseAddr,         // Start Rx data
    FifoRxCurrentAddr,      // Start address of last packet received
    IrqFlagsMask,           // Optional IRQ flag mask
    IrqFlags,               //
    RxNbBytes,              //
    RxHeaderCntValueMsb,    //
    RxHeaderCntValueLsb,    //
    RxPacketCntValueMsb,    //
    RxPacketCntValueLsb,    //
    ModemStat,              //
    PktSnrValue,            //
    PktRssiValue,           //
    RssiValue,              //
    HopChannel,             //
    ModemConfig1,           //
    ModemConfig2,           //
    SymbTimeoutLsb,         //
    PreambleMsb,            //
    PreambleLsb,            //
    PayloadLength,          //
    MaxPayloadLength,       //
    HopPeriod,              //
    FifoRxByteAddr,         // Address of last byte written in FIFO
    ModemConfig3,           //
    GfskSyncConfig,         // GFSK, needed for reg initialization
    FeiMsb = 0x28,          //
    FeiMid,                 //
    FeiLsb,                 //
    RssiWideband = 0x2C,    //
    IfFreq1 = 0x2F,         //
    IfFreq2,                //
    DetectOptimize,         //
    InvertIQ = 0x33,        //
    GfskFifoThresh = 0x35,  // GFSK, needed for reg initialization
    HighBwOptimize1 = 0x36, //
    DetectionThreshold,     //
    SyncWord = 0x39,        //
    HighBwOptimize2,        //
    InvertIQ2,              //
    DioMapping = 0x40,      //
    DioMapping2,            // merged with DioMapping1
    Version = 0x42,         //
    Tcxo = 0x4B,            //
    PaDac = 0x4D,           //
    FormerTemp = 0x5B,      // Stored temperature during the former IQ Calibration
    AgcRef = 0x61,          //
    AgcThresh1,             //
    AgcThresh2,             //
    AgcThresh3,             //
    Pll = 0x70,             //
}

pub trait Register<const L: usize>: Sized + Default + fmt::Debug + Clone {
    const ADDRESS: RegAddress;
    fn encode(&self) -> [u8; L];
    fn decode(bytes: &[u8; L]) -> Self;
}

/*
 * ################### RULES #####################
 *
 * A couple of rules to maintain sanity and readibility when encoding and decoding fields:
 *
 * - decoding:
 *   * multi-bit fields can be stored directly as a u8 if they represent quantities
 *     with contiguous values (e.g. power)
 *       field: (reg >> pos) & right_aligned_hex_bitmask
 *   * single bit fields are represented as booleans, casted using != 0:
 *       field: (reg >> pos) & 0x1 != 0
 *   * in general non-ordinary multi-bit fields are better as enum with private impl of from(u8):
 *       field: Field::from((reg >> pos) & right_aligned_hex_bitmask)
 *   right_aligned_hex_bitmask is 0xF, 0x7, 0x3 for 4, 3 and 2 bits respectively
 *
 * - encoding: always check validity of multi-bit fields that can be stored directly as a u8 as they represent
 *   quantities contiguous values (e.g. power). This allows us to use
 *       | (field as u8) << pos
 *   for any type of field
 *
 * - reserved/unused values may be privately decoded/encoded according to their rw mode on the datasheet
 *   but try to stick to the rules below anyway
 */

// RegOpMode

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum OpMode {
    Sleep,
    #[default]
    Stdby,
    FsTx,
    Tx,
    FsRx,
    Rx,
    RxSingle,
    Cad,
}

impl OpMode {
    fn from(value: u8) -> Self {
        match value {
            0 => OpMode::Sleep,
            1 => OpMode::Stdby,
            2 => OpMode::FsTx,
            3 => OpMode::Tx,
            4 => OpMode::FsRx,
            5 => OpMode::Rx,
            6 => OpMode::RxSingle, // reserved in gfsk
            7 => OpMode::Cad,      // reserved in gfsk
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum ModulationType {
    #[default]
    Fsk,
    Ook,
}

impl ModulationType {
    fn from(value: u8) -> Self {
        match value {
            0 => ModulationType::Fsk,
            1 => ModulationType::Ook,
            v => {
                eprintln!("ModulationType::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            } // 3 and 4 reserved
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegOpMode {
    pub long_range_mode: bool,           // 7
    pub modulation_type: ModulationType, // 6-5
    // reserved read-only 4
    pub low_frequency_mode_on: bool, // 3
    pub mode: OpMode,                // 2-0
}

impl Register<1> for RegOpMode {
    const ADDRESS: RegAddress = RegAddress::OpMode;

    fn encode(&self) -> [u8; 1] {
        [(self.long_range_mode as u8) << 7
            | (self.modulation_type as u8) << 5
            | (self.low_frequency_mode_on as u8) << 3
            | (self.mode as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegOpMode {
            long_range_mode: (b >> 7) & 0x1 != 0,
            modulation_type: ModulationType::from((b >> 5) & 0x3),
            low_frequency_mode_on: (b >> 3) & 0x1 != 0,
            mode: OpMode::from((b >> 0) & 0x7),
        }
    }
}

// useful for setting access_shared_reg
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct LoraRegOpMode {
    pub long_range_mode: bool,   // 7
    pub access_shared_reg: bool, // 6
    // reserved read-only 5-4
    pub low_frequency_mode_on: bool, // 3
    pub mode: OpMode,                // 2-0
}

impl Register<1> for LoraRegOpMode {
    const ADDRESS: RegAddress = RegAddress::OpMode;

    fn encode(&self) -> [u8; 1] {
        [(self.long_range_mode as u8) << 7
            | (self.access_shared_reg as u8) << 6
            | (self.long_range_mode as u8) << 3
            | (self.mode as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        LoraRegOpMode {
            long_range_mode: (b >> 7) & 0x1 != 0,
            access_shared_reg: (b >> 6) & 0x1 != 0,
            low_frequency_mode_on: (b >> 3) & 0x1 != 0,
            mode: OpMode::from((b >> 0) & 0x7),
        }
    }
}

// RegFrf

// set frequency (see [SX1276/7/8/9 Datasheet Rev.7, Sec. 3.3.3])
const SX127X_XTAL_FREQ: u32 = 32000000;

// we need to compute (freq * 2^19 / 32 MHz) without losing decimals in the division, many ways to approach it
// for comparison: (2^19 / 32 MHz) = 0.016384, (32 MHz / 2^19) = 61.03515625, (32 MHz / 2^11) = 15625
// 19 - 8 = 11 is the highest exponent for which we can divide 32 MHz without losing decimals
// so we can do (freq / 15625) * 2^8 = (freq / 15625) * 256.
// We still need to manage precision loss in the division, with reminder R = (freq % 15625) Hz to convert
// frf = (freq / 15625) * 256, now remember that R < 15625
// frf += (R * 256 + 15625 * 0.5) / 15625, this last part can be 256 at most
const SX127X_PLL_STEP_SHIFT_AMOUNT: u8 = 8;
const SX127X_PLL_STEP_SCALED: u32 = SX127X_XTAL_FREQ >> (19 - SX127X_PLL_STEP_SHIFT_AMOUNT);

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RegFrf {
    pub freq_in_hz: u32, // 3 bytes
}

impl Default for RegFrf {
    fn default() -> Self {
        Self {
            freq_in_hz: 434000000,
        }
    }
}

impl Register<3> for RegFrf {
    const ADDRESS: RegAddress = RegAddress::FrMsb;

    fn encode(&self) -> [u8; 3] {
        // first divide and shift the most significant part of the frequency (everything > 15625 Hz) than
        // shift the reminder before dividing by 15625 and approximate to closest int to minimize precision loss
        let frf = (self.freq_in_hz / SX127X_PLL_STEP_SCALED << SX127X_PLL_STEP_SHIFT_AMOUNT)
            + ((self.freq_in_hz % SX127X_PLL_STEP_SCALED << SX127X_PLL_STEP_SHIFT_AMOUNT)
                + (SX127X_PLL_STEP_SCALED >> 1))
                / SX127X_PLL_STEP_SCALED;

        // e.g. 868.1 MHz => 14222950 = 11011001 00000110 01100110 = D9 06 66
        [(frf >> 16) as u8, (frf >> 8) as u8, (frf >> 0) as u8]
    }

    fn decode(_: &[u8; 3]) -> Self {
        // let frf = (bytes[0] as u32) << 16 | (bytes[1] as u32) << 8 | (bytes[2] as u32) << 0;
        unimplemented!()
    }
}

// RegPaConfig & RegPaRamp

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

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum MaxPower {
    DBM10_8,
    DBM11_4,
    DBM12,
    DBM12_6,
    #[default]
    DBM13_2,
    DBM13_8,
    DBM14_4,
    DBM15,
}

impl MaxPower {
    fn from(value: u8) -> Self {
        match value {
            0 => MaxPower::DBM10_8,
            1 => MaxPower::DBM11_4,
            2 => MaxPower::DBM12,
            3 => MaxPower::DBM12_6,
            4 => MaxPower::DBM13_2,
            5 => MaxPower::DBM13_8,
            6 => MaxPower::DBM14_4,
            7 => MaxPower::DBM15,
            _ => unreachable!(),
        }
    }
}

/// Depending on PaSelect this config values means:
/// - RFO:     P_out = (P_max - 15) + OutputPower, P_out ∈ [P_max - 15, P_max]
/// - PaBoost: P_out = 2 + OuputPower,             P_out ∈ [2,17]
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum OutputPower {
    P0,
    P1,
    P2,
    P3,
    P4,
    P5,
    P6,
    P7,
    P8,
    P9,
    P10,
    P11,
    P12,
    P13,
    P14,
    #[default]
    P15,
}

impl OutputPower {
    fn from(value: u8) -> Self {
        match value {
            0 => OutputPower::P0,
            1 => OutputPower::P1,
            2 => OutputPower::P2,
            3 => OutputPower::P3,
            4 => OutputPower::P4,
            5 => OutputPower::P5,
            6 => OutputPower::P6,
            7 => OutputPower::P7,
            8 => OutputPower::P8,
            9 => OutputPower::P9,
            10 => OutputPower::P10,
            11 => OutputPower::P11,
            12 => OutputPower::P12,
            13 => OutputPower::P13,
            14 => OutputPower::P14,
            15 => OutputPower::P15,
            _ => unreachable!(),
        }
    }
}

impl TryFrom<i8> for OutputPower {
    type Error = Error;

    fn try_from(value: i8) -> Result<Self> {
        if value >= 0 {
            Ok(OutputPower::from(value as u8))
        } else {
            Err(Error::OutputPower(value))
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
pub struct RegPaConfig {
    pub pa_select: PaSelect,       // 7      1st byte
    pub max_power: MaxPower,       // 6-4    1st byte
    pub output_power: OutputPower, // 3-0    1st byte
    unused: u8,                    // 7-5    2nd byte  read-only
    pub reserved: u8,              // 4      2nd byte
    pub pa_ramp_time: PaRampTime,  // 3-0    2nd byte
}

impl Register<2> for RegPaConfig {
    const ADDRESS: RegAddress = RegAddress::PaConfig;

    fn encode(&self) -> [u8; 2] {
        [
            (self.pa_select as u8) << 7
                | (self.max_power as u8) << 4
                | (self.output_power as u8) << 0,
            ((self.unused & 0x7) as u8) << 5
                | ((self.reserved & 0x1) as u8) << 4
                | (self.pa_ramp_time as u8) << 0,
        ]
    }

    fn decode(bytes: &[u8; 2]) -> Self {
        let [b0, b1] = bytes;
        RegPaConfig {
            pa_select: PaSelect::from((b0 >> 7) & 0x1),
            max_power: MaxPower::from((b0 >> 4) & 0x7),
            output_power: OutputPower::from((b0 >> 0) & 0xF),
            unused: (b1 >> 5) & 0x7,
            reserved: (b1 >> 4) & 0x1,
            pa_ramp_time: PaRampTime::from((b1 >> 0) & 0xF),
        }
    }
}

// RegOcp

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
pub struct RegOcp {
    unused: u8,            // 7-6  read-only
    pub ocp_on: bool,      // 5
    pub ocp_trim: OcpTrim, // 4-0
}

impl Register<1> for RegOcp {
    const ADDRESS: RegAddress = RegAddress::Ocp;

    fn encode(&self) -> [u8; 1] {
        [
            ((self.unused & 0x3) as u8) << 6
                | (self.ocp_on as u8) << 5
                | (self.ocp_trim as u8) << 0,
        ]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegOcp {
            unused: (b >> 6) & 0x3,
            ocp_on: (b >> 5) & 0x1 != 0,
            ocp_trim: OcpTrim::from((b >> 0) & 0x1F),
        }
    }
}

// RegLna

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum LnaGain {
    #[default]
    G1 = 0x01,
    G2,
    G3,
    G4,
    G5,
    G6,
}

impl LnaGain {
    fn from(value: u8) -> Self {
        match value {
            0x01 => LnaGain::G1,
            0x02 => LnaGain::G2,
            0x03 => LnaGain::G3,
            0x04 => LnaGain::G4,
            0x05 => LnaGain::G5,
            0x06 => LnaGain::G6,
            v => {
                eprintln!("LnaGain::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            } // unused
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum LnaBoostLf {
    #[default]
    Default = 0x00,
}

impl LnaBoostLf {
    fn from(value: u8) -> Self {
        match value {
            0x00 => LnaBoostLf::Default,
            v => {
                eprintln!("LnaBoostLf::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum LnaBoostHf {
    #[default]
    Default = 0x00,
    Boost = 0x03,
}

impl LnaBoostHf {
    fn from(value: u8) -> Self {
        match value {
            0x00 => LnaBoostHf::Default,
            0x03 => LnaBoostHf::Boost,
            v => {
                eprintln!("LnaBoostHf::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegLna {
    pub lna_gain: LnaGain,        // 7-5
    pub lna_boost_lf: LnaBoostLf, // 4-3
    pub reserved: u8,             // 2
    pub lna_boost_hf: LnaBoostHf, // 1-0
}

impl Register<1> for RegLna {
    const ADDRESS: RegAddress = RegAddress::Lna;

    fn encode(&self) -> [u8; 1] {
        [(self.lna_gain as u8) << 5
            | (self.lna_boost_lf as u8) << 3
            | ((self.reserved & 0x1) as u8) << 2
            | (self.lna_boost_hf as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegLna {
            lna_gain: LnaGain::from((b >> 5) & 0x7),
            lna_boost_lf: LnaBoostLf::from((b >> 3) & 0x3),
            reserved: (b >> 2) & 0x1,
            lna_boost_hf: LnaBoostHf::from((b >> 0) & 0x3),
        }
    }
}

// RegFifoAddrPtr

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegFifoAddrPtr(pub u8); // 1 bytes

impl Register<1> for RegFifoAddrPtr {
    const ADDRESS: RegAddress = RegAddress::FifoAddrPtr;

    fn encode(&self) -> [u8; 1] {
        [self.0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegFifoAddrPtr(bytes[0])
    }
}

// RegFifoTxBaseAddr

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RegFifoTxBaseAddr(pub u8); // 1 bytes

impl Default for RegFifoTxBaseAddr {
    fn default() -> Self {
        Self(0x80)
    }
}

impl Register<1> for RegFifoTxBaseAddr {
    const ADDRESS: RegAddress = RegAddress::FifoTxBaseAddr;

    fn encode(&self) -> [u8; 1] {
        [self.0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegFifoTxBaseAddr(bytes[0])
    }
}

// RegFifoRxBaseAddr

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegFifoRxBaseAddr(pub u8); // 1 bytes

impl Register<1> for RegFifoRxBaseAddr {
    const ADDRESS: RegAddress = RegAddress::FifoRxBaseAddr;

    fn encode(&self) -> [u8; 1] {
        [self.0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegFifoRxBaseAddr(bytes[0])
    }
}

// RegFifoRxCurrentAddr

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegFifoRxCurrentAddr(pub u8); // 1 bytes

impl Register<1> for RegFifoRxCurrentAddr {
    const ADDRESS: RegAddress = RegAddress::FifoRxCurrentAddr;

    fn encode(&self) -> [u8; 1] {
        [self.0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegFifoRxCurrentAddr(bytes[0])
    }
}

// RegIrqFlagsMask

impl IrqFlag {
    fn from(value: u8) -> Self {
        match value {
            0 => IrqFlag::CadDetected,
            1 => IrqFlag::FhssChangeChannel,
            2 => IrqFlag::CadDone,
            3 => IrqFlag::TxDone,
            4 => IrqFlag::ValidHeader,
            5 => IrqFlag::PayloadCrcError,
            6 => IrqFlag::RxDone,
            7 => IrqFlag::RxTimeout,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, PartialEq, Debug, Default)]
pub struct RegIrqFlagsMask(pub Vec<IrqFlag>);

impl Register<1> for RegIrqFlagsMask {
    const ADDRESS: RegAddress = RegAddress::IrqFlagsMask;

    fn encode(&self) -> [u8; 1] {
        let mut r: u8 = 0xFF;
        for f in &self.0 {
            r &= !(0x1 << (*f as u8));
        }
        [r]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegIrqFlagsMask(
            (0u8..=7)
                .filter(|i| (b >> i) & 0x1 == 0)
                .map(IrqFlag::from)
                .collect(),
        )
    }
}

// RegIrqFlags

#[derive(Clone, Copy, Debug, Default)]
pub struct RegIrqFlags {
    pub rx_timeout: bool,          // 7
    pub rx_done: bool,             // 6
    pub payload_crc_error: bool,   // 5
    pub valid_header: bool,        // 4
    pub tx_done: bool,             // 3
    pub cad_done: bool,            // 2
    pub fhss_change_channel: bool, // 1
    pub cad_detected: bool,        // 0
}

impl Register<1> for RegIrqFlags {
    const ADDRESS: RegAddress = RegAddress::IrqFlags;

    fn encode(&self) -> [u8; 1] {
        [(self.rx_timeout as u8) << 7
            | (self.rx_done as u8) << 6
            | (self.payload_crc_error as u8) << 5
            | (self.valid_header as u8) << 4
            | (self.tx_done as u8) << 3
            | (self.cad_done as u8) << 2
            | (self.fhss_change_channel as u8) << 1
            | (self.cad_detected as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegIrqFlags {
            rx_timeout: (b >> 7) & 0x1 != 0,
            rx_done: (b >> 6) & 0x1 != 0,
            payload_crc_error: (b >> 5) & 0x1 != 0,
            valid_header: (b >> 4) & 0x1 != 0,
            tx_done: (b >> 3) & 0x1 != 0,
            cad_done: (b >> 2) & 0x1 != 0,
            fhss_change_channel: (b >> 1) & 0x1 != 0,
            cad_detected: (b >> 0) & 0x1 != 0,
        }
    }
}

impl From<RegIrqFlags> for Vec<IrqFlag> {
    fn from(value: RegIrqFlags) -> Self {
        let [b] = RegIrqFlags::encode(&value);
        RegIrqFlagsMask::decode(&[!b]).0
    }
}

impl From<Vec<IrqFlag>> for RegIrqFlags {
    fn from(value: Vec<IrqFlag>) -> Self {
        let [b] = RegIrqFlagsMask(value).encode();
        RegIrqFlags::decode(&[!b])
    }
}

// RegRxNbBytes

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegRxNbBytes(pub usize); // 1 bytes

impl Register<1> for RegRxNbBytes {
    const ADDRESS: RegAddress = RegAddress::RxNbBytes;

    fn encode(&self) -> [u8; 1] {
        [(self.0 as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegRxNbBytes(bytes[0] as usize)
    }
}

// RegModemConfig1 & RegModemConfig2

impl Bandwidth {
    fn from(value: u8) -> Self {
        match value {
            0 => Bandwidth::KHz7_8,
            1 => Bandwidth::KHz10_4,
            2 => Bandwidth::KHz15_6,
            3 => Bandwidth::KHz20_8,
            4 => Bandwidth::KHz31_25,
            5 => Bandwidth::KHz41_7,
            6 => Bandwidth::KHz62_5,
            7 => Bandwidth::KHz125,
            8 => Bandwidth::KHz250,
            9 => Bandwidth::KHz500,
            v => {
                eprintln!("Bandwidth::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            } // reserved
        }
    }
}

impl CodingRate {
    fn from(value: u8) -> Self {
        match value {
            0x01 => CodingRate::CR4_5,
            0x02 => CodingRate::CR4_6,
            0x03 => CodingRate::CR4_7,
            0x04 => CodingRate::CR4_8,
            v => {
                eprintln!("CodingRate::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            } // reserved
        }
    }
}

impl SpreadingFactor {
    fn from(value: u8) -> Self {
        match value {
            6 => SpreadingFactor::SF6,
            7 => SpreadingFactor::SF7,
            8 => SpreadingFactor::SF8,
            9 => SpreadingFactor::SF9,
            10 => SpreadingFactor::SF10,
            11 => SpreadingFactor::SF11,
            12 => SpreadingFactor::SF12,
            v => {
                eprintln!("SpreadingFactor::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            } // reserved
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum SymbTimeoutMsb {
    #[default]
    B00 = 0b00,
    B01 = 0b01,
    B10 = 0b10,
    B11 = 0b11,
}

impl SymbTimeoutMsb {
    fn from(value: u8) -> Self {
        match value {
            0b00 => SymbTimeoutMsb::B00,
            0b01 => SymbTimeoutMsb::B01,
            0b10 => SymbTimeoutMsb::B10,
            0b11 => SymbTimeoutMsb::B11,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegModemConfig {
    pub bw: Bandwidth,                 // 7-4    1st byte
    pub coding_rate: CodingRate,       // 3-1    1st byte
    pub implicit_header_mode_on: bool, // 0      1st byte
    pub sf: SpreadingFactor,           // 7-4    2st byte
    pub tx_continuous_mode: bool,      // 3      2st byte
    pub rx_payload_crc_on: bool,       // 2      2st byte
    symb_timeout_msb: SymbTimeoutMsb,  // 1-0    2st byte
}

impl Register<2> for RegModemConfig {
    const ADDRESS: RegAddress = RegAddress::ModemConfig1;

    fn encode(&self) -> [u8; 2] {
        [
            (self.bw as u8) << 4
                | (self.coding_rate as u8) << 1
                | (self.implicit_header_mode_on as u8) << 0,
            (self.sf as u8) << 4
                | (self.tx_continuous_mode as u8) << 3
                | (self.rx_payload_crc_on as u8) << 2
                | (self.symb_timeout_msb as u8) << 0,
        ]
    }

    fn decode(bytes: &[u8; 2]) -> Self {
        let [b0, b1] = bytes;
        RegModemConfig {
            bw: Bandwidth::from((b0 >> 4) & 0xF),
            coding_rate: CodingRate::from((b0 >> 1) & 0x7),
            implicit_header_mode_on: (b0 >> 0) & 0x1 != 0,
            sf: SpreadingFactor::from((b1 >> 4) & 0xF),
            tx_continuous_mode: (b1 >> 3) & 0x1 != 0,
            rx_payload_crc_on: (b1 >> 2) & 0x1 != 0,
            symb_timeout_msb: SymbTimeoutMsb::from((b1 >> 0) & 0x3),
        }
    }
}

// RegModemConfig2 + RegSymbTimeoutLsb

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct SymbTimeout(SymbTimeoutMsb, u8);

impl SymbTimeout {
    fn from(value: [u8; 2]) -> Self {
        let msb = SymbTimeoutMsb::from(value[0]);
        SymbTimeout(msb, value[1])
    }
}

impl TryFrom<u16> for SymbTimeout {
    type Error = Error;

    fn try_from(value: u16) -> Result<Self> {
        let msb = (value >> 8) as u8;
        if msb > 3 {
            Err(Error::SymbTimeout(value))
        } else {
            let msb = SymbTimeoutMsb::from(msb);
            Ok(SymbTimeout(msb, value as u8))
        }
    }
}

impl From<SymbTimeout> for u16 {
    fn from(value: SymbTimeout) -> Self {
        (value.0 as u16) << 8 | (value.1 as u16) << 0
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegSymbTimeout {
    sf: SpreadingFactor,      //      7-4    1st byte
    tx_continuous_mode: bool, //      3      1st byte
    rx_payload_crc_on: bool,  //      2      1st byte
    pub symb_timeout: SymbTimeout, // 1-0    1st byte
                              //      7-0    2nd byte
}

impl Register<2> for RegSymbTimeout {
    const ADDRESS: RegAddress = RegAddress::ModemConfig2;

    fn encode(&self) -> [u8; 2] {
        [
            (self.sf as u8) << 4
                | (self.tx_continuous_mode as u8) << 3
                | (self.rx_payload_crc_on as u8) << 2
                | (self.symb_timeout.0 as u8) << 0,
            self.symb_timeout.1,
        ]
    }

    fn decode(bytes: &[u8; 2]) -> Self {
        let [b0, b1] = bytes;
        RegSymbTimeout {
            sf: SpreadingFactor::from((b0 >> 4) & 0xF),
            tx_continuous_mode: (b0 >> 3) & 0x1 != 0,
            rx_payload_crc_on: (b0 >> 2) & 0x1 != 0,
            symb_timeout: SymbTimeout::from([(b0 >> 0) & 0x3, *b1]),
        }
    }
}

// RegPreambleMsb + RegPreambleLsb

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RegPreambleLength(pub u16);

impl Default for RegPreambleLength {
    fn default() -> Self {
        Self(0x8)
    }
}

impl Register<2> for RegPreambleLength {
    const ADDRESS: RegAddress = RegAddress::PreambleMsb;

    fn encode(&self) -> [u8; 2] {
        [(self.0 >> 8) as u8, (self.0 >> 0) as u8]
    }

    fn decode(bytes: &[u8; 2]) -> Self {
        RegPreambleLength((bytes[0] as u16) << 8 | (bytes[1] as u16) << 0)
    }
}

// RegPayloadLength

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegPayloadLength(pub u8);

impl Register<1> for RegPayloadLength {
    const ADDRESS: RegAddress = RegAddress::PayloadLength;

    fn encode(&self) -> [u8; 1] {
        [self.0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegPayloadLength(bytes[0])
    }
}

impl TryFrom<usize> for RegPayloadLength {
    type Error = Error;

    fn try_from(value: usize) -> Result<Self> {
        if value > 255 {
            Err(Error::PayloadLength(value))
        } else {
            Ok(RegPayloadLength(value as u8))
        }
    }
}

// RegMaxPayloadLength

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegMaxPayloadLength(pub u8);

impl Register<1> for RegMaxPayloadLength {
    const ADDRESS: RegAddress = RegAddress::MaxPayloadLength;

    fn encode(&self) -> [u8; 1] {
        [self.0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegMaxPayloadLength(bytes[0])
    }
}

impl TryFrom<usize> for RegMaxPayloadLength {
    type Error = Error;

    fn try_from(value: usize) -> Result<Self> {
        if value > 255 {
            Err(Error::MaxPayloadLength(value))
        } else {
            Ok(RegMaxPayloadLength(value as u8))
        }
    }
}

// RegModemConfig3

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegModemConfig3 {
    unused: u8,                       // 7-4  read-only
    pub low_data_rate_optimize: bool, // 3
    pub agc_auto_on: bool,            // 2
    reserved: u8,                     // 1-0
}

impl Register<1> for RegModemConfig3 {
    const ADDRESS: RegAddress = RegAddress::ModemConfig3;

    fn encode(&self) -> [u8; 1] {
        [((self.unused & 0xF) as u8) << 4
            | (self.low_data_rate_optimize as u8) << 3
            | (self.agc_auto_on as u8) << 2
            | (self.reserved as u8) << 0] // add mask if made pub!
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegModemConfig3 {
            unused: (b >> 4) & 0xF,
            low_data_rate_optimize: (b >> 3) & 0x1 != 0,
            agc_auto_on: (b >> 2) & 0x1 != 0,
            reserved: (b >> 0) & 0x3,
        }
    }
}

// RegIfFreq1 + RegIfFreq2

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegIfFreq(pub u8, pub u8); // 2 bytes

impl Register<2> for RegIfFreq {
    const ADDRESS: RegAddress = RegAddress::IfFreq1;

    fn encode(&self) -> [u8; 2] {
        [self.0, self.1]
    }

    fn decode(bytes: &[u8; 2]) -> Self {
        let [b0, b1] = bytes;
        RegIfFreq(*b0, *b1)
    }
}

// RegDetectOptimize

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum DetectionOptimize {
    #[default]
    SF7ToSF12 = 0x03,
    SF6 = 0x05,
}

impl DetectionOptimize {
    fn from(value: u8) -> Self {
        match value {
            0x03 => DetectionOptimize::SF7ToSF12,
            0x05 => DetectionOptimize::SF6,
            v => {
                eprintln!("DetectionOptimize::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegDetectOptimize {
    pub automatic_if_on: bool,                 // 7
    reserved: u8,                              // 6-3 read-only
    pub detection_optimize: DetectionOptimize, // 2-0
}

impl Register<1> for RegDetectOptimize {
    const ADDRESS: RegAddress = RegAddress::DetectOptimize;

    fn encode(&self) -> [u8; 1] {
        [(self.automatic_if_on as u8) << 7
            | (self.reserved as u8) << 3 // add mask if made pub!
            | (self.detection_optimize as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegDetectOptimize {
            automatic_if_on: (b >> 7) & 0x1 != 0,
            reserved: (b >> 3) & 0xF,
            detection_optimize: DetectionOptimize::from((b >> 0) & 0x7),
        }
    }
}

// RegInvertIQ

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegInvertIQ {
    reserved_1: u8,         // 7
    pub invert_iq_rx: bool, // 6
    reserved_2: u8,         // 5-1
    pub invert_iq_tx: bool, // 0
}

impl Register<1> for RegInvertIQ {
    const ADDRESS: RegAddress = RegAddress::InvertIQ;

    fn encode(&self) -> [u8; 1] {
        [(self.reserved_1 as u8) << 7 // add mask if made pub!
            | (self.invert_iq_rx as u8) << 6
            | (self.reserved_2 as u8) << 1 // add mask if made pub!
            | (self.invert_iq_tx as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegInvertIQ {
            reserved_1: (b >> 7) & 0x1,
            invert_iq_rx: (b >> 6) & 0x1 != 0,
            reserved_2: (b >> 1) & 0x1F,
            invert_iq_tx: (b >> 0) & 0x1 != 0,
        }
    }
}

// RegHighBwOptimize1

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum HighBwOptimize1 {
    #[default]
    Default = 0x03,
    KHz500Bw = 0x02,
} // 1 bytes

impl HighBwOptimize1 {
    fn from(value: u8) -> Self {
        match value {
            0x03 => HighBwOptimize1::Default,
            0x02 => HighBwOptimize1::KHz500Bw,
            v => {
                eprintln!("HighBwOptimize1::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegHighBwOptimize1(pub HighBwOptimize1);

impl Register<1> for RegHighBwOptimize1 {
    const ADDRESS: RegAddress = RegAddress::HighBwOptimize1;

    fn encode(&self) -> [u8; 1] {
        [(self.0 as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegHighBwOptimize1(HighBwOptimize1::from(bytes[0]))
    }
}

// RegDetectionThreshold

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum DetectionThreshold {
    #[default]
    SF7ToSF12 = 0x0A,
    SF6 = 0x0C,
} // 1 bytes

impl DetectionThreshold {
    fn from(value: u8) -> Self {
        match value {
            0x0A => DetectionThreshold::SF7ToSF12,
            0x0C => DetectionThreshold::SF6,
            v => {
                eprintln!("DetectionThreshold::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegDetectionThreshold(pub DetectionThreshold);

impl Register<1> for RegDetectionThreshold {
    const ADDRESS: RegAddress = RegAddress::DetectionThreshold;

    fn encode(&self) -> [u8; 1] {
        [(self.0 as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegDetectionThreshold(DetectionThreshold::from(bytes[0]))
    }
}

// RegSyncWord

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct RegSyncWord(pub u8);

impl Default for RegSyncWord {
    fn default() -> Self {
        Self(0x12)
    }
}

impl Register<1> for RegSyncWord {
    const ADDRESS: RegAddress = RegAddress::SyncWord;

    fn encode(&self) -> [u8; 1] {
        [(self.0 as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegSyncWord(bytes[0])
    }
}

// RegHighBwOptimize2

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum HighBwOptimize2 {
    #[default]
    Default = 0x65,
    KHz500BwHighFreq = 0x64,
    KHz500BwLowFreq = 0x7F,
} // 1 bytes

impl HighBwOptimize2 {
    fn from(value: u8) -> Self {
        match value {
            0x65 => HighBwOptimize2::Default,
            0x64 => HighBwOptimize2::KHz500BwHighFreq,
            0x7F => HighBwOptimize2::KHz500BwLowFreq,
            v => {
                eprintln!("HighBwOptimize2::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegHighBwOptimize2(pub HighBwOptimize2);

impl Register<1> for RegHighBwOptimize2 {
    const ADDRESS: RegAddress = RegAddress::HighBwOptimize2;

    fn encode(&self) -> [u8; 1] {
        [(self.0 as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegHighBwOptimize2(HighBwOptimize2::from(bytes[0]))
    }
}

// RegInvertIQ2

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum InvertIQ2 {
    #[default]
    Normal = 0x1D,
    Inverted = 0x19,
}

impl InvertIQ2 {
    fn from(value: u8) -> Self {
        match value {
            0x1D => InvertIQ2::Normal,
            0x19 => InvertIQ2::Inverted,
            v => {
                eprintln!("InvertIQ2::from(u8): unexpected input 0x{v:02X?}");
                unimplemented!()
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegInvertIQ2(pub InvertIQ2);

impl Register<1> for RegInvertIQ2 {
    const ADDRESS: RegAddress = RegAddress::InvertIQ2;

    fn encode(&self) -> [u8; 1] {
        [(self.0 as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        RegInvertIQ2(InvertIQ2::from(bytes[0]))
    }
}

// RegDioMapping1 & RegDioMapping2

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Dio0 {
    #[default]
    RxDone = 0b00,
    TxDone = 0b01,
    CadDone = 0b10,
    Nop = 0b11,
}

impl Dio0 {
    fn from(value: u8) -> Self {
        match value {
            0b00 => Dio0::RxDone,
            0b01 => Dio0::TxDone,
            0b10 => Dio0::CadDone,
            0b11 => Dio0::Nop,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Dio1 {
    #[default]
    RxTimeout = 0b00,
    FhssChangeChannel = 0b01,
    CadDetected = 0b10,
    Nop = 0b11,
}

impl Dio1 {
    fn from(value: u8) -> Self {
        match value {
            0b00 => Dio1::RxTimeout,
            0b01 => Dio1::FhssChangeChannel,
            0b10 => Dio1::CadDetected,
            0b11 => Dio1::Nop,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Dio2 {
    #[default]
    FhssChangeChannel = 0b00,
    Nop = 0b11,
}

impl Dio2 {
    fn from(value: u8) -> Self {
        match value {
            0b00 | 0b01 | 0b10 => Dio2::FhssChangeChannel,
            0b11 => Dio2::Nop,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Dio3 {
    #[default]
    CadDone = 0b00,
    ValidHeader = 0b01,
    PayloadCrcError = 0b10,
    Nop = 0b11,
}

impl Dio3 {
    fn from(value: u8) -> Self {
        match value {
            0b00 => Dio3::CadDone,
            0b01 => Dio3::ValidHeader,
            0b10 => Dio3::PayloadCrcError,
            0b11 => Dio3::Nop,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Dio4 {
    #[default]
    CadDetected = 0b00,
    PllLock = 0b01,
    Nop = 0b11,
}

impl Dio4 {
    fn from(value: u8) -> Self {
        match value {
            0b00 => Dio4::CadDetected,
            0b01 | 0b10 => Dio4::PllLock,
            0b11 => Dio4::Nop,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum Dio5 {
    #[default]
    ModeReady = 0b00,
    ClkOut = 0b01,
    Nop = 0b11,
}

impl Dio5 {
    fn from(value: u8) -> Self {
        match value {
            0b00 => Dio5::ModeReady,
            0b01 | 0b10 => Dio5::ClkOut,
            0b11 => Dio5::Nop,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum MapPreambleDetect {
    #[default]
    Rssi,
    PreambleDetect,
}

impl MapPreambleDetect {
    fn from(value: u8) -> Self {
        match value {
            0 => MapPreambleDetect::Rssi,
            1 => MapPreambleDetect::PreambleDetect,
            _ => unreachable!(),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegDioMapping {
    pub dio0_mapping: Dio0, // 7-6    1st byte
    pub dio1_mapping: Dio1, // 5-4    1st byte
    pub dio2_mapping: Dio2, // 3-2    1st byte
    pub dio3_mapping: Dio3, // 1-0    1st byte
    pub dio4_mapping: Dio4, // 7-6    2nd byte
    pub dio5_mapping: Dio5, // 5-4    2nd byte
    // reserved rw retain 0 // 3-1    2nd byte
    pub map_preamble_detect: MapPreambleDetect, // 0     2nd byte
}

impl Register<2> for RegDioMapping {
    const ADDRESS: RegAddress = RegAddress::DioMapping;

    fn encode(&self) -> [u8; 2] {
        [
            (self.dio0_mapping as u8) << 6
                | (self.dio1_mapping as u8) << 4
                | (self.dio2_mapping as u8) << 2
                | (self.dio3_mapping as u8) << 0,
            (self.dio4_mapping as u8) << 6
            | (self.dio5_mapping as u8) << 4
            | (0x0 as u8) << 1 // reserved rw retain 0
            | (self.map_preamble_detect as u8) << 0,
        ]
    }

    fn decode(bytes: &[u8; 2]) -> Self {
        let [b0, b1] = bytes;
        RegDioMapping {
            dio0_mapping: Dio0::from((b0 >> 6) & 0x3),
            dio1_mapping: Dio1::from((b0 >> 4) & 0x3),
            dio2_mapping: Dio2::from((b0 >> 2) & 0x3),
            dio3_mapping: Dio3::from((b0 >> 0) & 0x3),
            dio4_mapping: Dio4::from((b1 >> 6) & 0x3),
            dio5_mapping: Dio5::from((b1 >> 4) & 0x3),
            // reserved: (b1 >> 1) & 0x7,
            map_preamble_detect: MapPreambleDetect::from((b1 >> 0) & 0x1),
        }
    }
}

// RegPaDac

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum PaDac {
    #[default]
    Default = 0x04,
    Pa20dbm = 0x07, // +20dBm on PA_BOOST when OutputPower=15
}

impl PaDac {
    fn from(value: u8) -> Self {
        match value {
            0x04 => PaDac::Default,
            0x07 => PaDac::Pa20dbm,
            v => {
                eprintln!("PaDac::from(u8): unexpected input 0x{v:02X?}");
                PaDac::Default
            } // unexpected value in register
        }
    }
}

impl From<bool> for PaDac {
    fn from(value: bool) -> Self {
        match value {
            false => PaDac::Default,
            true => PaDac::Pa20dbm,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct RegPaDac {
    reserved: u8,      // 7-3 reserved retain default
    pub pa_dac: PaDac, // 2-0
}

impl Register<1> for RegPaDac {
    const ADDRESS: RegAddress = RegAddress::PaDac;

    fn encode(&self) -> [u8; 1] {
        //
        [(self.reserved as u8) << 3 // add mask if made pub!
        | (self.pa_dac as u8) << 0]
    }

    fn decode(bytes: &[u8; 1]) -> Self {
        let [b] = bytes;
        RegPaDac {
            reserved: (b >> 3) & 0x1F,
            pa_dac: PaDac::from((b >> 0) & 0x7),
        }
    }
}
