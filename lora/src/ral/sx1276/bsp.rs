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

use crate::hal::Hal;

pub use super::registers::{OcpTrim, PaRampTime, PaSelect};
pub use super::{PaCfgParams, Sx1276Ral};

/* Functions that go here are ral_sx127x_bsp.h */

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct TxCfgOutputParams {
    pub pa_cfg: PaCfgParams,
    pub pa_ramp_time: PaRampTime,
    pub chip_output_pwr_in_dbm_configured: i8,
    pub chip_output_pwr_in_dbm_expected: i8,
}

pub trait Bsp {
    fn get_tx_cfg<T: Hal>(
        context: &Sx1276Ral<T>, // RAL context
        system_output_pwr_in_dbm: i8,
        freq_in_hz: u32,
    ) -> TxCfgOutputParams;

    fn get_ocp_value<T: Hal>(
        context: &Sx1276Ral<T>,       // RAL context
        ocp_trim_value: &mut OcpTrim, // current ocp_trim_value
    );
}
