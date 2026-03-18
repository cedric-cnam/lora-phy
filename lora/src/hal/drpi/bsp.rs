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

use crate::ral::sx1276::bsp::{Bsp, TxCfgOutputParams};
use crate::ral::sx1276::{OcpTrim, PaRampTime, PaSelect};
use crate::ral::sx1276::{PaCfgParams, RF_FREQUENCY_MID_BAND_THRESHOLD, Sx1276Ral};

////////////////////////////////////////////////////
// Board Support Package for the SX127x-specific RAL

enum MbedShield {
    SX1276MB1LAS,
    SX1276MB1MAS,
}

// This may need to be revised as it is for another board
// https://os.mbed.com/components/SX1276MB1xAS
const SX1276_MBED_SHIELD: MbedShield = MbedShield::SX1276MB1MAS;

pub struct DraginoHat;

impl Bsp for DraginoHat {
    fn get_tx_cfg<RpiHal>(
        _: &Sx1276Ral<RpiHal>, // RAL context
        system_output_pwr_in_dbm: i8,
        freq_in_hz: u32,
    ) -> TxCfgOutputParams {
        // SX1276MB1LAS: in EU868 pa_select=BOOST, is_20_dbm_output_on=true
        // SX1276MB1MAS: pa_select=RFO, is_20_dbm_output_on=false
        let pa_cfg = match SX1276_MBED_SHIELD {
            MbedShield::SX1276MB1LAS => {
                if freq_in_hz > RF_FREQUENCY_MID_BAND_THRESHOLD {
                    PaCfgParams {
                        pa_select: PaSelect::PaBoost,
                        is_20_dbm_output_on: true,
                    }
                } else {
                    PaCfgParams {
                        pa_select: PaSelect::Rfo,
                        is_20_dbm_output_on: false,
                    }
                }
            }
            MbedShield::SX1276MB1MAS => PaCfgParams {
                pa_select: PaSelect::Rfo,
                is_20_dbm_output_on: false,
            },
        };

        // SX1276MB1LAS: in EU868 caps pwr values between 5 and 20
        // SX1276MB1MAS: always caps pwr values between -4 and 15
        let chip_output_pwr_in_dbm = {
            let power = system_output_pwr_in_dbm + 0; // power offset?

            let (max, min) = match pa_cfg.pa_select {
                PaSelect::PaBoost => {
                    if pa_cfg.is_20_dbm_output_on {
                        (5, 20)
                    } else {
                        (2, 17)
                    }
                }
                PaSelect::Rfo => (-4, 15),
            };

            if power < min {
                min
            } else if power > max {
                max
            } else {
                power
            }
        };

        TxCfgOutputParams {
            pa_cfg,
            pa_ramp_time: PaRampTime::US40,
            chip_output_pwr_in_dbm_configured: chip_output_pwr_in_dbm,
            chip_output_pwr_in_dbm_expected: chip_output_pwr_in_dbm,
        }
    }

    fn get_ocp_value<RpiHal>(
        _: &Sx1276Ral<RpiHal>, // context
        _: &mut OcpTrim,       // ocp_trim_value
    ) {
    }
}
