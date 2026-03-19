pub use error::Error;
use ral as radio;
use registers::*;

type Result<T> = std::result::Result<T, error::Error>;

// #############################################
// #############################################
//

pub struct Reception {
    pub data: Vec<u8>,
    pub rss: i32,
    pub snr: i32,
}

pub struct Lora {
    hal: hal::Hal,
}

impl Lora {
    pub fn new(configs: Configs) -> Result<Lora> {
        let mut hal = hal::init()?;
        hal.reset();
        Lora { hal }.init(configs)
    }

    pub fn transmit(&mut self, payload: &[u8]) -> Result<usize> {
        if payload.len() > 255 {
            return Err(Error::PayloadLenOver255);
        }

        self.hal.single_write(
            Reg::DioMapping1,
            DioMapping1 {
                dio0_mapping: Dio0::TxDone,
                dio1_mapping: Dio1::Nop,
                dio2_mapping: Dio2::Nop,
                dio3_mapping: Dio3::CadDone,
            }
            .serialize(),
        )?;

        // clear all radio IRQ flags
        self.hal.single_write(Reg::IrqFlags, 0xFF)?;
        // mask all IRQs but TxDone
        self.hal
            .single_write(Reg::IrqFlagsMask, !(IrqFlag::TxDone as u8))?;

        // initialize the payload size and address pointers
        self.hal.single_write(Reg::FifoTxBaseAddr, 0x00)?;
        self.hal.single_write(Reg::FifoAddrPtr, 0x00)?;
        self.hal
            .single_write(Reg::PayloadLength, payload.len() as u8)?;

        // download buffer to the radio FIFO
        let len = self.hal.fifo_write(payload)?;
        // now we actually start the transmission
        self.op_mode(Mode::Tx)?;

        Ok(len)
    }

    pub fn try_receive(&mut self) -> Result<Option<Reception>> {
        if self.hal.rx_done() {
            return Ok(None);
        }

        let data = self.receive_bytes()?;

        let snr = {
            let reg_value = self.hal.single_read(Reg::PktSnrValue)?;
            if reg_value & 0x80 != 0 {
                // The SNR sign bit is 1
                // Invert and divide by 4
                -((!reg_value + 1 >> 2) as i32)
            } else {
                // Divide by 4
                (reg_value >> 2) as i32
            }
        };

        let rss = {
            const CORRECTION: i32 = -157;
            let rssi = CORRECTION + self.hal.single_read(Reg::PktRssiValue)? as i32;
            if snr < 0 { rssi + snr / 4 } else { rssi }
        };

        Ok(Some(Reception { data, snr, rss }))
    }

    pub fn op_mode_lora(&mut self) -> Result<()> {
        // This also forces sleep mode ?
        // TBD: sx1276 high freq
        Ok(self.hal.single_write(
            Reg::OpMode,
            OpMode {
                long_range_mode: true,
                access_shared_reg: false,
                low_frequency_mode_on: true,
                mode: Mode::Sleep,
            }
            .serialize(),
        )?)
    }

    pub fn op_mode(&mut self, mode: Mode) -> Result<()> {
        // Overwrite mode and keep other fields as is
        let mut op_mode = OpMode::deserialize(self.hal.single_read(Reg::OpMode)?);
        op_mode.mode = mode;
        Ok(self.hal.single_write(Reg::OpMode, op_mode.serialize())?)
    }

    pub fn config_pa_ramp_time(&mut self, time: PaRampTime) -> Result<()> {
        // PA: power amplification, PA ramp: rise/fall time of PA ramp up/down
        let mut pa_ramp = PaRamp::deserialize(self.hal.single_read(Reg::PaRamp)?);
        pa_ramp.time = time;
        Ok(self.hal.single_write(Reg::PaRamp, pa_ramp.serialize())?)
    }

    // Set PA config (2-17 dBm using PA_BOOST)
    // Docs seem to indicate that 17 pw == lowest (2 dBm), 2 pw == highest (17 dBm)
    pub fn config_power(&mut self, pw: u8) -> Result<()> {
        Ok(self.hal.single_write(
            Reg::PaConfig,
            PaConfig {
                pa_select_boost: true,
                max_power: 0x00,
                output_power: (if pw < 2 {
                    0
                } else if pw > 17 {
                    15
                } else {
                    pw - 2
                }) as u8,
            }
            .serialize()
            .map_err(Error::OpCode)?,
        )?)
    }

    fn init(mut self, configs: Configs) -> Result<Lora> {
        self.hal.reset();

        // Check SoC
        if self.hal.single_read(Reg::Version)? == radio::version() {
            println!("init: SX1276 detected, starting.");
        } else {
            return Err(Error::UnknownTransceiver);
        }

        self.op_mode(Mode::Sleep)?;

        let c = configs;

        self.hal.single_write(Reg::SyncWord, c.sync_word)?;

        let frf = c.frf.serialize().map_err(Error::OpCode)?;
        self.hal.single_write(Reg::FrfMsb, frf.0)?;
        self.hal.single_write(Reg::FrfMid, frf.1)?;
        self.hal.single_write(Reg::FrfLsb, frf.2)?;

        self.hal
            .single_write(Reg::ModemConfig1, c.modem_config1.serialize())?;
        self.hal.single_write(
            Reg::ModemConfig2,
            c.modem_config2.serialize().map_err(Error::OpCode)?,
        )?;
        self.hal
            .single_write(Reg::ModemConfig3, c.modem_config3.serialize())?;

        // Reception window length (preamble detection) in num of symb
        // (only useful in single reception op mode?)
        self.hal
            .single_write(Reg::SymbTimeoutLsb, c.symb_timeout_lsb)?;

        // Enables dropping bad packets (e.g. if too long)
        self.hal
            .single_write(Reg::MaxPayloadLength, c.max_payload)?;
        // period in symb between freq. hops (disable)
        self.hal.single_write(Reg::HopPeriod, 0x00)?;

        // Set the initial SPI FIFO addr to the FIFO memory base addr
        self.copy_reg(Reg::FifoRxBaseAddr, Reg::FifoAddrPtr)?;

        // LnaGain future value may be controlled by AgcAuto
        self.hal.single_write(Reg::Lna, c.lna.serialize())?;

        self.op_mode_lora()?;
        self.op_mode(Mode::Stdby)?; // enter standby mode (required for FIFO loading))

        Ok(self)
    }

    fn receive_bytes(&mut self) -> Result<Vec<u8>> {
        // clear rxDone
        self.hal
            .single_write(Reg::IrqFlags, IrqFlag::RxDone as u8)?;

        let irq_flags = self.hal.single_read(Reg::IrqFlags)?;

        // Check CRC
        if irq_flags & IrqFlag::PayloadCrcError as u8 != 0 {
            self.hal
                .single_write(Reg::IrqFlags, IrqFlag::PayloadCrcError as u8)?;
            return Err(Error::PayloadCrcError);
        }

        let fifo_rx_current_addr = self.hal.single_read(Reg::FifoRxCurrentAddr)?;
        self.hal
            .single_write(Reg::FifoAddrPtr, fifo_rx_current_addr)?;

        let rx_nb_bytes = self.hal.single_read(Reg::RxNbBytes)?;
        Ok(self.hal.fifo_read(rx_nb_bytes)?)
    }

    fn copy_reg(&mut self, source: Reg, dest: Reg) -> Result<()> {
        let value = self.hal.single_read(source)?;
        Ok(self.hal.single_write(dest, value)?)
    }
}
