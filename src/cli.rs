use std::time::Duration;

use super::{HEADER_LEN, Result};

const DEFAULT_SF: u8 = 7;
const DEFAULT_FREQ: u32 = 868_100_000;
const DEFAULT_POWER: i8 = 14;
const DEFAULT_PAYLOAD_LEN: u8 = 12;
const DEFAULT_WAIT_MS: u64 = 5_000;
const DEFAULT_NBPKT: u32 = 1000;
const DEFAULT_DEV_ID: u16 = 0x0001;

pub enum Mode {
    PeriodicSend,
    ContinuousJamming,
    ContinuousReceive,
}

pub struct CliOptions {
    pub mode: Mode,
    pub sf: u8,
    pub freq: u32,
    pub power: i8,
    pub boost: bool,
    pub payload_len: u8,
    pub wait: Duration,
    pub nb_pkt: u32,
    pub down: bool,
    pub dev_id: u16,
    pub log_file: Option<String>,
}

impl Default for CliOptions {
    fn default() -> Self {
        Self {
            mode: Mode::PeriodicSend,
            sf: DEFAULT_SF,
            freq: DEFAULT_FREQ,
            power: DEFAULT_POWER,
            boost: false,
            payload_len: DEFAULT_PAYLOAD_LEN,
            wait: Duration::from_millis(DEFAULT_WAIT_MS),
            nb_pkt: DEFAULT_NBPKT,
            down: false,
            dev_id: DEFAULT_DEV_ID,
            log_file: None,
        }
    }
}

#[inline]
pub fn print_usage() {
    println!(
        r"
Usage: lora_phy [OPTIONS]

Send raw LoRa packets (PHY layer) periodically.

See OPTIONS for other operating modes.

Each payload contains a header [CAFE][DEV_ID][PKT_COUNT] to identify
the end device on the gateway side.

OPTIONS:
    --wait <ms>         Wait between TX in ms           (default: {DEFAULT_WAIT_MS})
    --nbpkt <n>         Stop after n packets            (default: {DEFAULT_NBPKT})
    --jammer            Continuous jamming mode:   wait=0 (ignored), infinite loop
    --rx                Continuous reception mode: recv blocking, infinite loop
    --down              Inverts I/Q for downchirp generation/reception
    --freq <Hz>         Frequency in Hz                 (default: {DEFAULT_FREQ})
    --sf <7..12>        Spreading Factor                (default: {DEFAULT_SF})
    --power <-4..15>    TX power in dBm                 (default: {DEFAULT_POWER})
    --boost             Enable TX power <2..17> dBm range
    --payload <1..255>  Payload size in bytes           (default: {DEFAULT_PAYLOAD_LEN})
    --devid <0..65535>  Device identifier               (default: {DEFAULT_DEV_ID})
    --log <file>        Activate CSV logging
    --help              Print this help message

PAYLOAD FORMAT:
    Bytes 0-1:  MAGIC  = 0xCAFE (fixed signature)
    Bytes 2-3:  DEV_ID = device identifier (big-endian)
    Bytes 4-7:  PKT_COUNT = packet counter (big-endian)
    Bytes 8+:   random TxData"
    );
}

pub fn parse_args() -> Result<Option<CliOptions>> {
    fn parse_arg<T>(k: &str, v: Option<String>) -> Result<T>
    where
        T: std::str::FromStr,
        T::Err: std::error::Error,
    {
        v.ok_or_else(|| format!("Missing value for option {k}").into())
            .and_then(|v| {
                v.parse()
                    .map_err(|e| format!("Invalid value for option {k}: {v} (err: {e})").into())
            })
    }

    let mut config = CliOptions::default();

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--sf" => config.sf = parse_arg(&arg, args.next())?,
            "--freq" => config.freq = parse_arg(&arg, args.next())?,
            "--power" => config.power = parse_arg(&arg, args.next())?,
            "--boost" => config.boost = true,
            "--payload" => config.payload_len = parse_arg(&arg, args.next())?,
            "--wait" => config.wait = Duration::from_millis(parse_arg(&arg, args.next())?),
            "--nbpkt" => config.nb_pkt = parse_arg(&arg, args.next())?,
            "--devid" => config.dev_id = parse_arg(&arg, args.next())?,
            "--log" => config.log_file = Some(parse_arg(&arg, args.next())?),
            "--jammer" => config.mode = Mode::ContinuousJamming,
            "--down" => config.down = true,
            "--rx" => config.mode = Mode::ContinuousReceive,
            "--help" | "-h" => return Ok(None),
            other => return Err(format!("Unknown option: {other}").into()),
        }
    }

    if matches!(config.mode, Mode::ContinuousJamming) {
        config.wait = Duration::ZERO;
    }

    // Notice user if the payload len is too small to fully contain the header
    if config.payload_len < HEADER_LEN {
        eprintln!(
            "WARN: payload ({} B) < header ({} B) : header will be truncated!",
            config.payload_len, HEADER_LEN
        );
        eprintln!("  Minimum recommended: --payload {HEADER_LEN}");
    }

    Ok(Some(config))
}
