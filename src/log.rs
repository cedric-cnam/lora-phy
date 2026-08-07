use std::io::Write;
use std::time::Duration;

use super::{CliOptions, MAGIC, Mode, SYNC_WORD};

pub fn display_tx_config(config: &CliOptions, toa: &Duration, tx_timeout: &Duration) {
    println!(".------------------------------------.");
    println!("|  lora_phy - TX LoRa PHY (no join)  |");
    println!("'------------------------------------'");
    if matches!(config.mode, Mode::ContinuousJamming) {
        println!("  WARN: JAMMER MODE (infinite loop, wait=0)");
    }
    println!(
        "  SF{}  |  {:.3} MHz  |  {}dBm  |  {}B payload",
        config.sf,
        f64::from(config.freq) / 1e6,
        config.power,
        config.payload_len
    );
    println!("  BW=125kHz  |  CR=4/5  |  sync={SYNC_WORD:#04X}  |  CRC=on");
    println!(
        "  DEV_ID={:#06X}  |  MAGIC=0x{:02X}{:02X}",
        config.dev_id, MAGIC[0], MAGIC[1]
    );
    println!(
        "  ToA={:?}  |  timeout={:?}  |  wait={:?}",
        toa, tx_timeout, config.wait
    );
    if matches!(config.mode, Mode::PeriodicSend) {
        println!("  Stopping {} packets", config.nb_pkt);
    }
    match &config.log_file {
        Some(f) => println!("  Log: {f}"),
        None => println!("  Log: disabled"),
    }
    println!(
        "  Header: [CAFE][{:04X}][pkt_count_4B][random...]",
        config.dev_id
    );
    println!("------------------------------------------");
}

pub fn display_rx_config(config: &CliOptions) {
    println!(".--------------------------.");
    println!("|  lora_phy - RX LoRa PHY  |");
    println!("'--------------------------'");
    println!(
        "  SF{}  |  {:.3} MHz  |  BW=125kHz  |  CR=4/5",
        config.sf,
        f64::from(config.freq) / 1e6,
    );
    println!("------------------------------------------");
}

pub fn display_tx_record(dev_id: u16, tx_record: &TxRecord) {
    println!(
        "[pkt #{:>5}] {} | dev=0x{:04X} | TX {:?} | {}",
        tx_record.pkt_count,
        tx_record.timestamp,
        dev_id,
        tx_record.tx_duration,
        tx_record.status
    );
}

pub struct Logger {
    writer: Option<std::io::BufWriter<std::fs::File>>,
}

pub struct TxRecord<'a> {
    pub pkt_count: u32,
    pub payload: &'a [u8],
    pub timestamp: &'a str,
    pub tx_duration: &'a Duration,
    pub status: &'a str,
}

impl Logger {
    pub fn new(path: Option<&str>) -> Self {
        let mut file = path.and_then(|p| {
            std::fs::OpenOptions::new()
                .create(true)
                .append(true)
                .open(p)
                .inspect_err(|e| eprintln!("Error opening log file: {e}"))
                .ok()
        });

        if let Some(ref mut f) = file
            && f.metadata().map_or(true, |m| m.len() == 0)
        {
            writeln!(
                f,
                "event,timestamp,dev_id,pkt_count,sf,power_dbm,freq_hz,\
                 payload_len,toa_ms,tx_duration_ms,status,payload_hex"
            )
            .and_then(|()| f.sync_all())
            .unwrap_or_else(|e| eprintln!("Error writing header to log file: {e}"));
        }

        Self {
            writer: file.map(std::io::BufWriter::new),
        }
    }

    pub fn log_tx(&mut self, config: &CliOptions, toa: &Duration, tx_record: &TxRecord) {
        if let Some(ref mut w) = self.writer {
            let hex = tx_record
                .payload
                .iter()
                .fold(String::new(), |mut output, b| {
                    use std::fmt::Write;
                    let _ = write!(output, "{b:02X}");
                    output
                });
            writeln!(
                w,
                "TX,{},0x{:04X},{},{},{},{},{},{},{},{},{}",
                tx_record.timestamp,
                config.dev_id,
                tx_record.pkt_count,
                config.sf,
                config.power,
                config.freq,
                config.payload_len,
                toa.as_millis(),
                tx_record.tx_duration.as_millis(),
                tx_record.status,
                hex
            )
            .unwrap_or_else(|e| eprintln!("Error writing data to log file: {e}"));
        }
    }
}

impl Drop for Logger {
    fn drop(&mut self) {
        if let Some(ref mut w) = self.writer
            && let Err(e) = w.flush()
        {
            eprintln!("Failed to flush logger on drop: {e}");
        }
    }
}
