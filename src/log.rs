use std::io::Write;
use std::time::Duration;

use super::{CliOptions, HEADER_LEN, MAGIC, Mode, Result, SYNC_WORD};

fn payload_to_hex_str(v: &[u8]) -> String {
    v.iter().fold(String::new(), |mut output, b| {
        use std::fmt::Write;
        let _ = write!(output, "{b:02X}");
        output
    })
}

pub fn display_tx_config(config: &CliOptions, toa: &Duration) {
    println!("\t\t\t.--------------------------.");
    println!("\t\t\t|  lora_phy - TX LoRa PHY  |");
    println!("\t\t\t'--------------------------'\n");

    // Notice user if the payload len is too small to fully contain the header
    if config.payload_len < HEADER_LEN {
        eprintln!(
            "WARN: payload ({} B) < header ({} B): header will be truncated!\n      Minimum recommended: --payload {}\n",
            config.payload_len, HEADER_LEN, HEADER_LEN
        );
    }

    if matches!(config.mode, Mode::ContinuousJamming) {
        println!("WARN: JAMMER MODE (infinite loop, wait=0)\n");
    }

    println!(
        "TX Params:\n\n    | RF={:.3}MHz\t| SF={}\t\t| power={}dBm\t| payload={}B\t|",
        f64::from(config.freq) / 1e6,
        config.sf,
        config.power,
        config.payload_len
    );
    println!("    | BW=125kHz\t\t| CR=4/5\t| sync={SYNC_WORD:#04X}\t| CRC=on\t|");
    println!("    | ToA={:.3?}\t| wait={:?}\t|\n", toa, config.wait);
    println!(
        "Payload: [{:X}{:X}][{:04X}][pkt_count_4B][random...]\n",
        MAGIC[0], MAGIC[1], config.dev_id
    );
    if matches!(config.mode, Mode::PeriodicSend) {
        println!("Stopping after {} packets\n", config.nb_pkt);
    }
    match &config.log_file {
        Some(f) => println!("Log: {f}\n"),
        None => println!("Log: disabled\n"),
    }
    println!("----------------------------------------------------------------------------");
}

pub fn display_rx_config(config: &CliOptions) {
    println!("\t\t\t.--------------------------.");
    println!("\t\t\t|  lora_phy - RX LoRa PHY  |");
    println!("\t\t\t'--------------------------'\n");
    println!(
        "RX Params:\n\n    | freq={:.3}MHz\t| SF={}\t\t| BW=125kHz\t| CR=4/5\t|\n",
        f64::from(config.freq) / 1e6,
        config.sf
    );
    println!("----------------------------------------------------------------------------");
}

pub fn display_tx_record(dev_id: u16, tx_record: &TxRecord) {
    println!(
        "[pkt #{:>5}] {} | dev=0x{:04X} | TX {:.3?} | {}",
        tx_record.pkt_count, tx_record.timestamp, dev_id, tx_record.tx_duration, tx_record.status
    );
}

pub fn display_rx_result(rx_result: &Result<Vec<u8>>, timestamp: &str) {
    match rx_result {
        Ok(v) => println!("{timestamp} - RX: {}", payload_to_hex_str(v)),
        Err(e) => eprintln!("{timestamp} - RX: {e}"),
    }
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
                payload_to_hex_str(tx_record.payload)
            )
            .and_then(|()| w.flush())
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
