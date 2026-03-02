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

// LoRa end-device for test purposes

/* Exemples:
 - Par défaut (SF7, 868.1MHz, 23dBm, 255B, 41000s)
sudo ./phy_dev

 - Personnalisé
sudo ./phy_dev --sf 10 --power 14 --payload 100 --wait 1000 --log test.csv

sudo ./phy_dev --sf 12 --freq 868100000 --power 2 --payload 222 --wait 1000 --nbpkt 11000 --log test4.csv

 - Mode jammer
 sudo ./phy_dev --sf 7 --freq 868100000 --power 14 --payload 2 --wait 0 --log testJam.csv
*/

use lora::{self, opcodes::*, *};
use rand::Rng;
use std::{env, thread, time};
use std::fs::OpenOptions;
use std::io::Write;
use chrono::Local;

// Valeurs par défaut
const DEFAULT_SF: u8 = 7;
const DEFAULT_FREQ: u32 = 868100000;
const DEFAULT_POWER: u8 = 23;
const DEFAULT_PAYLOAD_LEN: usize = 255;
//const DEFAULT_WAIT_SECS: u64 = 41;
const DEFAULT_WAIT_MS: u64 = 41000;
const DEFAULT_STOP: u32 = 1000; //nb de packet transmis avant l'arrêt de la boucle

/// Convertit un u8 (7–12) en enum SpreadingFactor
fn sf_from_u8(val: u8) -> SpreadingFactor {
    match val {
        7  => SpreadingFactor::SF7,
        8  => SpreadingFactor::SF8,
        9  => SpreadingFactor::SF9,
        10 => SpreadingFactor::SF10,
        11 => SpreadingFactor::SF11,
        12 => SpreadingFactor::SF12,
        _  => panic!("SF doit etre entre 7 et 12"),
    }
}

/// Affiche l'aide
fn print_usage() {
    println!("Usage: phy_dev [OPTIONS]");
    println!("  --sf <7-12>         Spreading Factor                (defaut: 7)");
    println!("  --freq <Hz>         Frequence en Hz                 (defaut: 868100000)");
    println!("  --power <0-23>      Puissance TX en dBm             (defaut: 23)");
    println!("  --payload <1-255>   Taille payload bytes            (defaut: 255)");
    println!("  --wait <ms>         Attente entre TX en ms          (defaut: 41000)");
    println!("  --log <fichier>     Fichier CSV de logs             (defaut: tx_log.csv)");
    println!("  --nbpkt             To stop loop after nb pkt send  (defaut: 10000)");
    println!("  --help              Affiche cette aide");
}

/// Parse les arguments de la ligne de commande
fn parse_args() -> (u8, u32, u8, usize, u64, u32, String) {
    let args: Vec<String> = env::args().collect();
    let mut sf = DEFAULT_SF;
    let mut freq = DEFAULT_FREQ;
    let mut power = DEFAULT_POWER;
    let mut payload_len = DEFAULT_PAYLOAD_LEN;
    let mut wait_ms = DEFAULT_WAIT_SECS;
    let mut nb_pkt_stop = DEFAULT_STOP;
    let mut log_file = String::from("tx_log.csv");

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--sf"      => { i += 1; sf = args[i].parse().expect("SF invalide"); }
            "--freq"    => { i += 1; freq = args[i].parse().expect("Freq invalide"); }
            "--power"   => { i += 1; power = args[i].parse().expect("Power invalide"); }
            "--payload" => { i += 1; payload_len = args[i].parse().expect("Payload invalide"); }
            "--wait"    => { i += 1; wait_secs = args[i].parse().expect("Wait invalide"); }
            "--nbpkt"    => { i += 1; nb_pkt_stop = args[i].parse().expect("Nb pkt invalide"); }
            "--log"     => { i += 1; log_file = args[i].clone(); }
            "--help" | "-h" => { print_usage(); std::process::exit(0); }
            _ => {
                println!("Option inconnue: {}", args[i]);
                print_usage();
                std::process::exit(1);
            }
        }
        i += 1;
    }
    (sf, freq, power, payload_len, wait_secs, nb_pkt_stop, log_file)
}

pub fn main() -> Result<(), lora::Error> {
    let (sf_val, freq, power, payload_len, wait_secs, nb_pkt_stop, log_file) = parse_args();
    let sf = sf_from_u8(sf_val);

    let mut lora = Lora::new(Configs {
        sync_word: 0x12,
        frf: Frf { freq },
        modem_config1: ModemConfig1 {
            bw: Bandwidth::KHz125,
            coding_rate: CodingRate::CR4_5,
            implicit_header_mode_on: false,
        },
        modem_config2: ModemConfig2 {
            sf,
            tx_continuous_mode: false,
            rx_payload_crc_on: true,
            symb_timeout_msb: 0,
        },
        symb_timeout_lsb: match sf {
            SpreadingFactor::SF10 | SpreadingFactor::SF11 | SpreadingFactor::SF12 => 5,
            _ => 8,
        },
        modem_config3: ModemConfig3 {
            low_data_rate_optimize: match sf {
                SpreadingFactor::SF11 | SpreadingFactor::SF12 => true,
                _ => false,
            },
            agc_auto_on: true,
        },
        lna: Lna {
            lna_gain: LnaGain::G1,
            lna_boost_hf: true,
        },
        max_payload: 255,
    })?;

    lora.config_pa_ramp_time(PaRampTime::US50)?;
    lora.config_power(power)?;

    println!(
        "Config: SF{} | {:.3} MHz | {}dBm | {}B | wait={}s | Stop at: {}pkt",
        sf_val, (freq as f64) / 1000000.0, power, payload_len, wait_secs, nb_pkt_stop
    );
    println!("Log: {}", log_file);
    println!("------------------");

    // Ouvrir le fichier CSV (création ou ajout)
    let mut file = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&log_file)
        .expect("Impossible d'ouvrir le fichier de log");

    // Ecrire l'en-tête CSV si le fichier est vide
    if file.metadata().map(|m| m.len() == 0).unwrap_or(true) {
        writeln!(file,
            "event,timestamp,pkt_count,sf,power_dbm,freq_hz,payload_len,payload_hex"
        ).unwrap();
    }

    let mut rng = rand::thread_rng();
    let mut pkt_count: u32 = 0;

    loop {
        if nb_pkt_stop <= pkt_count {
            //on sort de la boucle apres a voir atteind le nb de paquet désiré     
            break Ok(());  
        }

        let payload: Vec<u8> = (0..payload_len).map(|_| rng.gen()).collect();
        pkt_count += 1;

        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();
        let hex: String = payload.iter().map(|b| format!("{:02X}", b)).collect();

        println!(
            "[pkt #{}] {} | {}B : {:02X?}{}",
            pkt_count,
            timestamp,
            payload_len,
            &payload[..payload_len.min(16)],
            if payload_len > 16 { " ..." } else { "" }
        );

        lora.transmit(&payload)?;

        writeln!(file, "TX,{},{},{},{},{},{},{}",
            timestamp, pkt_count, sf_val, power, freq, payload_len, hex
        ).unwrap();
        file.flush().unwrap();

        //thread::sleep(time::Duration::from_secs(wait_secs));
        thread::sleep(time::Duration::from_millis(wait_ms));
    }
}
