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
 - Par défaut (SF7, 868.1MHz, 23dBm, 255B, 41000ms, 1000 paquets)
sudo ./phy_dev

 - Personnalisé avec log
sudo ./phy_dev --sf 10 --power 14 --payload 100 --wait 1000 --nbpkt 500 --log test.csv

 - Mode jammer (wait forcé à 0, boucle infinie)
sudo ./phy_dev --jammer --sf 7 --freq 868100000 --power 14 --payload 2

 - Mode jammer avec log
sudo ./phy_dev --jammer --sf 7 --freq 868100000 --power 14 --payload 2 --log jam_log.csv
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
const DEFAULT_WAIT_MS: u64 = 41000;
const DEFAULT_NBPKT: u32 = 1000;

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

struct AppConfig {
    sf: u8,
    freq: u32,
    power: u8,
    payload_len: usize,
    wait_ms: u64,
    nb_pkt: u32,
    jammer: bool,
    log_file: Option<String>,
}

/// Affiche l'aide
fn print_usage() {
    println!("Usage: phy_dev [OPTIONS]");
    println!();
    println!("OPTIONS:");
    println!("  --sf <7-12>         Spreading Factor                (defaut: 7)");
    println!("  --freq <Hz>         Frequence en Hz                 (defaut: 868100000)");
    println!("  --power <0-23>      Puissance TX en dBm             (defaut: 23)");
    println!("  --payload <1-255>   Taille payload bytes            (defaut: 255)");
    println!("  --wait <ms>         Attente entre TX en ms          (defaut: 41000)");
    println!("  --nbpkt <n>         Arret apres n paquets envoyes   (defaut: 1000)");
    println!("  --log <fichier>     Active les logs CSV dans fichier (desactive par defaut)");
    println!("  --jammer            Mode jammer: wait=0, boucle infinie (ignore --nbpkt et --wait)");
    println!("  --help              Affiche cette aide");
}

/// Parse les arguments de la ligne de commande
fn parse_args() -> AppConfig {
    let args: Vec<String> = env::args().collect();
    let mut config = AppConfig {
        sf: DEFAULT_SF,
        freq: DEFAULT_FREQ,
        power: DEFAULT_POWER,
        payload_len: DEFAULT_PAYLOAD_LEN,
        wait_ms: DEFAULT_WAIT_MS,
        nb_pkt: DEFAULT_NBPKT,
        jammer: false,
        log_file: None,
    };

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--sf"      => { i += 1; config.sf = args[i].parse().expect("SF invalide"); }
            "--freq"    => { i += 1; config.freq = args[i].parse().expect("Freq invalide"); }
            "--power"   => { i += 1; config.power = args[i].parse().expect("Power invalide"); }
            "--payload" => { i += 1; config.payload_len = args[i].parse().expect("Payload invalide"); }
            "--wait"    => { i += 1; config.wait_ms = args[i].parse().expect("Wait invalide"); }
            "--nbpkt"   => { i += 1; config.nb_pkt = args[i].parse().expect("Nb pkt invalide"); }
            "--log"     => { i += 1; config.log_file = Some(args[i].clone()); }
            "--jammer"  => { config.jammer = true; }
            "--help" | "-h" => { print_usage(); std::process::exit(0); }
            _ => {
                println!("Option inconnue: {}", args[i]);
                print_usage();
                std::process::exit(1);
            }
        }
        i += 1;
    }

    // En mode jammer, on force wait=0
    if config.jammer {
        config.wait_ms = 0;
    }

    config
}

pub fn main() -> Result<(), lora::Error> {
    let config = parse_args();
    let sf = sf_from_u8(config.sf);

    let mut lora = Lora::new(Configs {
        sync_word: 0x12,
        frf: Frf { freq: config.freq },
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
    lora.config_power(config.power)?;

    // Affichage de la configuration
    if config.jammer {
        println!(
            "=== MODE JAMMER ===\nConfig: SF{} | {:.3} MHz | {}dBm | {}B | wait=0ms | boucle infinie",
            config.sf, (config.freq as f64) / 1_000_000.0, config.power, config.payload_len
        );
    } else {
        println!(
            "Config: SF{} | {:.3} MHz | {}dBm | {}B | wait={}ms | stop={}pkt",
            config.sf, (config.freq as f64) / 1_000_000.0, config.power,
            config.payload_len, config.wait_ms, config.nb_pkt
        );
    }

    match &config.log_file {
        Some(f) => println!("Log: {}", f),
        None    => println!("Log: desactive"),
    }
    println!("------------------");

    // Ouvrir le fichier CSV si le log est activé
    let mut file = config.log_file.as_ref().map(|path| {
        let f = OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .expect("Impossible d'ouvrir le fichier de log");
        f
    });

    // Ecrire l'en-tête CSV si le fichier est vide
    if let Some(ref mut f) = file {
        if f.metadata().map(|m| m.len() == 0).unwrap_or(true) {
            writeln!(f,
                "event,timestamp,pkt_count,sf,power_dbm,freq_hz,payload_len,payload_hex"
            ).unwrap();
        }
    }

    let mut rng = rand::thread_rng();
    let mut pkt_count: u32 = 0;

    loop {
        // En mode normal, on s'arrête après nb_pkt paquets
        if !config.jammer && pkt_count >= config.nb_pkt {
            println!("==> {} paquets envoyes, arret.", config.nb_pkt);
            break Ok(());
        }

        let payload: Vec<u8> = (0..config.payload_len).map(|_| rng.gen()).collect();
        pkt_count += 1;

        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();

        println!(
            "[pkt #{}] {} | {}B : {:02X?}{}",
            pkt_count,
            timestamp,
            config.payload_len,
            &payload[..config.payload_len.min(16)],
            if config.payload_len > 16 { " ..." } else { "" }
        );

        lora.transmit(&payload)?;

        // Ecriture dans le fichier CSV si log activé
        if let Some(ref mut f) = file {
            let hex: String = payload.iter().map(|b| format!("{:02X}", b)).collect();
            writeln!(f, "TX,{},{},{},{},{},{},{}",
                timestamp, pkt_count, config.sf, config.power,
                config.freq, config.payload_len, hex
            ).unwrap();
            f.flush().unwrap();
        }

        if config.wait_ms > 0 {
            thread::sleep(time::Duration::from_millis(config.wait_ms));
        }
    }
}
