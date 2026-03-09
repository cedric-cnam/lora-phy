use lora::{self, opcodes::*, *};
use rand::Rng;
use std::{env, thread};
use std::fs::OpenOptions;
use std::io::Write;
use std::time::{Duration, Instant};
use chrono::Local;

// ── Valeurs par défaut ─────────────────────────────────────────────────
const DEFAULT_SF: u8             = 7;
const DEFAULT_FREQ: u32          = 868_100_000;
const DEFAULT_POWER: u8          = 14;
const DEFAULT_PAYLOAD_LEN: usize = 12;
const DEFAULT_WAIT_MS: u64       = 41_000;
const DEFAULT_NBPKT: u32         = 1000;
const DEFAULT_DEV_ID: u16        = 0x0001;

// ── Sync word ──────────────────────────────────────────────────────────
// 0x34 = LoRaWAN public  → gateway le voit
// 0x12 = LoRaWAN privé   → gateway l'ignore
const LORAWAN_PUBLIC_SYNC_WORD: u8 = 0x34;

const BW_KHZ: u32       = 125;
const CODING_RATE: u8    = 1;   // CR 4/5
const PREAMBLE_LEN: u16  = 8;

// ── Header d'identification dans le payload ────────────────────────────
// Structure: [MAGIC 2B] [DEV_ID 2B] [PKT_COUNT 4B] [random...]
//             0xCA 0xFE   variable     big-endian
const MAGIC: [u8; 2] = [0xCA, 0xFE];
const HEADER_LEN: usize = 2 + 2 + 4;  // MAGIC(2) + DEV_ID(2) + PKT_COUNT(4) = 8

// ── Helpers ────────────────────────────────────────────────────────────

fn sf_from_u8(val: u8) -> SpreadingFactor {
    match val {
        7  => SpreadingFactor::SF7,
        8  => SpreadingFactor::SF8,
        9  => SpreadingFactor::SF9,
        10 => SpreadingFactor::SF10,
        11 => SpreadingFactor::SF11,
        12 => SpreadingFactor::SF12,
        _  => panic!("SF doit être entre 7 et 12"),
    }
}

fn needs_ldro(sf: u8) -> bool {
    matches!(sf, 11 | 12)
}

/// Calcul du Time on Air en ms (formule Semtech AN1200.13)
fn compute_time_on_air_ms(
    sf: u8, bw_khz: u32, cr: u8, preamble_len: u16,
    payload_len: usize, implicit_header: bool, crc_on: bool, ldro: bool,
) -> u64 {
    let t_sym_ms = (1u64 << sf as u32) as f64 / bw_khz as f64;
    let n_preamble = preamble_len as f64 + 4.25;

    let de    = if ldro { 1.0 } else { 0.0 };
    let ih    = if implicit_header { 1.0 } else { 0.0 };
    let crc_v = if crc_on { 1.0 } else { 0.0 };

    let numerator   = 8.0 * payload_len as f64
                    - 4.0 * sf as f64
                    + 28.0 + 16.0 * crc_v - 20.0 * ih;
    let denominator = 4.0 * (sf as f64 - 2.0 * de);

    let n_payload = 8.0 + f64::max(
        (numerator / denominator).ceil() * (cr as f64 + 4.0),
        0.0,
    );

    ((n_preamble + n_payload) * t_sym_ms).ceil() as u64
}

/// Construit le payload avec header identifiant + compteur + random
fn build_payload(dev_id: u16, pkt_count: u32, total_len: usize, rng: &mut impl Rng) -> Vec<u8> {
    let mut payload = Vec::with_capacity(total_len);

    // Header : MAGIC (2B) + DEV_ID (2B) + PKT_COUNT (4B)
    payload.extend_from_slice(&MAGIC);
    payload.extend_from_slice(&dev_id.to_be_bytes());
    payload.extend_from_slice(&pkt_count.to_be_bytes());

    // Remplir le reste avec des octets aléatoires
    let random_len = total_len.saturating_sub(HEADER_LEN);
    for _ in 0..random_len {
        payload.push(rng.gen());
    }

    // Tronquer si total_len < HEADER_LEN (petit payload)
    payload.truncate(total_len);

    payload
}

// ── Configuration CLI ──────────────────────────────────────────────────

struct AppConfig {
    sf: u8,
    freq: u32,
    power: u8,
    payload_len: usize,
    wait_ms: u64,
    nb_pkt: u32,
    jammer: bool,
    dev_id: u16,
    log_file: Option<String>,
}

fn print_usage() {
    println!("Usage: phy_dev [OPTIONS]");
    println!();
    println!("Envoie des paquets LoRa bruts (couche PHY) sans join LoRaWAN.");
    println!("Chaque payload contient un header [CAFE][DEV_ID][PKT_COUNT]");
    println!("pour identifier l'ED côté gateway.");
    println!();
    println!("OPTIONS:");
    println!("  --sf <7-12>         Spreading Factor                (défaut: {})", DEFAULT_SF);
    println!("  --freq <Hz>         Fréquence en Hz                 (défaut: {})", DEFAULT_FREQ);
    println!("  --power <2-17>      Puissance TX en dBm             (défaut: {})", DEFAULT_POWER);
    println!("  --payload <1-255>   Taille payload bytes            (défaut: {})", DEFAULT_PAYLOAD_LEN);
    println!("  --wait <ms>         Attente entre TX en ms          (défaut: {})", DEFAULT_WAIT_MS);
    println!("  --nbpkt <n>         Arrêt après n paquets           (défaut: {})", DEFAULT_NBPKT);
    println!("  --devid <0-65535>   Identifiant du device           (défaut: {})", DEFAULT_DEV_ID);
    println!("  --log <fichier>     Active les logs CSV");
    println!("  --jammer            Mode jammer: wait=0, boucle infinie");
    println!("  --help              Affiche cette aide");
    println!();
    println!("PAYLOAD FORMAT:");
    println!("  Bytes 0-1:  MAGIC  = 0xCAFE (signature fixe)");
    println!("  Bytes 2-3:  DEV_ID = identifiant du device (big-endian)");
    println!("  Bytes 4-7:  PKT_COUNT = compteur de paquet (big-endian)");
    println!("  Bytes 8+:   données aléatoires");
    println!();
    println!("FILTRAGE PYTHON:");
    println!("  raw = base64.b64decode(pkt['data'])");
    println!("  is_mine = raw[:2] == b'\\xCA\\xFE' and raw[2:4] == b'\\x00\\x01'");
}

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
        dev_id: DEFAULT_DEV_ID,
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
            "--devid"   => { i += 1; config.dev_id = args[i].parse().expect("DEV_ID invalide"); }
            "--log"     => { i += 1; config.log_file = Some(args[i].clone()); }
            "--jammer"  => { config.jammer = true; }
            "--help" | "-h" => { print_usage(); std::process::exit(0); }
            other => {
                eprintln!("Option inconnue: {}", other);
                print_usage();
                std::process::exit(1);
            }
        }
        i += 1;
    }

    if config.jammer { config.wait_ms = 0; }

    // Avertir si payload trop petit pour contenir le header complet
    if config.payload_len < HEADER_LEN {
        eprintln!("⚠ payload ({} B) < header ({} B) : le header sera tronqué !",
            config.payload_len, HEADER_LEN);
        eprintln!("  Minimum recommandé : --payload {}", HEADER_LEN);
    }

    config
}

// ── Main ───────────────────────────────────────────────────────────────

pub fn main() -> Result<(), lora::Error> {
    let config = parse_args();
    let sf_enum = sf_from_u8(config.sf);
    let ldro = needs_ldro(config.sf);

    let toa_ms = compute_time_on_air_ms(
        config.sf, BW_KHZ, CODING_RATE, PREAMBLE_LEN,
        config.payload_len, false, true, ldro,
    );
    let tx_timeout = Duration::from_millis(toa_ms * 2 + 100);

    // ── Init radio — pas de join, pas de LoRaWAN, PHY direct ──
    let mut lora = Lora::new(Configs {
        sync_word: LORAWAN_PUBLIC_SYNC_WORD,
        frf: Frf { freq: config.freq },
        modem_config1: ModemConfig1 {
            bw: Bandwidth::KHz125,
            coding_rate: CodingRate::CR4_5,
            implicit_header_mode_on: false,
        },
        modem_config2: ModemConfig2 {
            sf: sf_enum,
            tx_continuous_mode: false,
            rx_payload_crc_on: true,
            symb_timeout_msb: 0,
        },
        symb_timeout_lsb: match sf_enum {
            SpreadingFactor::SF10 | SpreadingFactor::SF11 | SpreadingFactor::SF12 => 5,
            _ => 8,
        },
        modem_config3: ModemConfig3 {
            low_data_rate_optimize: ldro,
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

    // ── Affichage ──
    println!("╔══════════════════════════════════════════╗");
    println!("║  phy_dev — TX LoRa PHY (pas de join)    ║");
    println!("╚══════════════════════════════════════════╝");
    if config.jammer {
        println!("  ⚠ MODE JAMMER (boucle infinie, wait=0)");
    }
    println!("  SF{}  |  {:.3} MHz  |  {}dBm  |  {}B payload",
        config.sf, config.freq as f64 / 1e6, config.power, config.payload_len);
    println!("  BW=125kHz  |  CR=4/5  |  sync=0x{:02X}  |  CRC=on",
        LORAWAN_PUBLIC_SYNC_WORD);
    println!("  DEV_ID=0x{:04X}  |  MAGIC=0x{:02X}{:02X}",
        config.dev_id, MAGIC[0], MAGIC[1]);
    println!("  ToA={} ms  |  timeout={} ms  |  wait={} ms",
        toa_ms, tx_timeout.as_millis(), config.wait_ms);
    if !config.jammer {
        println!("  Arrêt après {} paquets", config.nb_pkt);
    }
    match &config.log_file {
        Some(f) => println!("  Log: {}", f),
        None    => println!("  Log: désactivé"),
    }
    println!("  Header: [CAFE][{:04X}][pkt_count_4B][random...]", config.dev_id);
    println!("──────────────────────────────────────────");

    // ── Fichier CSV ──
    let mut file = config.log_file.as_ref().map(|path| {
        OpenOptions::new().create(true).append(true).open(path)
            .expect("Impossible d'ouvrir le fichier de log")
    });
    if let Some(ref mut f) = file {
        if f.metadata().map(|m| m.len() == 0).unwrap_or(true) {
            writeln!(f,
                "event,timestamp,dev_id,pkt_count,sf,power_dbm,freq_hz,\
                 payload_len,toa_ms,tx_duration_ms,status,payload_hex"
            ).unwrap();
        }
    }

    // ── Boucle TX ──
    let mut rng = rand::thread_rng();
    let mut pkt_count: u32 = 0;
    let mut tx_fail_count: u32 = 0;

    loop {
        if !config.jammer && pkt_count >= config.nb_pkt {
            println!("==> {} paquets envoyés ({} échecs), arrêt.",
                config.nb_pkt, tx_fail_count);
            break Ok(());
        }

        pkt_count += 1;

        // Construire le payload avec header identifiant
        let payload = build_payload(config.dev_id, pkt_count, config.payload_len, &mut rng);

        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();

        // Transmission bloquante (attend TxDone sur DIO0)
        let tx_start = Instant::now();
        let tx_result = lora.transmit_blocking(&payload, tx_timeout);
        let tx_duration_ms = tx_start.elapsed().as_millis();

        let (status, _tx_ok) = match &tx_result {
            Ok(_)  => ("OK", true),
            Err(e) => {
                eprintln!("  WARN pkt #{}: {}", pkt_count, e);
                tx_fail_count += 1;
                ("FAIL", false)
            }
        };

        println!(
            "[pkt #{:>5}] {} | dev=0x{:04X} | TX {:>5}ms | {}",
            pkt_count, timestamp, config.dev_id, tx_duration_ms, status
        );

        // Log CSV
        if let Some(ref mut f) = file {
            let hex: String = payload.iter().map(|b| format!("{:02X}", b)).collect();
            writeln!(f, "TX,{},0x{:04X},{},{},{},{},{},{},{},{},{}",
                timestamp, config.dev_id, pkt_count, config.sf, config.power,
                config.freq, config.payload_len, toa_ms,
                tx_duration_ms, status, hex
            ).unwrap();
            f.flush().unwrap();
        }

        // Délai inter-paquet APRÈS confirmation TxDone
        if config.wait_ms > 0 {
            thread::sleep(Duration::from_millis(config.wait_ms));
        }
    }
}
