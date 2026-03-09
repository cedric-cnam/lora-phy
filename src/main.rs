use lora::{self, opcodes::*, *};
use rand::Rng;
use std::{env, thread};
use std::fs::OpenOptions;
use std::io::Write;
use chrono::Local;
use std::time::{Duration, Instant};

// ── Registres SX127x (mode LoRa) ──────────────────────────────────────
const REG_OP_MODE: u8            = 0x01;
const REG_IRQ_FLAGS_MASK: u8     = 0x11;
const REG_IRQ_FLAGS: u8          = 0x12;

// Bits dans RegIrqFlags
const IRQ_TX_DONE: u8  = 0x08; // bit 3
const IRQ_RX_DONE: u8  = 0x40; // bit 6

// Modes (3 bits LSB de RegOpMode)
const OPMODE_STDBY: u8 = 0x01;

// ── Valeurs par défaut ─────────────────────────────────────────────────
const DEFAULT_SF: u8           = 7;
const DEFAULT_FREQ: u32        = 868_100_000;
const DEFAULT_POWER: u8        = 23;
const DEFAULT_PAYLOAD_LEN: usize = 255;
const DEFAULT_WAIT_MS: u64     = 41_000;
const DEFAULT_NBPKT: u32       = 1000;

// Paramètres fixes utilisés pour le calcul du Time on Air
const BW_KHZ: u32       = 125;
const CODING_RATE: u8   = 1;   // CR 4/5 → valeur 1 dans la formule Semtech
const PREAMBLE_LEN: u16 = 8;

// ── Helpers SF ─────────────────────────────────────────────────────────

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

// ── Calcul du Time on Air (formule Semtech AN1200.13) ──────────────────

/// Retourne le Time on Air théorique en millisecondes.
fn compute_time_on_air_ms(
    sf: u8,
    bw_khz: u32,
    cr: u8,            // 1 pour CR 4/5, 2 pour CR 4/6, etc.
    preamble_len: u16,
    payload_len: usize,
    implicit_header: bool,
    crc_on: bool,
    ldro: bool,
) -> u64 {
    // Durée d'un symbole : 2^SF / BW (en ms si BW en kHz)
    let t_sym_ms = (1u64 << sf as u32) as f64 / bw_khz as f64;
    let n_preamble = preamble_len as f64 + 4.25;

    let de  = if ldro { 1.0 } else { 0.0 };
    let ih  = if implicit_header { 1.0 } else { 0.0 };
    let crc = if crc_on { 1.0 } else { 0.0 };

    let numerator   = 8.0 * payload_len as f64
                    - 4.0 * sf as f64
                    + 28.0
                    + 16.0 * crc
                    - 20.0 * ih;
    let denominator = 4.0 * (sf as f64 - 2.0 * de);

    let n_payload = 8.0 + f64::max(
        (numerator / denominator).ceil() * (cr as f64 + 4.0),
        0.0,
    );

    let toa_ms = (n_preamble + n_payload) * t_sym_ms;
    toa_ms.ceil() as u64
}

// ── Fonctions bas-niveau SX127x ────────────────────────────────────────
//
// NOTE : ces fonctions supposent que votre crate `lora` expose
//   lora.read_register(addr: u8)  -> Result<u8, Error>
//   lora.write_register(addr: u8, val: u8) -> Result<(), Error>
//
// Si ces méthodes sont privées, rendez-les publiques dans le crate,
// ou ajoutez-les comme wrappers autour de votre SPI.

/// Acquitte tous les flags IRQ en cours.
fn clear_irq_flags(lora: &mut Lora) -> Result<(), lora::Error> {
    lora.write_register(REG_IRQ_FLAGS, 0xFF)
}

/// Force le chip en mode Standby.
fn force_standby(lora: &mut Lora) -> Result<(), lora::Error> {
    let reg = lora.read_register(REG_OP_MODE)?;
    lora.write_register(REG_OP_MODE, (reg & 0xF8) | OPMODE_STDBY)
}

/// Configure le masque IRQ pour n'activer que TxDone.
/// RegIrqFlagsMask : 1 = masqué, 0 = actif.
fn set_tx_irq_mask(lora: &mut Lora) -> Result<(), lora::Error> {
    lora.write_register(REG_IRQ_FLAGS_MASK, !IRQ_TX_DONE) // 0xF7
}

/// Attend que le flag TxDone (bit 3) soit levé dans RegIrqFlags.
/// Retourne `true` si TxDone détecté, `false` si timeout.
fn wait_for_tx_done(lora: &mut Lora, timeout_ms: u64) -> Result<bool, lora::Error> {
    let start   = Instant::now();
    let timeout = Duration::from_millis(timeout_ms);

    loop {
        let flags = lora.read_register(REG_IRQ_FLAGS)?;
        if flags & IRQ_TX_DONE != 0 {
            // TxDone levé → acquitter
            clear_irq_flags(lora)?;
            return Ok(true);
        }

        if start.elapsed() > timeout {
            eprintln!("WARN: TxDone timeout après {}ms — forçage standby", timeout_ms);
            force_standby(lora)?;
            clear_irq_flags(lora)?;
            return Ok(false);
        }

        // Polling léger (~500µs) pour ne pas surcharger le bus SPI
        thread::sleep(Duration::from_micros(500));
    }
}

/// Transmission bloquante complète :
///  1. Standby + acquittement des flags résiduels
///  2. Configuration du masque IRQ (TxDone uniquement)
///  3. Envoi (écriture FIFO + passage en mode TX)
///  4. Attente du flag TxDone
///
/// Le chip retourne automatiquement en Standby après TxDone.
fn transmit_blocking(
    lora: &mut Lora,
    payload: &[u8],
    timeout_ms: u64,
) -> Result<bool, lora::Error> {
    // 1. Partir d'un état propre
    force_standby(lora)?;
    clear_irq_flags(lora)?;

    // 2. N'activer que l'IRQ TxDone
    set_tx_irq_mask(lora)?;

    // 3. Écriture FIFO + lancement TX
    lora.transmit(payload)?;

    // 4. Polling jusqu'à TxDone
    wait_for_tx_done(lora, timeout_ms)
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
    log_file: Option<String>,
}

fn print_usage() {
    println!("Usage: phy_dev [OPTIONS]");
    println!();
    println!("OPTIONS:");
    println!("  --sf <7-12>         Spreading Factor                (défaut: 7)");
    println!("  --freq <Hz>         Fréquence en Hz                 (défaut: 868100000)");
    println!("  --power <0-23>      Puissance TX en dBm             (défaut: 23)");
    println!("  --payload <1-255>   Taille payload bytes            (défaut: 255)");
    println!("  --wait <ms>         Attente entre TX en ms          (défaut: 41000)");
    println!("  --nbpkt <n>         Arrêt après n paquets envoyés   (défaut: 1000)");
    println!("  --log <fichier>     Active les logs CSV             (désactivé par défaut)");
    println!("  --jammer            Mode jammer: wait=0, boucle infinie");
    println!("  --help              Affiche cette aide");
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
            other => {
                eprintln!("Option inconnue: {}", other);
                print_usage();
                std::process::exit(1);
            }
        }
        i += 1;
    }

    if config.jammer {
        config.wait_ms = 0;
    }

    config
}

// ── Point d'entrée ─────────────────────────────────────────────────────

pub fn main() -> Result<(), lora::Error> {
    let config = parse_args();
    let sf_enum = sf_from_u8(config.sf);
    let ldro = needs_ldro(config.sf);

    // ── Calcul du timeout basé sur le Time on Air ──
    let toa_ms = compute_time_on_air_ms(
        config.sf,
        BW_KHZ,
        CODING_RATE,
        PREAMBLE_LEN,
        config.payload_len,
        false, // explicit header
        true,  // CRC on
        ldro,
    );
    // Marge de sécurité : 2× le ToA théorique + 100ms
    let tx_timeout_ms = toa_ms * 2 + 100;

    // ── Init radio ──
    let mut lora = Lora::new(Configs {
        sync_word: 0x12,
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

    // ── Affichage config ──
    if config.jammer {
        println!(
            "=== MODE JAMMER ===\n\
             Config: SF{} | {:.3} MHz | {}dBm | {}B | wait=0ms | boucle infinie\n\
             ToA théorique: {}ms | Timeout TX: {}ms",
            config.sf, config.freq as f64 / 1e6, config.power,
            config.payload_len, toa_ms, tx_timeout_ms
        );
    } else {
        println!(
            "Config: SF{} | {:.3} MHz | {}dBm | {}B | wait={}ms | stop={}pkt\n\
             ToA théorique: {}ms | Timeout TX: {}ms",
            config.sf, config.freq as f64 / 1e6, config.power,
            config.payload_len, config.wait_ms, config.nb_pkt,
            toa_ms, tx_timeout_ms
        );
    }

    match &config.log_file {
        Some(f) => println!("Log: {}", f),
        None    => println!("Log: désactivé"),
    }
    println!("──────────────────");

    // ── Fichier CSV ──
    let mut file = config.log_file.as_ref().map(|path| {
        let f = OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .expect("Impossible d'ouvrir le fichier de log");
        f
    });

    if let Some(ref mut f) = file {
        if f.metadata().map(|m| m.len() == 0).unwrap_or(true) {
            writeln!(f,
                "event,timestamp,pkt_count,sf,power_dbm,freq_hz,payload_len,\
                 toa_ms,tx_duration_ms,tx_ok,payload_hex"
            ).unwrap();
        }
    }

    // ── Boucle d'émission ──
    let mut rng = rand::thread_rng();
    let mut pkt_count: u32 = 0;
    let mut tx_fail_count: u32 = 0;

    loop {
        if !config.jammer && pkt_count >= config.nb_pkt {
            println!(
                "==> {} paquets envoyés ({} échecs), arrêt.",
                config.nb_pkt, tx_fail_count
            );
            break Ok(());
        }

        let payload: Vec<u8> = (0..config.payload_len).map(|_| rng.gen()).collect();
        pkt_count += 1;

        let timestamp = Local::now().format("%Y-%m-%d %H:%M:%S%.3f").to_string();

        // ── Transmission bloquante ──
        let tx_start = Instant::now();
        let tx_ok = transmit_blocking(&mut lora, &payload, tx_timeout_ms)?;
        let tx_duration_ms = tx_start.elapsed().as_millis();

        if !tx_ok {
            tx_fail_count += 1;
        }

        println!(
            "[pkt #{:>5}] {} | TX {:>4}ms | {}",
            pkt_count, timestamp, tx_duration_ms,
            if tx_ok { "OK" } else { "TIMEOUT" }
        );

        // ── Log CSV ──
        if let Some(ref mut f) = file {
            let hex: String = payload.iter().map(|b| format!("{:02X}", b)).collect();
            writeln!(f,
                "TX,{},{},{},{},{},{},{},{},{},{}",
                timestamp, pkt_count, config.sf, config.power,
                config.freq, config.payload_len, toa_ms,
                tx_duration_ms, if tx_ok { 1 } else { 0 }, hex
            ).unwrap();
            f.flush().unwrap();
        }

        // ── Délai inter-paquet (APRÈS confirmation TxDone) ──
        if config.wait_ms > 0 {
            thread::sleep(Duration::from_millis(config.wait_ms));
        }
    }
}
