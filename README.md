# CLUES — Fork modifié

Fork de [MMw-Unibo/CLUES](https://github.com/MMw-Unibo/CLUES) — Simulateur de couche physique LoRaWAN.

## Modifications apportées

Ce fork ajoute les fonctionnalités suivantes par rapport au dépôt original :

- **Transmission bloquante (`transmit_blocking`)** : ajout dans la lib `lora` d'une méthode qui attend le signal TxDone sur DIO0 avant de rendre la main, garantissant qu'un paquet est entièrement émis avant d'envoyer le suivant.
- **Identification des paquets** : chaque payload contient un header structuré `[MAGIC 0xCAFE][DEV_ID][PKT_COUNT]` permettant de filtrer les paquets côté gateway.
- **Option `--devid`** : identifiant unique du device (0-65535) intégré dans chaque payload.
- **Mode Jammer (`--jammer`)** : envoi continu sans délai inter-paquet pour simuler un brouilleur radio.
- **Log CSV (`--log`)** : journalisation détaillée de chaque transmission avec timestamp, durée TX, statut, payload hex.
- **Sync word public (`0x34`)** : les paquets sont visibles par les gateways LoRaWAN standard.


## Architecture
```text

code/
├── lora/ # Crate Rust — driver SX1276
│ └── src/lib.rs # transmit_blocking(), TxTimeout
├── phy_dev/ # Application TX LoRa PHY (sans join LoRaWAN)
│ └── src/main.rs # boucle d'envoi avec header CAFE
└── stat_python/ # Post-traitement Python
└── pdr.py # calcul PDR + filtrage par device
```

## Format du payload

Chaque paquet envoyé contient un header de 8 octets suivi de données aléatoires :
Offset : 0 1 2 3 4 5 6 7 8 ...
[CA] [FE] [00] [01] [00] [00] [00] [2A] [random...]
─MAGIC─ ─DEV_ID─ ──PKT_COUNT── ─padding─


| Champ | Taille | Description |
|-------|--------|-------------|
| MAGIC | 2 octets | Signature fixe `0xCAFE` |
| DEV_ID | 2 octets | Identifiant du device (big-endian) |
| PKT_COUNT | 4 octets | Compteur de paquet (big-endian) |
| Padding | variable | Octets aléatoires jusqu'à `--payload` |

## Prérequis

- Rust (édition 2021 ou supérieure)
- Target de cross-compilation installée :

```bash
  rustup target add aarch64-unknown-linux-gnu
```
- Un Raspberry Pi accessible en SSH

## Cross-compilation et déploiement

La compilation se fait sur PC en ciblant l'architecture ARM64 du Raspberry Pi :

```bash
cross build --release --target aarch64-unknown-linux-gnu
```

Le binaire généré se trouve dans :

```
target/aarch64-unknown-linux-gnu/release/phy_dev
```

Transfert vers le Raspberry Pi via `scp` :

```bash
scp target/aarch64-unknown-linux-gnu/release/phy_dev utilisateur@IP_DU_PI:/chemin/destination/
```

## Exécution sur le Raspberry Pi

```bash
ssh utilisateur@IP_DU_PI
cd /chemin/destination/
./phy_dev [OPTIONS]
```

## Options disponibles

```text
┌──────────────────┬────────────────────────────────────────┬───────────┐
│ Option           │ Description                            │ Défaut    │
├──────────────────┼────────────────────────────────────────┼───────────┤
│ --sf <7-12>      │ Spreading Factor                       │ 7         │
│ --freq <Hz>      │ Fréquence en Hz                        │ 868100000 │
│ --power <2-17>   │ Puissance TX en dBm                    │ 14        │
│ --payload <1-255>│ Taille du payload en octets             │ 12        │
│ --wait <ms>      │ Délai entre chaque paquet en ms         │ 41000     │
│ --nbpkt <n>      │ Nombre de paquets à envoyer             │ 1000      │
│ --devid <0-65535>│ Identifiant du device                   │ 1         │
│ --log <fichier>  │ Active les logs CSV                     │ désactivé │
│ --jammer         │ Mode jammer (wait=0, boucle infinie)    │ désactivé │
└──────────────────┴────────────────────────────────────────┴───────────┘
```
## Exemples

```text
# Envoi standard : 100 paquets, SF7, 868.1 MHz
./phy_dev --nbpkt 100

# Test avec log CSV et device ID personnalisé
./phy_dev --sf 9 --nbpkt 500 --devid 2 --log test_sf9.csv

# Mode jammer
./phy_dev --jammer --sf 7 --power 17
```


## Auteur des modifications

Oliver791

## Licence

Voir la licence du projet original : [MMw-Unibo/CLUES](https://github.com/MMw-Unibo/CLUES)

