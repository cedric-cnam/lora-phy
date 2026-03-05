# CLUES — Fork modifié

Fork de [MMw-Unibo/CLUES](https://github.com/MMw-Unibo/CLUES) — Simulateur de couche physique LoRaWAN.

## Modifications apportées

Ce fork ajoute les fonctionnalités suivantes par rapport au dépôt original :

- **Mode Jammer (`--jammer`)** : permet de simuler un brouilleur radio dans l'environnement LoRa.
- **Log optionnel (`--log`)** : active ou désactive l'écriture de logs de simulation via un paramètre dédié.
- **Restauration du paramètre `--nbpkt`** : rétablit la possibilité de définir le nombre de paquets à simuler.

## Prérequis

- [Rust](https://www.rust-lang.org/tools/install) (édition 2021 ou supérieure)
- Target de cross-compilation installée :
  ```bash
  rustup target add aarch64-unknown-linux-gnu
```
- Un Raspberry Pi accessible en SSH

## Cross-compilation et déploiement

La compilation se fait sur PC en ciblant l'architecture ARM64 du Raspberry Pi :

```bash
cargo build --release --target aarch64-unknown-linux-gnu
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

| Option       | Description                               |
|--------------|-------------------------------------------|
| `--jammer`   | Active le mode brouilleur                 |
| `--log`      | Active la journalisation de la simulation |
| `--nbpkt N`  | Définit le nombre de paquets à simuler    |

## Auteur des modifications

Olivier — [olivier.maire2.auditeur@lecnam.net](mailto:olivier.maire2.auditeur@lecnam.net)

## Licence

Voir la licence du projet original : [MMw-Unibo/CLUES](https://github.com/MMw-Unibo/CLUES)

