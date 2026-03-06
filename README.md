# LoRa PHY device and libraries for the Raspberry Pi Dragino HAT

This directory provides the base library to program simple LoRa devices using a Raspberry Pi 3B+ and the Dragino HAT v1.4.

## Prerequisites

In order to build the firmware you need to install the Rust programming language (see [Rust install](https://www.rust-lang.org/tools/install)) and Docker. Mind that Rust implicitly expects a linker to be installed on your system.

After installing Rust, run `cargo install cross --git https://github.com/cross-rs/cross` to enable cross compilation.

You can skip the `cross` and Docker setup steps if you are installing Rust on a Raspberry Pi for direct compilation.

## LoRa proof of concept

If you have two [Raspberry Pi 3B](https://en.wikipedia.org/wiki/Raspberry_Pi) with [Dragino LoRa GPS HAT v1.4](https://www.dragino.com/downloads/downloads/LoRa-GPS-HAT/LoRa_GPS_HAT_UserManual_v1.0.pdf) modules, we also provide code for a physical proof of concept. Install Raspberry Pi OS (tested on [this version]((https://downloads.raspberrypi.com/raspios_lite_arm64/images/raspios_lite_arm64-2023-10-10/))) and make sure the SPI interface is enabled with `sudo raspi-config`.

You can either clone this repo and install rust on the Raspberry Pis (as above, minus the installation of `cross` and Docker) to automatically build & run for their architecture, or you can [cross compile](https://github.com/cross-rs/cross) the binaries with

```bash
cross build  --target aarch64-unknown-linux-gnu --release
```

and transfer them over via ssh with `scp` or using an USB drive. When cross-compiling, the output binaries can be found under `target/aarch64-unknown-linux-gnu/release/`. As an example, we provide a `phy_dev` binary to send LoRa transmissions emulating multiple end-devices. Transfer the binary on the first Raspberry Pi and run it with `./phy_dev`.
