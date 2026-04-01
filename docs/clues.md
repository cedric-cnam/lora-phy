# Registers touched by CLUES's phy_dev

```text
- init:
    - reset
    - read RegVersion: check value
    - op_mode: sleep(000)
        - read RegOpMode, set mode, write RegOpMode
    - write RegSyncWord: LORAWAN_SYNC_WORD(0x34)
    - write RegFrf: freq(input)
    - write RegModemConfig1: bw(125kHz), cr(4/5), implicit_header(false)
    - write RegModemConfig2: sf(input), tx_continuous(false), rx_crc(false), symb_timout_nb(0)
    - write RegModemConfig3: lrdo(SF11/12), agc_auto(true)
    - write RegSymbTimeoutLsb: SF10/11/12 -> 5, 8 otherwise
    - write RegMaxPayloadLength: 255 // only meaningful for gfsk?
    - write RegHopPeriod -> 0
    - write RegLna: G1, boost_hf(true)
    - write RegOpMode: long_range(true), shared(false), low_freq(true), sleep(000)
    - op_mode standby(001)
- transmit:
    - config_pa_ramp_time: US50
        - read RegPaRamp, set time, write RegPaRamp
    - config_power: config(input)
        - write RegPaConfig: boost(true), max(0), power(input-2, max=17, min=2)
    - write RegDioMapping1: Dio0(TxDone(01)), Dio2(Nop(11)), Dio3(Nop(11)), Dio4(CadDone(00))
    - write RegIrqFlags: 0xFF
    - write RegIrqFlagsMask: !TxDone
    - write RegFifoTxBaseAddr: 0
    - write RegFifoAddrPtr: 0
    - write RegPayloadLength: len(input)
    - fifo_write: payload
    - op_mode: tx(011)
Olivier version: after transmit
    - monitors dio0
    - write RegIrqFlags: 0xFF
- receive:
    - op_mode: rx (101)
    - on dio0 true, receive_bytes:
        - read RegIrqFlags, check and reset CRC
        - copy RegFifoRxCurrentAddr in RegFifoAddrPtr
        - read RegRxNbBytes
        - fifo_read: payload
```
