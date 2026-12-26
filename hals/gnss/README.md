# BCM47511A0 Open-Source GNSS HAL

## Receiver

The N8000's UART1, power enable, reset and 26 MHz TCXO reference clock are handled
by the mainline BCM47511 kernel driver (`/dev/gnss0`).

This HAL drives the BCM47511A0 (`ASIC 0x2016f1f1`) completely blob-free:
- **MEIF -> ECPU transition (`Meif.{h,cpp}`)**: Identifies `BROADCOM / 47511A0`
  in ROM boot mode and sends pure hardware-configuration TLVs (zero executable
  code) via MEIF type `0x0010` to switch the ROM directly into ECPU mode.
- **ECPU framing (`Ecpu.{h,cpp}`)**: CRC-8 (`0x4d`) encoder/decoder with per-bucket
  sequence tracking (`0x38`/`0x3e -> 0`, else `ch & 0x1f`).
- **Baseband & 18-channel acquisition/tracking (`Receiver.{h,cpp}`)**: Configures
  the 26 MHz TCXO RF PLL/NCO (`f_s = 79.431 MHz`, `f_IF = 13.200 MHz`), 8 GPS
  correlator profiles, 1 Hz heartbeat, external LNA, parallel Doppler-binning
  acquisition (`cmd 0x04` / `0x03`), and hardware DLL/FLL/PLL tracking (`cmd 0x0b`,
  low-level correlator arm, `cmd 0x0c`, `cmd 0x1d` trigger -> `0x210e` tracking
  reports with `HsClk`, carrier phase, Doppler, and 50 bps `PBT` nav bits).
- **LNAV subframe assembly (`LnavAssembler.{h,cpp}`)**: IS-GPS-200N Hamming (32,26)
  parity verification (normal and 180-degree inverted polarity) and TOW tracking.
- **Host navigation solver (`navigation/`)**: Apache-2.0 `libn80xx_gps_position`
  broadcast ephemeris decoding, ionosphere/troposphere corrections, and WGS84
  least-squares positioning fed by live receiver pseudoranges.

Closing `/dev/gnss0` on `stop()` returns the BCM47511A0 to runtime suspend.
