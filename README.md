# athena_hvac

ESP32-C6 climate controller for Athena, a 1985 Mercedes 300TD (W123)
restomod. It replaces the factory climate control and takes its commands from
the overhead panel (OVHD node) over the Athena CAN bus.

## Layout

The Cargo workspace is in `athena_hvac/`:

| Path | What it is |
| --- | --- |
| `athena_hvac/src/` | Firmware: drivers (sensors, blower, compressor, heater valve, flap servos, CAN) and `main` |
| `athena_hvac/athena_hvac_logic/` | Hardware-free logic: control state, HVAC_CMD mapping, command staleness, CAN message encode/decode, filters. Builds and tests on a PC |
| `athena_hvac/tests/` | On-target tests (`embedded-test`) |

## Build and flash

Needs the Rust toolchain from `rust-toolchain.toml` and `probe-rs`, with the
board on USB:

```sh
cd athena_hvac
cargo build --release
cargo run --release   # flash and stream defmt logs
```

## Host tests

The control logic and message handling are tested on the PC. The workspace
defaults to the ESP32 target, so the host target has to be named:

```sh
cd athena_hvac
cargo test -p athena_hvac_logic --target x86_64-unknown-linux-gnu
```

On macOS use `aarch64-apple-darwin` (Apple silicon) or `x86_64-apple-darwin`
instead; `rustc -vV` prints your host target on the `host:` line.

## On-target tests

With a board attached:

```sh
cd athena_hvac
cargo test
```

## CAN interface

Classic CAN 2.0B, 500 kbit/s, 11-bit IDs. TWAI TX on GPIO6, RX on GPIO7, through
a 3.3 V transceiver (SN65HVD230 or TJA1051T/3). The module is a mid-bus drop and
has no 120 Ω termination.

| ID | Direction | Rate | Contents |
| --- | --- | --- | --- |
| 0x400 HVAC_CMD | from OVHD | 100 ms and on change | Set temperature, OFF/AUTO/A/C/RECIRC/DEFROST/UPPER/LOWER, FAN |
| 0x401 HVAC_STATUS | sent | 200 ms | What was actually applied, compressor running, aux fan request, faults |
| 0x707 HEARTBEAT | sent | 100 ms | Node id, uptime, power state, last reset reason, firmware version, fault count |

Byte layouts are in `athena_hvac_logic/src/can_msgs.rs`. They are a stand-in
until the shared `athena-can` crate is available.
