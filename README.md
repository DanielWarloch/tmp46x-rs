# `tmp468`

[![Crate][crate-image]][crate-link]
[![Docs][docs-image]][docs-link]
![Apache 2.0 OR MIT licensed][license-image]

Platform-agnostic, `no_std` Rust driver for the Texas Instruments
[**TMP468**][product-page] — a 9-channel (1 local + 8 remote), high-accuracy
temperature sensor with a two-wire (I2C/SMBus) interface. Built on the
[`embedded-hal`] / [`embedded-hal-async`] I2C traits.

Both a blocking (`TMP468`) and an async (`AsyncTMP468`) driver are generated
from the same source via cargo features, so the same code serves bare-metal and
async runtimes alike.

## Features

- **Temperature** — read the local channel, any single remote channel, or all
  nine channels in one auto-incrementing block read. Values are decoded from the
  13-bit, 0.0625 °C/LSB two's-complement format.
- **Per-channel calibration** — η-factor (ideality) correction using the
  datasheet's exact reciprocal relationship, and a programmable temperature
  offset (±128 °C), for each of the eight remote channels.
- **Status & control** — THERM / THERM2 over-limit status, configuration/limit
  register lock, software reset, and manufacturer/device-ID identification.

Register addresses and data formats follow the TMP468 datasheet (TI SBOS762B),
vendored under [`docs/`](docs/TMP468-datasheet-SBOS762B.pdf).

## Usage

```rust
use tmp468::{TMP468, DEFAULT_ADDRESS};

// `i2c` is any `embedded-hal` 1.0 I2C bus. `new` uses DEFAULT_ADDRESS (0x48);
// use `TMP468::with_address(i2c, addr)` for an ADD-pin-strapped address.
let mut sensor = TMP468::new(i2c)?;
sensor.check_id()?; // optional: verify a TMP468 is present (reads manufacturer ID)

let local = sensor.local_temp()?; // local sensor        [°C]
let ch3 = sensor.remote_temp(3)?; // remote channel 3    [°C]
let all = sensor.all_temps()?; // [local, remote1..=8] [°C]

// Calibrate remote channel 1
sensor.set_n_factor(1, 1.0067)?; // ideality factor for the remote diode
sensor.set_temp_offset(1, -2.5)?; // -2.5 °C system offset
```

With the `async` feature, use `AsyncTMP468` and `.await` each call:

```rust
use tmp468::{AsyncTMP468, DEFAULT_ADDRESS};

let mut sensor = AsyncTMP468::new(i2c).await?;
let all = sensor.all_temps().await?;
```

## Cargo features

| Feature    | Default | Description                                             |
|------------|:-------:|---------------------------------------------------------|
| `sync`     |   yes   | Blocking driver `TMP468` over `embedded-hal`.           |
| `async`    |    no   | Async driver `AsyncTMP468` over `embedded-hal-async`.   |
| `defmt-03` |    no   | Derive `defmt::Format` and log via `defmt` 0.3.         |
| `log`      |    no   | Log via the `log` crate.                                |

At least one of `sync` / `async` must be enabled.

## Resources

- [TMP468 product page][product-page]
- [TMP468 datasheet (TI SBOS762B)][datasheet] — also vendored under
  [`docs/`](docs/TMP468-datasheet-SBOS762B.pdf)

## License

Dual licensed under your choice of either of:

 - Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
   http://www.apache.org/licenses/LICENSE-2.0)
 - MIT license ([LICENSE-MIT](LICENSE-MIT) or
   http://opensource.org/licenses/MIT)

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.

[crate-image]: https://img.shields.io/crates/v/tmp468.svg
[crate-link]: https://crates.io/crates/tmp468
[docs-image]: https://docs.rs/tmp468/badge.svg
[docs-link]: https://docs.rs/tmp468/
[license-image]: https://img.shields.io/badge/license-Apache2.0%2FMIT-blue.svg
[product-page]: https://www.ti.com/product/TMP468
[datasheet]: https://www.ti.com/lit/ds/symlink/tmp468.pdf
[`embedded-hal`]: https://github.com/rust-embedded/embedded-hal
[`embedded-hal-async`]: https://github.com/rust-embedded/embedded-hal
