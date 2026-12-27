//! A platform-agnostic Rust driver for the Texas Instruments **TMP468**
//! 9-channel (1 local + 8 remote), high-accuracy temperature sensor, built on
//! the [`embedded-hal`](https://github.com/rust-embedded/embedded-hal) I2C
//! traits.
//!
//! The device is accessed over I2C/SMBus using 16-bit big-endian registers.
//! Temperatures use a 13-bit, 0.0625 °C/LSB two's-complement format (the value
//! sits in bits 15:3). Per-remote-channel η-factor and offset corrections are
//! supported.
//!
//! Both a blocking [`TMP468`] and an async [`AsyncTMP468`] driver are generated
//! from the same source via the `sync` / `async` cargo features.

#![no_std]
pub(crate) mod fmt;

mod error;
pub use error::{Error, Result};

/// Compiles the examples of the README.
#[cfg(all(doctest, feature = "sync", feature = "async"))]
#[doc = include_str!("../README.md")]
struct ReadmeExamples;

#[cfg(not(any(feature = "sync", feature = "async")))]
compile_error!("You should probably choose at least one of `sync` and `async` features.");

#[cfg(feature = "sync")]
use embedded_hal::i2c::ErrorType;
#[cfg(feature = "sync")]
use embedded_hal::i2c::I2c;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::ErrorType as AsyncErrorType;
#[cfg(feature = "async")]
use embedded_hal_async::i2c::I2c as AsyncI2c;

/// Default 7-bit I2C address (`ADD` pin tied to GND).
pub const DEFAULT_ADDRESS: u8 = TMP468Address::Gnd as u8;

/// Manufacturer ID returned by register `0xFE` (revision-independent).
pub const MANUFACTURER_ID: u16 = 0x5449;
/// Device ID returned by register `0xFF` of the first release. The high byte is the
/// silicon revision, so only the low byte (`0x68`) identifies the part. The
/// four-channel TMP464 has the same low byte and reads `0x1468`.
pub const DEVICE_ID: u16 = 0x0468;

/// Selectable 7-bit I2C addresses, chosen by the `ADD` pin connection
/// (datasheet Table 2).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
#[repr(u8)]
pub enum TMP468Address {
    /// `ADD` pin connected to GND.
    #[default]
    Gnd = 0x48,
    /// `ADD` pin connected to V+.
    VPlus = 0x49,
    /// `ADD` pin connected to SDA.
    Sda = 0x4A,
    /// `ADD` pin connected to SCL.
    Scl = 0x4B,
}

impl From<TMP468Address> for u8 {
    fn from(addr: TMP468Address) -> u8 {
        addr as u8
    }
}

/// Number of temperature channels: 1 local + 8 remote.
pub const CHANNEL_COUNT: usize = 9;

/// Temperature LSB weight in degrees Celsius (13-bit format, bits 15:3).
const TEMP_LSB_C: f32 = 0.0625;

/// Step of the THERM limit registers in degrees Celsius: they hold only bits
/// 15:6 of the temperature format (datasheet section 7.6.1.11).
const LIMIT_STEP_C: f32 = 0.5;

/// Registers of the TMP468 sensor (complete pointer map from the datasheet).
///
/// Not every entry is referenced by the driver; the full map is kept for
/// reference and future use.
#[cfg(any(feature = "async", feature = "sync"))]
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Register {
    LocalTemp = 0x00,
    RemoteTemp1 = 0x01,
    RemoteTemp2 = 0x02,
    RemoteTemp3 = 0x03,
    RemoteTemp4 = 0x04,
    RemoteTemp5 = 0x05,
    RemoteTemp6 = 0x06,
    RemoteTemp7 = 0x07,
    RemoteTemp8 = 0x08,
    SoftwareReset = 0x20,
    Therm1Status = 0x21,
    Therm2Status = 0x22,
    RemoteChannelOpenStatus = 0x23,
    Configuration = 0x30,
    ThermHysteresis = 0x38,
    LocalTempLimit1 = 0x39,
    LocalTempLimit2 = 0x3A,
    // Per remote channel the block is 8 registers wide:
    // offset, n-factor, THERM limit, THERM2 limit (channel N at base + (N-1)*8).
    RemoteTemp1Offset = 0x40,
    RemoteTemp1NFactor = 0x41,
    RemoteTemp1Limit1 = 0x42,
    RemoteTemp1Limit2 = 0x43,
    RemoteTemp2Offset = 0x48,
    RemoteTemp2NFactor = 0x49,
    RemoteTemp2Limit1 = 0x4A,
    RemoteTemp2Limit2 = 0x4B,
    RemoteTemp3Offset = 0x50,
    RemoteTemp3NFactor = 0x51,
    RemoteTemp3Limit1 = 0x52,
    RemoteTemp3Limit2 = 0x53,
    RemoteTemp4Offset = 0x58,
    RemoteTemp4NFactor = 0x59,
    RemoteTemp4Limit1 = 0x5A,
    RemoteTemp4Limit2 = 0x5B,
    RemoteTemp5Offset = 0x60,
    RemoteTemp5NFactor = 0x61,
    RemoteTemp5Limit1 = 0x62,
    RemoteTemp5Limit2 = 0x63,
    RemoteTemp6Offset = 0x68,
    RemoteTemp6NFactor = 0x69,
    RemoteTemp6Limit1 = 0x6A,
    RemoteTemp6Limit2 = 0x6B,
    RemoteTemp7Offset = 0x70,
    RemoteTemp7NFactor = 0x71,
    RemoteTemp7Limit1 = 0x72,
    RemoteTemp7Limit2 = 0x73,
    RemoteTemp8Offset = 0x78,
    RemoteTemp8NFactor = 0x79,
    RemoteTemp8Limit1 = 0x7A,
    RemoteTemp8Limit2 = 0x7B,
    LocalTempBlockRead = 0x80,
    Lock = 0xC4,
    ManufacturerId = 0xFE,
    DeviceId = 0xFF,
}

#[cfg(any(feature = "async", feature = "sync"))]
impl From<Register> for u8 {
    fn from(r: Register) -> u8 {
        r as u8
    }
}

// η-factor correction (datasheet §7.6.1.8, Equations 2 and 3). The register
// holds NADJUST, an 8-bit two's-complement value in bits 15:8, related to the
// effective ideality factor by `η = (η0 * 2088) / (2088 + NADJUST)` where the
// power-on η0 is 1.008. This is a reciprocal relationship, not linear.
const ETA_POR: f32 = 1.008;
const ETA_DEN: f32 = 2088.0;
const ETA_NUM: f32 = ETA_POR * ETA_DEN; // 2104.704

/// Convert an effective ideality factor (η) into the signed `NADJUST` value for
/// the η-Factor Correction register (bits 15:8). The result is clamped to the
/// representable range −128..=127 (η ≈ 1.0738..=0.9502); NaN gives 0, no
/// correction. [`TMP468::set_n_factor`] refuses such values instead.
pub fn eta_to_register_value(eta: f32) -> i8 {
    if eta <= 0.0 {
        return i8::MAX;
    }
    let nadjust = libm::roundf(ETA_NUM / eta - ETA_DEN);
    nadjust.clamp(i8::MIN as f32, i8::MAX as f32) as i8
}

/// The `NADJUST` value for `eta`, or `None` when the register cannot hold it.
#[cfg(any(feature = "async", feature = "sync"))]
fn checked_nadjust(eta: f32) -> Option<i8> {
    let nadjust = libm::roundf(ETA_NUM / eta - ETA_DEN);
    // The first test also refuses NaN; a zero or negative factor cannot pass it.
    (i8::MIN as f32..=i8::MAX as f32)
        .contains(&nadjust)
        .then_some(nadjust as i8)
}

/// Convert a signed `NADJUST` register value (bits 15:8 of the η-Factor
/// Correction register) into the effective ideality factor η.
pub fn register_value_to_eta(register_value: i8) -> f32 {
    ETA_NUM / (ETA_DEN + register_value as f32)
}

/// Per-comparator THERM status (one set of flags for THERM, one for THERM2).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct Status {
    pub therm1_status: ThermStatus,
    pub therm2_status: ThermStatus,
}

/// Decoded THERM/THERM2 status register: which channels exceed their limit.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[cfg_attr(feature = "defmt-03", derive(defmt::Format))]
pub struct ThermStatus {
    pub local_temp_exceeded: bool,
    pub remote_temp1_exceeded: bool,
    pub remote_temp2_exceeded: bool,
    pub remote_temp3_exceeded: bool,
    pub remote_temp4_exceeded: bool,
    pub remote_temp5_exceeded: bool,
    pub remote_temp6_exceeded: bool,
    pub remote_temp7_exceeded: bool,
    pub remote_temp8_exceeded: bool,
}

impl From<u16> for ThermStatus {
    // Bit 7 = local (LTH), bits 8..=15 = remote 1..=8 (datasheet Tables 5/6).
    fn from(s: u16) -> Self {
        Self {
            local_temp_exceeded: (s & (1 << 7)) != 0,
            remote_temp1_exceeded: (s & (1 << 8)) != 0,
            remote_temp2_exceeded: (s & (1 << 9)) != 0,
            remote_temp3_exceeded: (s & (1 << 10)) != 0,
            remote_temp4_exceeded: (s & (1 << 11)) != 0,
            remote_temp5_exceeded: (s & (1 << 12)) != 0,
            remote_temp6_exceeded: (s & (1 << 13)) != 0,
            remote_temp7_exceeded: (s & (1 << 14)) != 0,
            remote_temp8_exceeded: (s & (1 << 15)) != 0,
        }
    }
}

/// Bits that always report 0, by register format (datasheet Table 3).
#[cfg(any(feature = "async", feature = "sync"))]
mod reserved {
    pub const TEMPERATURE: u16 = 0x0007;
    pub const LIMIT: u16 = 0x003F;
    pub const N_FACTOR: u16 = 0x00FF;
    pub const THERM_STATUS: u16 = 0x007F;
    pub const OPEN_STATUS: u16 = 0x00FF;
}

/// Decode a raw 16-bit temperature/offset register value into degrees Celsius.
///
/// The 13-bit signed value occupies bits 15:3, with 0.0625 °C per LSB.
fn raw_to_celsius(raw: u16) -> f32 {
    ((raw as i16) >> 3) as f32 * TEMP_LSB_C
}

/// A TMP468 sensor on the I2C bus `I`.
///
/// Construct with [`TMP468::new`] (default address) or
/// [`TMP468::with_address`]. The device is contacted lazily on the first
/// read/write; call [`TMP468::check_id`] to verify the part is present.
#[maybe_async_cfg::maybe(
    sync(feature = "sync", self = "TMP468"),
    async(feature = "async", keep_self)
)]
pub struct AsyncTMP468<I> {
    i2c: I,
    address: u8,
}

#[maybe_async_cfg::maybe(
    sync(
        feature = "sync",
        self = "TMP468",
        idents(AsyncI2c(sync = "I2c"), AsyncErrorType(sync = "ErrorType"))
    ),
    async(feature = "async", keep_self)
)]
impl<I: AsyncI2c + AsyncErrorType> AsyncTMP468<I> {
    /// Create a driver using [`DEFAULT_ADDRESS`].
    pub async fn new(i2c: I) -> Result<Self, I::Error> {
        Self::with_address(i2c, DEFAULT_ADDRESS).await
    }

    /// Create a driver bound to an explicit 7-bit I2C `address`.
    pub async fn with_address(i2c: I, address: u8) -> Result<Self, I::Error> {
        trace!("new @0x{:x}", address);
        Ok(Self { i2c, address })
    }

    /// Read the manufacturer ID register (`0xFE`); a TMP468 returns
    /// [`MANUFACTURER_ID`] (`0x5449`).
    pub async fn manufacturer_id(&mut self) -> Result<u16, I::Error> {
        self.read_reg(Register::ManufacturerId).await
    }

    /// Read the device ID register (`0xFF`). The high byte is the silicon
    /// revision, the low byte identifies the part (see [`DEVICE_ID`]).
    pub async fn device_id(&mut self) -> Result<u16, I::Error> {
        self.read_reg(Register::DeviceId).await
    }

    /// Verify that the device on the bus is a TMP468 of any revision, by its
    /// manufacturer ID and the low byte of its device ID.
    ///
    /// Returns [`Error::InvalidID`] if either does not match. A TMP464 passes too; read
    /// [`device_id`](Self::device_id) where the two must be told apart.
    pub async fn check_id(&mut self) -> Result<(), I::Error> {
        trace!("check_id");
        if self.manufacturer_id().await? != MANUFACTURER_ID
            || self.device_id().await? & 0x00FF != DEVICE_ID & 0x00FF
        {
            return Err(Error::InvalidID);
        }
        Ok(())
    }

    /// Read the current THERM and THERM2 status (which channels are over limit).
    pub async fn status(&mut self) -> Result<Status, I::Error> {
        trace!("status");
        let t1 = self
            .read_checked(Register::Therm1Status, reserved::THERM_STATUS)
            .await?;
        let t2 = self
            .read_checked(Register::Therm2Status, reserved::THERM_STATUS)
            .await?;
        debug!("status: Therm1=0x{:04x}, Therm2=0x{:04x}", t1, t2);
        Ok(Status {
            therm1_status: ThermStatus::from(t1),
            therm2_status: ThermStatus::from(t2),
        })
    }

    /// Which remote channels have an open circuit: bit 0 = channel 1 ... bit 7 =
    /// channel 8. The temperature of an open channel is meaningless.
    pub async fn open_channels(&mut self) -> Result<u8, I::Error> {
        let raw = self
            .read_checked(Register::RemoteChannelOpenStatus, reserved::OPEN_STATUS)
            .await?;
        Ok((raw >> 8) as u8)
    }

    /// Read the local (channel 0) temperature in degrees Celsius.
    pub async fn local_temp(&mut self) -> Result<f32, I::Error> {
        trace!("local_temp");
        let raw = self
            .read_checked(Register::LocalTemp, reserved::TEMPERATURE)
            .await?;
        Ok(raw_to_celsius(raw))
    }

    /// Read a single channel's temperature in degrees Celsius.
    ///
    /// `channel` is 0..=8, where 0 is the local sensor and 1..=8 are the remote
    /// channels (the channel number is also the register pointer).
    pub async fn remote_temp(&mut self, channel: u8) -> Result<f32, I::Error> {
        trace!("remote_temp");
        if channel > 8 {
            return Err(Error::InvalidValue);
        }
        let raw = self.read_checked(channel, reserved::TEMPERATURE).await?;
        Ok(raw_to_celsius(raw))
    }

    /// Read all nine temperatures (local + 8 remote) in a single block read.
    ///
    /// Index 0 is the local sensor, indices 1..=8 the remote channels. If one word of
    /// the block is not a reading, the whole block is [`Error::InvalidValue`].
    ///
    /// A channel reads exactly 0 °C until its first conversion after power-up is
    /// complete, and −256 °C when its diode is shorted. For an open one see
    /// [`open_channels`](Self::open_channels).
    pub async fn all_temps(&mut self) -> Result<[f32; CHANNEL_COUNT], I::Error> {
        trace!("all_temps");
        let mut raw = [0u8; CHANNEL_COUNT * 2];
        self.i2c
            .write_read(
                self.address,
                &[Register::LocalTempBlockRead as u8],
                &mut raw,
            )
            .await
            .map_err(Error::I2c)?;
        debug!("all_temps raw: {:?}", raw);
        let mut temps = [0.0; CHANNEL_COUNT];
        for (out, word) in temps.iter_mut().zip(raw.chunks_exact(2)) {
            let raw = u16::from_be_bytes([word[0], word[1]]);
            if raw & reserved::TEMPERATURE != 0 {
                return Err(Error::InvalidValue);
            }
            *out = raw_to_celsius(raw);
        }
        Ok(temps)
    }

    /// Set the η-factor (ideality) correction for a remote channel (1..=8).
    ///
    /// The register holds about 0.9502..=1.0738; a factor outside of that is
    /// refused with [`Error::InvalidValue`] and nothing is written.
    pub async fn set_n_factor(&mut self, channel: u8, factor: f32) -> Result<(), I::Error> {
        trace!("set_n_factor ch={} factor={}", channel, factor);
        let reg = remote_block_reg(channel, RemoteBlock::NFactor)?;
        // NADJUST is an 8-bit two's-complement value in bits 15:8.
        let nadjust = checked_nadjust(factor).ok_or(Error::InvalidValue)?;
        let value = (nadjust as u8 as u16) << 8;
        self.write_reg(reg, value).await
    }

    /// Read the η-factor (ideality) correction for a remote channel (1..=8).
    pub async fn read_n_factor(&mut self, channel: u8) -> Result<f32, I::Error> {
        trace!("read_n_factor ch={}", channel);
        let reg = remote_block_reg(channel, RemoteBlock::NFactor)?;
        let raw = self.read_checked(reg, reserved::N_FACTOR).await?;
        Ok(register_value_to_eta((raw >> 8) as i8))
    }

    /// Set the temperature offset, in degrees Celsius, applied to a remote
    /// channel (1..=8). Range is −128.0..=+127.9375 °C (0.0625 °C/LSB).
    pub async fn set_temp_offset(&mut self, channel: u8, offset_c: f32) -> Result<(), I::Error> {
        trace!("set_temp_offset ch={} offset={}", channel, offset_c);
        let reg = remote_block_reg(channel, RemoteBlock::Offset)?;
        if !(-128.0..=127.9375).contains(&offset_c) {
            error!("offset {} out of range", offset_c);
            return Err(Error::InvalidValue);
        }
        // 13-bit value in bits 15:3, 0.0625 °C/LSB, two's complement.
        let raw = libm::roundf(offset_c / TEMP_LSB_C) as i16;
        let value = (raw << 3) as u16;
        self.write_reg(reg, value).await
    }

    /// Read the temperature offset of a remote channel (1..=8), in °C.
    pub async fn read_temp_offset(&mut self, channel: u8) -> Result<f32, I::Error> {
        trace!("read_temp_offset ch={}", channel);
        let reg = remote_block_reg(channel, RemoteBlock::Offset)?;
        let raw = self.read_checked(reg, reserved::TEMPERATURE).await?;
        Ok(raw_to_celsius(raw))
    }

    /// Set a remote channel's over-temperature **THERM limit**, in °C. `which` selects
    /// the THERM output: `1` → THERM1 (Limit1), `2` → THERM2 (Limit2). The matching
    /// THERM pin asserts while the channel's (offset-corrected) temperature exceeds the
    /// limit — the hardware path used to drive an over-temperature shutdown independent
    /// of the host. Channels are `1..=8`; the limit is compared after `set_temp_offset`.
    ///
    /// The registers have 0.5 °C steps; the limit is rounded **down** to one, never up.
    /// The range is −128.0..=+127.9375 °C, so the value that switches the comparison off
    /// (255.5 °C, the power-on default) cannot be written by accident.
    ///
    /// The limit registers power up locked, and a locked device refuses the write (it does
    /// not acknowledge the data, which most buses report as an error): call
    /// [`set_lock(false)`](Self::set_lock) first, and read a limit that protects hardware
    /// back with [`read_remote_limit`](Self::read_remote_limit).
    pub async fn set_remote_limit(
        &mut self,
        channel: u8,
        which: u8,
        limit_c: f32,
    ) -> Result<(), I::Error> {
        trace!(
            "set_remote_limit ch={} which={} limit={}",
            channel,
            which,
            limit_c
        );
        let block = match which {
            1 => RemoteBlock::Limit1,
            2 => RemoteBlock::Limit2,
            _ => return Err(Error::InvalidValue),
        };
        let reg = remote_block_reg(channel, block)?;
        if !(-128.0..=127.9375).contains(&limit_c) {
            error!("limit {} out of range", limit_c);
            return Err(Error::InvalidValue);
        }
        // Whole 0.5 °C steps in bits 15:6, two's complement.
        let steps = libm::floorf(limit_c / LIMIT_STEP_C) as i16;
        let value = (steps << 6) as u16;
        self.write_reg(reg, value).await
    }

    /// Read a remote channel's THERM limit (1..=8, `which` 1|2), in °C.
    pub async fn read_remote_limit(&mut self, channel: u8, which: u8) -> Result<f32, I::Error> {
        trace!("read_remote_limit ch={} which={}", channel, which);
        let block = match which {
            1 => RemoteBlock::Limit1,
            2 => RemoteBlock::Limit2,
            _ => return Err(Error::InvalidValue),
        };
        let reg = remote_block_reg(channel, block)?;
        let raw = self.read_checked(reg, reserved::LIMIT).await?;
        Ok(raw_to_celsius(raw))
    }

    /// Lock or unlock the configuration, limit, offset and η-factor registers (datasheet
    /// §7.6.1.13). The device powers up locked.
    pub async fn set_lock(&mut self, locked: bool) -> Result<(), I::Error> {
        let value = if locked { 0x5CA6 } else { 0xEB19 };
        self.write_reg(Register::Lock, value).await
    }

    /// Returns `true` if the configuration/limit registers are locked.
    pub async fn read_lock(&mut self) -> Result<bool, I::Error> {
        match self.read_reg(Register::Lock).await? {
            0x8000 => Ok(true),
            0x0000 => Ok(false),
            _ => Err(Error::InvalidValue),
        }
    }

    /// Trigger a software reset (sets the RST bit of the Software Reset
    /// register). Ignored while the device is in lock mode.
    pub async fn software_reset(&mut self) -> Result<(), I::Error> {
        self.write_reg(Register::SoftwareReset, 0x8000).await
    }

    /// Read a register whose bits in `reserved` always report 0.
    ///
    /// A 1 in one of them means that the device did not send the word: a bus that
    /// nobody drives reads as all ones, for example when the device loses power in
    /// the middle of a transfer.
    async fn read_checked<REG: Into<u8>>(
        &mut self,
        reg: REG,
        reserved: u16,
    ) -> Result<u16, I::Error> {
        match self.read_reg(reg).await? {
            raw if raw & reserved != 0 => Err(Error::InvalidValue),
            raw => Ok(raw),
        }
    }

    /// Read a 16-bit register (big-endian).
    async fn read_reg<REG: Into<u8>>(&mut self, reg: REG) -> Result<u16, I::Error> {
        let reg = reg.into();
        let mut buf = [0u8; 2];
        self.i2c
            .write_read(self.address, &[reg], &mut buf)
            .await
            .map_err(Error::I2c)?;
        let value = u16::from_be_bytes(buf);
        trace!("R @0x{:x}={:04x}", reg, value);
        Ok(value)
    }

    /// Write a 16-bit register (big-endian).
    async fn write_reg<REG: Into<u8>>(&mut self, reg: REG, value: u16) -> Result<(), I::Error> {
        let reg = reg.into();
        trace!("W @0x{:x}={:04x}", reg, value);
        self.i2c
            .write(self.address, &[reg, (value >> 8) as u8, value as u8])
            .await
            .map_err(Error::I2c)
    }

    /// Consume the driver and return the underlying I2C bus.
    pub fn release(self) -> I {
        self.i2c
    }
}

/// Which per-remote-channel register to address within the 8-register block.
#[cfg(any(feature = "async", feature = "sync"))]
enum RemoteBlock {
    Offset,
    NFactor,
    /// THERM1 over-temperature limit (drives the THERM1 output pin).
    Limit1,
    /// THERM2 over-temperature limit (drives the THERM2 output pin).
    Limit2,
}

/// Compute the register pointer for a remote channel's offset / n-factor.
///
/// Remote channels are 1..=8; each occupies an 8-register block starting at
/// `0x40` (offset) / `0x41` (n-factor).
#[cfg(any(feature = "async", feature = "sync"))]
fn remote_block_reg<E>(channel: u8, which: RemoteBlock) -> Result<u8, E> {
    if !(1..=8).contains(&channel) {
        return Err(Error::InvalidValue);
    }
    let base = match which {
        RemoteBlock::Offset => Register::RemoteTemp1Offset as u8,
        RemoteBlock::NFactor => Register::RemoteTemp1NFactor as u8,
        RemoteBlock::Limit1 => Register::RemoteTemp1Limit1 as u8,
        RemoteBlock::Limit2 => Register::RemoteTemp1Limit2 as u8,
    };
    Ok(base + (channel - 1) * 8)
}

#[cfg(all(test, feature = "sync"))]
mod test {
    extern crate std;

    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};
    use std::vec;

    const ADDR: u8 = DEFAULT_ADDRESS;

    #[track_caller]
    fn approx(actual: f32, expected: f32) {
        assert!(
            (actual - expected).abs() < 1e-3,
            "expected ~{expected}, got {actual}"
        );
    }

    #[test]
    fn temp_decode_matches_datasheet_table1() {
        // (raw register, °C) pairs from Table 1.
        approx(raw_to_celsius(0x0000), 0.0);
        approx(raw_to_celsius(0x0008), 0.0625);
        approx(raw_to_celsius(0x0010), 0.125);
        approx(raw_to_celsius(0xFFF8), -0.0625);
        approx(raw_to_celsius(0xE000), -64.0);
    }

    #[test]
    fn eta_round_trips_against_table12() {
        // (NADJUST, η) rows from Table 12.
        for (n, eta) in [
            (127i8, 0.950205),
            (8, 1.004153),
            (0, 1.008),
            (-1, 1.008483),
            (-128, 1.073829),
        ] {
            approx(register_value_to_eta(n), eta);
            assert_eq!(eta_to_register_value(eta), n);
        }
    }

    #[test]
    fn new_does_no_bus_traffic() {
        let i2c = Mock::new(&[]);
        let dev = TMP468::new(i2c).unwrap();
        dev.release().done();
    }

    #[test]
    fn check_id_tells_the_part_from_others_of_the_same_maker() {
        let id = |reg: Register, id: u16| {
            Transaction::write_read(ADDR, vec![reg as u8], id.to_be_bytes().to_vec())
        };
        // All parts of the maker share the manufacturer ID.
        for (device, result) in [
            (0x0468, Ok(())),
            (0x0568, Ok(())),
            (0x0575, Err(Error::InvalidID)),
        ] {
            with_bus(
                &[
                    id(Register::ManufacturerId, MANUFACTURER_ID),
                    id(Register::DeviceId, device),
                ],
                |dev| assert_eq!(dev.check_id(), result),
            );
        }
        with_bus(&[id(Register::ManufacturerId, 0xFFFF)], |dev| {
            assert_eq!(dev.check_id(), Err(Error::InvalidID))
        });
    }

    #[test]
    fn all_temps_block_read_decodes() {
        // Local = 25 °C (0x0C80), remaining channels 0.
        let mut payload = vec![0u8; CHANNEL_COUNT * 2];
        payload[0] = 0x0C;
        payload[1] = 0x80;
        let i2c = Mock::new(&[Transaction::write_read(
            ADDR,
            vec![Register::LocalTempBlockRead as u8],
            payload,
        )]);
        let mut dev = TMP468::new(i2c).unwrap();
        let temps = dev.all_temps().unwrap();
        approx(temps[0], 25.0);
        approx(temps[8], 0.0);
        dev.release().done();
    }

    #[test]
    fn set_n_factor_writes_nadjust_in_high_byte() {
        // η = 1.008483 -> NADJUST = -1 -> high byte 0xFF, low byte 0x00.
        let i2c = Mock::new(&[Transaction::write(
            ADDR,
            vec![Register::RemoteTemp1NFactor as u8, 0xFF, 0x00],
        )]);
        let mut dev = TMP468::new(i2c).unwrap();
        dev.set_n_factor(1, 1.008483).unwrap();
        dev.release().done();
    }

    #[test]
    fn set_temp_offset_is_left_justified() {
        // -25 °C -> -400 LSB -> (-400 << 3) = 0xF380 (left-justified, bits 15:3).
        let i2c = Mock::new(&[Transaction::write(
            ADDR,
            vec![Register::RemoteTemp1Offset as u8, 0xF3, 0x80],
        )]);
        let mut dev = TMP468::new(i2c).unwrap();
        dev.set_temp_offset(1, -25.0).unwrap();
        dev.release().done();
    }

    /// Run `f` against a driver on a mock bus that expects exactly `traffic`.
    #[track_caller]
    fn with_bus<R>(traffic: &[Transaction], f: impl FnOnce(&mut TMP468<Mock>) -> R) -> R {
        let mut dev = TMP468::new(Mock::new(traffic)).unwrap();
        let result = f(&mut dev);
        dev.release().done();
        result
    }

    #[test]
    fn a_limit_is_never_rounded_up() {
        // Limit registers hold bits 15:6 only, 0.5 degC steps (section 7.6.1.11).
        for (limit, value) in [
            (75.0f32, 0x2580u16),
            (74.97, 0x2540),
            (74.5, 0x2540),
            (74.49, 0x2500),
            (0.0, 0x0000),
            (-0.1, 0xFFC0),
            (-10.25, 0xFAC0),
            (127.9375, 0x3FC0),
        ] {
            let [hi, lo] = value.to_be_bytes();
            with_bus(
                &[
                    Transaction::write(ADDR, vec![Register::RemoteTemp1Limit1 as u8, hi, lo]),
                    Transaction::write(ADDR, vec![Register::RemoteTemp8Limit2 as u8, hi, lo]),
                ],
                |dev| {
                    dev.set_remote_limit(1, 1, limit).unwrap();
                    dev.set_remote_limit(8, 2, limit).unwrap();
                },
            );
            assert!(raw_to_celsius(value) <= limit);
        }
    }

    #[test]
    fn a_meaningless_limit_is_refused_without_traffic() {
        // 255.5 degC would switch the comparison off.
        with_bus(&[], |dev| {
            for limit in [f32::NAN, f32::INFINITY, 255.5, 128.0, -128.1] {
                assert_eq!(dev.set_remote_limit(1, 2, limit), Err(Error::InvalidValue));
            }
            assert_eq!(dev.set_remote_limit(1, 3, 75.0), Err(Error::InvalidValue));
            assert_eq!(dev.set_remote_limit(9, 1, 75.0), Err(Error::InvalidValue));
        });
    }

    #[test]
    fn an_n_factor_the_register_cannot_hold_is_refused() {
        with_bus(&[], |dev| {
            for eta in [f32::NAN, f32::INFINITY, 0.0, -1.0, 0.9, 1.2] {
                assert_eq!(dev.set_n_factor(1, eta), Err(Error::InvalidValue), "{eta}");
            }
        });
    }

    #[test]
    fn every_n_factor_code_survives_the_round_trip() {
        for code in i8::MIN..=i8::MAX {
            let reg = Register::RemoteTemp3NFactor as u8;
            with_bus(
                &[
                    Transaction::write(ADDR, vec![reg, code as u8, 0]),
                    Transaction::write_read(ADDR, vec![reg], vec![code as u8, 0]),
                ],
                |dev| {
                    let eta = register_value_to_eta(code);
                    dev.set_n_factor(3, eta).unwrap();
                    assert_eq!(dev.read_n_factor(3).unwrap(), eta);
                },
            );
        }
    }

    #[test]
    fn an_undriven_bus_is_not_a_reading() {
        // The device lost power after it acknowledged its address: all ones.
        let ones = |reg: u8| Transaction::write_read(ADDR, vec![reg], vec![0xFF, 0xFF]);
        with_bus(
            &[
                ones(Register::LocalTemp as u8),
                ones(Register::RemoteTemp4 as u8),
                ones(Register::RemoteTemp4Offset as u8),
                ones(Register::RemoteTemp4NFactor as u8),
                ones(Register::RemoteTemp4Limit2 as u8),
                ones(Register::Therm1Status as u8),
                ones(Register::RemoteChannelOpenStatus as u8),
                ones(Register::Lock as u8),
            ],
            |dev| {
                assert_eq!(dev.local_temp(), Err(Error::InvalidValue));
                assert_eq!(dev.remote_temp(4), Err(Error::InvalidValue));
                assert_eq!(dev.read_temp_offset(4), Err(Error::InvalidValue));
                assert_eq!(dev.read_n_factor(4), Err(Error::InvalidValue));
                assert_eq!(dev.read_remote_limit(4, 2), Err(Error::InvalidValue));
                assert_eq!(dev.status(), Err(Error::InvalidValue));
                assert_eq!(dev.open_channels(), Err(Error::InvalidValue));
                assert_eq!(dev.read_lock(), Err(Error::InvalidValue));
            },
        );
    }

    #[test]
    fn a_block_read_cut_short_gives_no_temperatures() {
        // Valid up to the high byte of the last channel, then ones.
        let mut payload = vec![0u8; CHANNEL_COUNT * 2];
        payload[17] = 0xFF;
        with_bus(
            &[Transaction::write_read(
                ADDR,
                vec![Register::LocalTempBlockRead as u8],
                payload,
            )],
            |dev| assert_eq!(dev.all_temps(), Err(Error::InvalidValue)),
        );
    }

    #[test]
    fn negative_readings_and_the_unprogrammed_limit_still_decode() {
        with_bus(
            &[
                Transaction::write_read(ADDR, vec![1], vec![0xFF, 0xF8]),
                Transaction::write_read(
                    ADDR,
                    vec![Register::RemoteTemp1Limit1 as u8],
                    vec![0x7F, 0xC0],
                ),
            ],
            |dev| {
                approx(dev.remote_temp(1).unwrap(), -0.0625);
                approx(dev.read_remote_limit(1, 1).unwrap(), 255.5);
            },
        );
    }

    #[test]
    fn open_channels_are_reported_from_bit_0() {
        // Datasheet Table 7: bit 8 = remote 1 ... bit 15 = remote 8.
        let open = with_bus(
            &[Transaction::write_read(ADDR, vec![0x23], vec![0x81, 0x00])],
            |dev| dev.open_channels().unwrap(),
        );
        assert_eq!(open, 0b1000_0001);
    }

    #[test]
    fn channel_bounds_are_enforced() {
        let i2c = Mock::new(&[]);
        let mut dev = TMP468::new(i2c).unwrap();
        assert_eq!(dev.set_temp_offset(0, 1.0), Err(Error::InvalidValue));
        assert_eq!(dev.set_n_factor(9, 1.0), Err(Error::InvalidValue));
        dev.release().done();
    }
}

#[cfg(all(test, feature = "async"))]
mod async_test {
    extern crate std;

    use super::*;
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};
    use std::vec;

    /// Both drivers come from one source; this shows that the async one works.
    #[test]
    fn async_driver_reads_and_writes() {
        const ADDR: u8 = DEFAULT_ADDRESS;
        let traffic = [
            Transaction::write(ADDR, vec![Register::RemoteTemp1Limit2 as u8, 0x25, 0x40]),
            Transaction::write_read(ADDR, vec![2], vec![0x0C, 0x80]),
            Transaction::write_read(ADDR, vec![2], vec![0xFF, 0xFF]),
        ];
        pollster::block_on(async {
            let mut dev = AsyncTMP468::new(Mock::new(&traffic)).await.unwrap();
            dev.set_remote_limit(1, 2, 74.97).await.unwrap();
            assert_eq!(dev.remote_temp(2).await, Ok(25.0));
            assert_eq!(dev.remote_temp(2).await, Err(Error::InvalidValue));
            dev.release().done();
        });
    }
}
