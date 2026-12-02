//! The Audience ES325 voice processor, on HS-I2C0 at 0x3E. On the GT-I9500 it sits in the data
//! lines between I2S0 and the codec's AIF1: the clocks go straight from the codec to I2S0, the
//! data goes through the ES325, which passes nothing until it is booted and told to.
//!
//! From the vendor kernel: `drivers/misc/2mic/es325.c` (`es325_reset`, `es325_send_cmd`,
//! `es325_load_firmware`, `es325_set_passthrough`, `es325_sleep`) and
//! `mach-exynos/board-universal5410-2mic.c` (reset GPJ2(3), wake-up GPJ3(7), passthrough of
//! port A to C and of port B to D, sleep after it).
//!
//! Booting takes the firmware Android loads, `es325_fw.bin` (`/system/vendor/firmware`), sent
//! as it is in 1 KiB writes. Commands are 32-bit words, big-endian; the ES325 answers each with
//! a word whose first two bytes repeat the command's.
//!
//! Its clock is the crystal on `CLKOUT`, the codec's MCLK1
//! ([`wm5102::enable_mclk`](crate::drivers::wm5102::enable_mclk)): it must be on. Linux turns it
//! off once the ES325 sleeps unless the codec holds it, which it does while playing.

use crate::drivers::gpio::{self, Pin};
use crate::drivers::hsi2c::{self, Hsi2c};
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{self, S2mps11};

/// The 7-bit I2C address (`I2C_BOARD_INFO("audience_es325", 0x3e)`).
pub const ADDRESS: u8 = 0x3E;
/// The bus: HS-I2C0 (the kernel's bus 4, `hs_i2c4_data`).
pub const BUS: Hsi2c = Hsi2c::new(0);
/// The PMIC's LDO for its 1.1 V core, `V2MIC_1.1V` (`board-universal5410-pmic-sec.c`
/// `s2m_ldo23_data`, "v2mic_1.1v", always on in Linux). SBOOT leaves it off (measured: off, at
/// 1.2 V), and then the ES325 answers nothing.
pub const LDO: u8 = 23;
/// See [`LDO`].
pub const LDO_MILLIVOLTS: u32 = 1100;
/// `gpio_reset`, active low.
pub const RESET: Pin = gpio::GPJ2.pin(3);
/// `gpio_wakeup`, active low.
pub const WAKEUP: Pin = gpio::GPJ3.pin(7);

/// `ES325_BOOT` and the byte it is acknowledged with.
const BOOT: [u8; 2] = [0x00, 0x01];
const BOOT_ACK: u8 = 0x01;
/// Firmware bytes a write (`MAX_CMD_SEND_SIZE`).
pub const FIRMWARE_CHUNK: usize = 1024;
/// Attempts (`RETRY_COUNT`), for the boot and for an acknowledgement.
const RETRIES: u32 = 5;

/// `ES325_SYNC_POLLING`.
pub const SYNC: u32 = 0x8000_0000;
/// `ES325_SET_POWER_STATE_SLEEP`: not acknowledged.
pub const SLEEP: u32 = 0x8010_0001;
/// `ES325_DIGITAL_PASSTHROUGH`, with the path in the low bits.
pub const DIGITAL_PASSTHROUGH: u32 = 0x8052_0000;
/// The board's two paths, `((src + 3) << 4) | ((dst - 1) << 2)` with ports A-D numbered 1-4:
/// A to C (`pass[0] = {1, 3}`) and B to D (`pass[1] = {2, 4}`).
pub const PASSTHROUGH: [u16; 2] = [0x48, 0x5C];

/// What went wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The bus failed.
    I2c(hsi2c::Error),
    /// The boot command got this byte back, not 0x01.
    BootAck(u8),
    /// A command's acknowledgement did not repeat it: the command and the word read last.
    Ack(u32, u32),
    /// No firmware to send.
    NoFirmware,
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Self::I2c(error)
    }
}

/// What [`Es325::boot`] took.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootInfo {
    /// Which attempt succeeded, from 1.
    pub attempt: u32,
    /// How long the firmware took to send, µs.
    pub firmware_us: u64,
    /// The sync's answer, its low half.
    pub sync: u16,
}

/// The ES325.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Es325 {
    bus: Hsi2c,
}

impl Default for Es325 {
    fn default() -> Self {
        Self::new()
    }
}

impl Es325 {
    /// The board's ES325 on [`BUS`]; nothing touched.
    pub const fn new() -> Self {
        Self { bus: BUS }
    }

    /// Its bus.
    pub fn bus(&self) -> Hsi2c {
        self.bus
    }

    /// Its 1.1 V core supply on ([`LDO`]), the bus set up at 400 kHz, the wake-up pin high
    /// (asleep), reset held low: `es325_probe`. Returns the LDO as set.
    pub fn init(&self) -> Result<s2mps11::Ldo, Error> {
        let pmic = S2mps11::new();
        pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
        let ldo = pmic.set_ldo(LDO, s2mps11::Mode::On, LDO_MILLIVOLTS)?;
        Mct::new().delay_us(1_000);
        self.bus.init(hsi2c::DEFAULT_SPEED_HZ);
        WAKEUP.set_output(true);
        RESET.set_output(false);
        Ok(ldo)
    }

    /// Sends `command` and, unless it is [`SLEEP`], waits for its acknowledgement
    /// (`es325_send_cmd`: 1-2 ms after a sync, 10 ms after others, then up to five reads 20 ms
    /// apart). Returns the answer's low half.
    pub fn command(&self, command: u32) -> Result<u16, Error> {
        let sent = command.to_be_bytes();
        self.bus.write(ADDRESS, &sent)?;
        if command == SLEEP {
            return Ok(0);
        }
        let mct = Mct::new();
        mct.delay_us(if command == SYNC { 1_500 } else { 10_500 });
        let mut answer = [0u8; 4];
        for attempt in 0..RETRIES {
            self.bus.read(ADDRESS, &mut answer)?;
            if answer[..2] == sent[..2] {
                return Ok(u16::from_be_bytes([answer[2], answer[3]]));
            }
            if attempt + 1 < RETRIES {
                mct.delay_us(20_000);
            }
        }
        Err(Error::Ack(command, u32::from_be_bytes(answer)))
    }

    /// Resets the ES325 and starts `firmware` on it, then syncs: `es325_reset`, up to five
    /// attempts. [`Es325::init`] first.
    pub fn boot(&self, firmware: &[u8]) -> Result<BootInfo, Error> {
        if firmware.is_empty() {
            return Err(Error::NoFirmware);
        }
        let mct = Mct::new();
        let mut last = Error::NoFirmware;
        for attempt in 1..=RETRIES {
            match self.boot_once(&mct, firmware) {
                Ok((firmware_us, sync)) => return Ok(BootInfo { attempt, firmware_us, sync }),
                Err(error) => last = error,
            }
        }
        Err(last)
    }

    fn boot_once(&self, mct: &Mct, firmware: &[u8]) -> Result<(u64, u16), Error> {
        self.begin_boot()?;
        let begin = mct.micros();
        for chunk in firmware.chunks(FIRMWARE_CHUNK) {
            self.load(chunk)?;
        }
        let firmware_us = mct.micros() - begin;
        let sync = self.finish_boot()?;
        Ok((firmware_us, sync))
    }

    /// [`Es325::boot`] a step at a time, for a caller that has other work between the writes
    /// (the firmware takes some 4 s): resets the ES325 and sends the boot command. Then
    /// [`Es325::load`] for each of the firmware's [`FIRMWARE_CHUNK`]-byte pieces in order,
    /// then [`Es325::finish_boot`]. On an error, start again here.
    pub fn begin_boot(&self) -> Result<(), Error> {
        let mct = Mct::new();
        RESET.write(false);
        mct.delay_us(300);
        RESET.write(true);
        mct.delay_us(5_500);
        self.bus.write(ADDRESS, &BOOT)?;
        mct.delay_us(150);
        let mut ack = [0u8; 1];
        self.bus.read(ADDRESS, &mut ack)?;
        if ack[0] != BOOT_ACK {
            return Err(Error::BootAck(ack[0]));
        }
        Ok(())
    }

    /// One piece of the firmware, at most [`FIRMWARE_CHUNK`] bytes (some 22 ms at 400 kHz).
    pub fn load(&self, chunk: &[u8]) -> Result<(), Error> {
        self.bus.write(ADDRESS, chunk)?;
        Ok(())
    }

    /// After the last piece: 20 ms, then the sync; its answer.
    pub fn finish_boot(&self) -> Result<u16, Error> {
        Mct::new().delay_us(20_000);
        self.command(SYNC)
    }

    /// The board's passthroughs ([`PASSTHROUGH`]) set, then the ES325 put to sleep, which the
    /// passthrough must be followed by (`es325_set_passthrough`, `es325_sleep`: 20 ms for it to
    /// fall asleep).
    pub fn set_passthrough(&self) -> Result<(), Error> {
        for path in PASSTHROUGH {
            self.command(DIGITAL_PASSTHROUGH | u32::from(path))?;
        }
        self.command(SLEEP)?;
        Mct::new().delay_us(20_000);
        Ok(())
    }
}
