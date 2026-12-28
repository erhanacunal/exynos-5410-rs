//! The S2MPS11's real-time clock: the clock that keeps the date while the phone is off, on the
//! PMIC's backup supply.
//!
//! The vendor kernel's `rtc0` (`CONFIG_RTC_DRV_SEC`, `drivers/rtc/rtc-sec.c`; the SoC's own RTC,
//! `CONFIG_RTC_DRV_S3C`, is not built). It answers on the PMIC's bus, HS-I2C1, at its own
//! address, 0x06 (`samsung/rtc.h:77` `RTC_I2C_ADDR`, `sec-core.c:170`), with the registers of
//! `enum s2mps11_rtc_reg`.
//!
//! Reading: setting `RUDR` in the update register copies the counters to the time registers
//! (`s2mps11_rtc_read_time_reg`), then seven registers from `SEC` are read. Writing: the seven
//! registers, then `WUDR` copies them to the counters (`s2mps11_rtc_set_time_reg`). The kernel
//! waits 1 ms after each.
//!
//! The kernel keeps the clock in binary, 24-hour mode (`s2mps11_rtc_init_reg`), with years from
//! 2000, the weekday as one bit (bit 0 Sunday), and writes `CAP_SEL` = 0xF8 once it has set
//! it: a clock without that mark or the 24-hour bit it takes as never set, and starts at
//! 2013-01-01.

use crate::drivers::hsi2c::{self, Hsi2c};
use crate::drivers::mct::Mct;
use crate::soc;
use crate::time::DateTime;

/// `RTC_I2C_ADDR`.
pub const ADDRESS: u8 = 0x0C >> 1;

/// `S2MPS11_RTC_CTRL`.
const CTRL: u8 = 0x00;
/// `S2MPS11_RTC_UPDATE`.
const UPDATE: u8 = 0x02;
/// `S2MPS11_CAP_SEL`.
const CAP_SEL: u8 = 0x03;
/// `S2MPS11_RTC_SEC`, the first of seven: seconds, minutes, hours, weekday, day, month, year.
const SEC: u8 = 0x04;

/// `S2MPS11_ALARM0_SEC`, the first of alarm 0's seven, laid out as the time's.
const ALARM0_SEC: u8 = 0x0B;
/// `ALARM_ENABLE_MASK`: the field takes part in the comparison.
const ALARM_ENABLE: u8 = 1 << 7;

/// `BCD_EN_MASK` in `CTRL`.
const CTRL_BCD: u8 = 1 << 0;
/// `MODEL24_MASK` in `CTRL`.
const CTRL_24_HOUR: u8 = 1 << 1;
/// `RTC_RUDR_MASK` in `UPDATE`: counters to time registers.
const UPDATE_RUDR: u8 = 1 << 0;
/// `RTC_WUDR_MASK` in `UPDATE`: time registers to counters.
const UPDATE_WUDR: u8 = 1 << 4;
/// `HOUR_PM_MASK`.
const HOUR_PM: u8 = 1 << 6;
/// The mark `s2mps11_rtc_init_reg` leaves in `CAP_SEL`.
const CAP_SEL_MARK: u8 = 0xF8;
/// `usleep_range(1000, 1000)` after each update.
const UPDATE_US: u64 = 1000;
/// How long a write's `WUDR` may stay set before [`Rtc::set`] gives up waiting for it.
const WUDR_TIMEOUT_US: u64 = 100_000;

/// Why the clock was not read or set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The bus failed.
    Bus(hsi2c::Error),
    /// A time the clock cannot hold: not a valid date, or outside 2000 to 2127.
    Range(DateTime),
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Self::Bus(error)
    }
}

/// The registers as one read gave them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// `CTRL`: bit 0 BCD, bit 1 24-hour mode.
    pub control: u8,
    /// `UPDATE`.
    pub update: u8,
    /// `CAP_SEL`: 0xF8 once the kernel (or [`Rtc::set`]) has set the clock.
    pub cap_sel: u8,
    /// Seconds to year, as read.
    pub raw: [u8; 7],
}

impl Reading {
    /// Whether the kernel would take the clock as set: 24-hour mode and the `CAP_SEL` mark.
    pub const fn is_set(&self) -> bool {
        self.control & CTRL_24_HOUR != 0 && self.cap_sel == CAP_SEL_MARK
    }

    /// The time it holds, decoded as `s2mps11_data_to_tm` does (BCD too, if `CTRL` says so).
    /// `None` if a field is out of range.
    pub fn time(&self) -> Option<DateTime> {
        let bcd = self.control & CTRL_BCD != 0;
        let field = |value: u8| if bcd { (value >> 4) * 10 + (value & 0xF) } else { value };
        let [second, minute, hour, _weekday, day, month, year] = self.raw;
        let hour = if self.control & CTRL_24_HOUR != 0 {
            field(hour & 0x1F)
        } else {
            field(hour & 0x0F) % 12 + if hour & HOUR_PM != 0 { 12 } else { 0 }
        };
        let time = DateTime {
            year: 2000 + u16::from(field(year & 0x7F)),
            month: field(month & 0x0F),
            day: field(day & 0x1F),
            hour,
            minute: field(minute & 0x7F),
            second: field(second & 0x7F),
        };
        time.is_valid().then_some(time)
    }
}

/// The clock. Set HS-I2C1 up first ([`S2mps11::bus`](crate::drivers::s2mps11::S2mps11::bus)).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rtc {
    bus: Hsi2c,
}

impl Default for Rtc {
    fn default() -> Self {
        Self::new()
    }
}

impl Rtc {
    /// The GT-I9500's, on [`soc::PMIC_I2C`].
    pub const fn new() -> Self {
        Self { bus: Hsi2c::new(soc::PMIC_I2C) }
    }

    fn read_reg(&self, reg: u8) -> Result<u8, hsi2c::Error> {
        let mut value = [0];
        self.bus.write_read(ADDRESS, &[reg], &mut value)?;
        Ok(value[0])
    }

    fn write_reg(&self, reg: u8, value: u8) -> Result<(), hsi2c::Error> {
        self.bus.write(ADDRESS, &[reg, value])
    }

    /// Copies the counters to the time registers and reads them, about 1 ms.
    pub fn read(&self, mct: Mct) -> Result<Reading, Error> {
        let update = self.read_reg(UPDATE)?;
        self.write_reg(UPDATE, (update | UPDATE_RUDR) & !UPDATE_WUDR)?;
        mct.delay_us(UPDATE_US);
        let mut raw = [0; 7];
        self.bus.write_read(ADDRESS, &[SEC], &mut raw)?;
        let mut head = [0; 4];
        self.bus.write_read(ADDRESS, &[CTRL], &mut head)?;
        Ok(Reading { control: head[0], update: head[2], cap_sel: head[3], raw })
    }

    /// Sets the clock to `time`, as the kernel does: binary, 24-hour mode, the `CAP_SEL` mark.
    /// Returns how long `WUDR` took to clear, in µs (`None` if it stayed set), measured after the
    /// kernel's 1 ms.
    pub fn set(&self, mct: Mct, time: DateTime) -> Result<Option<u64>, Error> {
        if !time.is_valid() || !(2000..2128).contains(&time.year) {
            return Err(Error::Range(time));
        }
        let control = self.read_reg(CTRL)?;
        let wanted = (control & !CTRL_BCD) | CTRL_24_HOUR;
        if control != wanted {
            self.write_reg(CTRL, wanted)?;
        }
        let hour = time.hour | if time.hour >= 12 { HOUR_PM } else { 0 };
        let data =
            [SEC, time.second, time.minute, hour, 1 << time.weekday(), time.day, time.month, (time.year - 2000) as u8];
        self.bus.write(ADDRESS, &data)?;
        let update = self.read_reg(UPDATE)?;
        self.write_reg(UPDATE, (update | UPDATE_WUDR) & !UPDATE_RUDR)?;
        mct.delay_us(UPDATE_US);
        let start = mct.micros();
        let cleared = loop {
            let waited = mct.micros() - start;
            if self.read_reg(UPDATE)? & UPDATE_WUDR == 0 {
                break Some(waited);
            }
            if waited > WUDR_TIMEOUT_US {
                break None;
            }
        };
        if self.read_reg(CAP_SEL)? != CAP_SEL_MARK {
            self.write_reg(CAP_SEL, CAP_SEL_MARK)?;
        }
        Ok(cleared)
    }

    /// Sets alarm 0 to `time` and turns it on (`s2mps11_rtc_set_alarm`; the update as the
    /// mainline driver's for this chip, `WUDR`): seconds to year compared, the weekday not.
    /// When the clock reaches it, the PMIC raises `RTCA0` in `INT2`, and its interrupt line
    /// if `INT2M` lets it ([`s2mps11::INT2_RTCA0`](crate::drivers::s2mps11::INT2_RTCA0)).
    /// Returns how long `WUDR` took to clear, in µs, as [`set`](Self::set).
    pub fn set_alarm(&self, mct: Mct, time: DateTime) -> Result<Option<u64>, Error> {
        if !time.is_valid() || !(2000..2128).contains(&time.year) {
            return Err(Error::Range(time));
        }
        let hour = time.hour | if time.hour >= 12 { HOUR_PM } else { 0 };
        let data = [
            ALARM0_SEC,
            time.second | ALARM_ENABLE,
            time.minute | ALARM_ENABLE,
            hour | ALARM_ENABLE,
            1 << time.weekday(),
            time.day | ALARM_ENABLE,
            time.month | ALARM_ENABLE,
            (time.year - 2000) as u8 | ALARM_ENABLE,
        ];
        self.refresh_time(mct)?;
        self.bus.write(ADDRESS, &data)?;
        self.write_update(mct, true)
    }

    /// Copies the counters to the time registers and writes those back as read, as
    /// `s2mps11_rtc_stop_alarm` does before it touches the alarm: `WUDR` copies the time
    /// registers to the counters along with the alarm's, and old ones there set the clock back.
    fn refresh_time(&self, mct: Mct) -> Result<(), Error> {
        let reading = self.read(mct)?;
        let mut data = [0; 8];
        data[0] = SEC;
        data[1..].copy_from_slice(&reading.raw);
        self.bus.write(ADDRESS, &data)?;
        Ok(())
    }

    /// Turns alarm 0 off (`s2mps11_rtc_stop_alarm`): its fields out of the comparison.
    pub fn stop_alarm(&self, mct: Mct) -> Result<Option<u64>, Error> {
        self.refresh_time(mct)?;
        let mut data = [0; 8];
        data[0] = ALARM0_SEC;
        self.bus.write_read(ADDRESS, &[ALARM0_SEC], &mut data[1..])?;
        for field in &mut data[1..] {
            *field &= !ALARM_ENABLE;
        }
        self.bus.write(ADDRESS, &data)?;
        self.write_update(mct, false)
    }

    /// Alarm 0's registers as they are: seconds to year, bit 7 of each its enable.
    pub fn alarm(&self) -> Result<[u8; 7], Error> {
        let mut data = [0; 7];
        self.bus.write_read(ADDRESS, &[ALARM0_SEC], &mut data)?;
        Ok(data)
    }

    /// Copies the written alarm registers in (`WUDR`) and waits for it to be done; `alarm`:
    /// with bit 0 set, as `s2mps11_rtc_set_time_reg(info, 1)` sets it for an alarm (without it
    /// the alarm written is not the one compared).
    fn write_update(&self, mct: Mct, alarm: bool) -> Result<Option<u64>, Error> {
        let update = self.read_reg(UPDATE)?;
        let update = if alarm { update | UPDATE_RUDR } else { update & !UPDATE_RUDR };
        self.write_reg(UPDATE, update | UPDATE_WUDR)?;
        mct.delay_us(UPDATE_US);
        let start = mct.micros();
        loop {
            let waited = mct.micros() - start;
            if self.read_reg(UPDATE)? & UPDATE_WUDR == 0 {
                return Ok(Some(waited));
            }
            if waited > WUDR_TIMEOUT_US {
                return Ok(None);
            }
        }
    }
}
