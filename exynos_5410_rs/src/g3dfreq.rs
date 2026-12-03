//! The GPU's clock and its voltage (`vdd_g3d`, the S2MPS11's buck 4) set together, as the
//! vendor kernel's SGX driver does for its DVFS (`sec_control_pwr_clk.c`
//! `sec_gpu_vol_clk_change`: a faster rate's voltage first, a slower rate's after the clock).
//!
//! Each rate takes this chip's voltage from the ASV table ([`Asv::g3d_microvolts`]); a rate
//! whose voltage is above what SBOOT left on the buck is not allowed, so this never raises
//! `vdd_g3d` past SBOOT's. A rate only changes while the GPU is idle (VPLL relocks:
//! [`sgx::set_rate`]).

use core::sync::atomic::{AtomicU32, Ordering};

use crate::asv::Asv;
use crate::drivers::hsi2c;
use crate::drivers::mct::Mct;
use crate::drivers::s2mps11::{BUCK_G3D, S2mps11};
use crate::drivers::sgx::{self, RATES};

/// What can go wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// [`init`] was not called, or failed.
    NotInitialised,
    /// The rate is not one of [`sgx::RATES`], or needs more than SBOOT's voltage.
    NotAllowed(u32),
    /// The PMIC did not answer.
    Pmic(hsi2c::Error),
    /// The buck read back another voltage than the one written.
    VoltageMismatch {
        /// Written, in µV.
        wanted: u32,
        /// Read back, in µV.
        read: u32,
    },
    /// VPLL did not lock.
    Vpll(sgx::Error),
}

impl From<hsi2c::Error> for Error {
    fn from(error: hsi2c::Error) -> Self {
        Self::Pmic(error)
    }
}

/// The slowest the buck ramps, in µV per µs (the S2MPS11's slowest setting): a rise is waited
/// for as if at it.
const RAMP_UV_PER_US: u32 = 6250;

/// SBOOT's `vdd_g3d`, in µV: the most this module sets. 0 before [`init`].
static BOOT_UV: AtomicU32 = AtomicU32::new(0);
/// What the buck is set to now, in µV.
static G3D_UV: AtomicU32 = AtomicU32::new(0);
/// Each of [`sgx::RATES`]' voltage for this chip, in µV; 0 not allowed.
static RATE_UV: [AtomicU32; RATES.len()] = [const { AtomicU32::new(0) }; RATES.len()];

/// What [`init`] found and set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Scaling {
    /// SBOOT's `vdd_g3d`, in µV.
    pub boot_uv: u32,
    /// The voltage now, for the rate it runs at, in µV.
    pub now_uv: u32,
    /// The fastest rate allowed, in MHz.
    pub max_mhz: u32,
}

/// Reads SBOOT's voltage (the first time), works out each rate's for this chip, and sets the
/// voltage of the rate the GPU runs at ([`sgx::rate_mhz`]): lower, if it needs less.
pub fn init(asv: &Asv) -> Result<Scaling, Error> {
    let pmic = S2mps11::new();
    let boot_uv = match BOOT_UV.load(Ordering::Relaxed) {
        0 => pmic.buck(BUCK_G3D)?.microvolts,
        uv => uv,
    };
    BOOT_UV.store(boot_uv, Ordering::Relaxed);
    G3D_UV.store(pmic.buck(BUCK_G3D)?.microvolts, Ordering::Relaxed);
    for (slot, &(mhz, ..)) in RATE_UV.iter().zip(&RATES) {
        let uv = asv.g3d_microvolts(mhz).filter(|&uv| uv <= boot_uv).unwrap_or(0);
        slot.store(uv, Ordering::Relaxed);
    }
    let now = sgx::rate_mhz();
    let uv = rate_uv(now).ok_or(Error::NotAllowed(now))?;
    write_voltage(uv)?;
    let max_mhz = allowed().next().unwrap_or(now);
    Ok(Scaling { boot_uv, now_uv: G3D_UV.load(Ordering::Relaxed), max_mhz })
}

/// The voltage `mhz` runs at on this chip, in µV, if it is allowed.
pub fn rate_uv(mhz: u32) -> Option<u32> {
    let i = RATES.iter().position(|r| r.0 == mhz)?;
    Some(RATE_UV[i].load(Ordering::Relaxed)).filter(|&uv| uv != 0)
}

/// The rates allowed, fastest first, in MHz.
pub fn allowed() -> impl Iterator<Item = u32> {
    RATES.iter().map(|r| r.0).filter(|&mhz| rate_uv(mhz).is_some())
}

/// The rate the GPU runs at, in MHz.
pub fn mhz() -> u32 {
    sgx::rate_mhz()
}

/// `vdd_g3d` as last set, in µV.
pub fn microvolts() -> u32 {
    G3D_UV.load(Ordering::Relaxed)
}

/// The GPU to `mhz` (one of [`allowed`]) with its voltage. The GPU must be idle; call it
/// from one core at a time.
pub fn set_mhz(mhz: u32) -> Result<(), Error> {
    if BOOT_UV.load(Ordering::Relaxed) == 0 {
        return Err(Error::NotInitialised);
    }
    let uv = rate_uv(mhz).ok_or(Error::NotAllowed(mhz))?;
    let now = sgx::rate_mhz();
    if mhz == now {
        return Ok(());
    }
    if mhz > now {
        write_voltage(uv)?;
        sgx::set_rate(mhz).map_err(Error::Vpll)
    } else {
        sgx::set_rate(mhz).map_err(Error::Vpll)?;
        write_voltage(uv)
    }
}

/// Buck 4 to `uv` (never above SBOOT's), a rise's ramp waited for.
fn write_voltage(uv: u32) -> Result<(), Error> {
    let target = uv.min(BOOT_UV.load(Ordering::Relaxed));
    let written = 600_000 + (target - 600_000) / 6250 * 6250;
    let now = G3D_UV.load(Ordering::Relaxed);
    if written == now {
        return Ok(());
    }
    let buck = S2mps11::new().set_buck_voltage(BUCK_G3D, written)?;
    if buck.microvolts != written {
        return Err(Error::VoltageMismatch { wanted: written, read: buck.microvolts });
    }
    G3D_UV.store(written, Ordering::Relaxed);
    if written > now {
        Mct::new().delay_us(u64::from((written - now).div_ceil(RAMP_UV_PER_US)) + 5);
    }
    Ok(())
}
