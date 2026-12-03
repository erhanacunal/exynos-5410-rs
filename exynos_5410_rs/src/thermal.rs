//! Lowers the A15 cluster's clock as the SoC heats up, and raises it again as it cools: the
//! [`tmu`](crate::drivers::tmu) sensors read, the [`cpufreq`] rate set.
//!
//! The vendor kernel does this with its thermal framework (`drivers/thermal/exynos_thermal.c`,
//! `cpu_cooling.c`), polling every 100 ms while throttled (`PASSIVE_INTERVAL`), with the
//! board's table (`board-universal5410-power.c` `freq_tab`): 1400 MHz from 80 °C, 1000 from
//! 85, 600 from 100. [`KERNEL_TRIPS`] is that table, with one more step of ours below the
//! hardware trip (115 °C, set by [`Tmu::init`]): 200 MHz from 110, as the kernel's other
//! variant has from 120. A trip is left only once the temperature is [`Governor::hysteresis`]
//! below it, so that the rate does not flap around one temperature.
//!
//! Each reading also tells [`cpufreq::set_cold`] whether the coldest sensor is at or below
//! 20 °C, which raises the voltage when [`cpufreq::enable_voltage_scaling`] is on.
//!
//! A governor by load asks for a rate with [`Governor::demand`]: the clock is the lower of
//! that and what the trips allow (without one, the trips' limit).
//!
//! Nothing runs by itself: call [`Governor::poll`] often (a main loop, or a timer interrupt).

use crate::cpufreq;
use crate::drivers::mct::Mct;
use crate::drivers::tmu::Tmu;

/// From `celsius` up, the clock is held at or below `max_mhz`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trip {
    /// The temperature it starts at, in °C.
    pub celsius: i32,
    /// The highest rate while it holds, in MHz.
    pub max_mhz: u32,
}

/// The kernel's trips and one of ours: see the module documentation.
pub const KERNEL_TRIPS: [Trip; 4] = [
    Trip { celsius: 80, max_mhz: 1400 },
    Trip { celsius: 85, max_mhz: 1000 },
    Trip { celsius: 100, max_mhz: 600 },
    Trip { celsius: 110, max_mhz: 200 },
];
/// The default hysteresis, in °C.
pub const HYSTERESIS: i32 = 5;
/// `COLD_TEMP`: at or below it on the coldest sensor, [`cpufreq::set_cold`].
pub const COLD_CELSIUS: i32 = 20;
/// `PASSIVE_INTERVAL`, the kernel's polling period while throttled.
pub const INTERVAL_US: u64 = 100_000;

/// Which trip holds after a reading of `celsius`, given the one that held before (`None`: no
/// trip). `trips` rise in temperature. A higher trip is taken as soon as it is reached; a
/// lower one only once the temperature is `hysteresis` below the current one.
pub fn decide(trips: &[Trip], hysteresis: i32, current: Option<usize>, celsius: i32) -> Option<usize> {
    let reached = trips.iter().rposition(|trip| celsius >= trip.celsius);
    match (current, reached) {
        (Some(held), reached) if reached.is_none_or(|reached| reached < held) => {
            // Cooling: step down only past the hysteresis, and then to what the hysteresis
            // allows, not straight to `reached`.
            trips
                .iter()
                .rposition(|trip| celsius > trip.celsius - hysteresis)
                .max(reached)
                .filter(|&index| index <= held)
        }
        (_, reached) => reached,
    }
}

/// What one [`Governor::poll`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// The hottest sensor, in °C, if any read.
    pub celsius: Option<i32>,
    /// The trip that holds now.
    pub trip: Option<usize>,
    /// The rate now, in MHz.
    pub mhz: u32,
    /// Whether this poll changed the rate.
    pub changed: bool,
    /// A failure to set the rate, if one happened.
    pub error: Option<cpufreq::Error>,
}

/// The sensors, the trips and the state between polls.
pub struct Governor<'a> {
    tmu: Tmu,
    trips: &'a [Trip],
    /// How far below a trip the temperature must fall before it is left, in °C.
    pub hysteresis: i32,
    /// The time between readings, in µs.
    pub interval_us: u64,
    trip: Option<usize>,
    mhz: u32,
    /// The rate asked for by load ([`demand`](Self::demand)); `u32::MAX` none.
    demand: u32,
    last_us: Option<u64>,
    mct: Mct,
}

impl<'a> Governor<'a> {
    /// Starts the sensors ([`Tmu::init`]) and records the clock's ceiling ([`cpufreq::init`]).
    /// `None` if this is not the A15 cluster. `trips` must rise in temperature.
    pub fn new(trips: &'a [Trip]) -> Option<Self> {
        let mut tmu = Tmu::new();
        tmu.init();
        let mhz = cpufreq::init()?;
        let mct = Mct::new();
        mct.start();
        Some(Self {
            tmu,
            trips,
            hysteresis: HYSTERESIS,
            interval_us: INTERVAL_US,
            trip: None,
            mhz,
            demand: u32::MAX,
            last_us: None,
            mct,
        })
    }

    /// The sensors.
    pub fn tmu(&self) -> &Tmu {
        &self.tmu
    }

    /// The rate this governor last set, in MHz.
    pub fn mhz(&self) -> u32 {
        self.mhz
    }

    /// Reads the sensors if [`interval_us`](Self::interval_us) has passed since the last
    /// reading, and sets the rate the trips call for. `None` if it was not time yet.
    pub fn poll(&mut self) -> Option<Report> {
        let now = self.mct.micros();
        if self.last_us.is_some_and(|last| now - last < self.interval_us) {
            return None;
        }
        self.last_us = Some(now);
        Some(self.update())
    }

    /// Reads the sensors and sets the rate now.
    pub fn update(&mut self) -> Report {
        let celsius = self.tmu.hottest();
        if let Some(celsius) = celsius {
            self.trip = decide(self.trips, self.hysteresis, self.trip, celsius);
        }
        let mut report = Report { celsius, trip: self.trip, mhz: self.mhz, changed: false, error: None };
        if let Some(coldest) = self.tmu.coldest()
            && let Err(error) = cpufreq::set_cold(coldest <= COLD_CELSIUS)
        {
            report.error = Some(error);
        }
        self.apply(&mut report);
        report
    }

    /// The highest rate the trips allow now, in MHz (the clock's ceiling if none holds).
    pub fn limit_mhz(&self) -> u32 {
        let limit = self.trip.map_or(u32::MAX, |index| self.trips[index].max_mhz);
        cpufreq::floor_level(limit.min(cpufreq::ceiling_mhz())).mhz
    }

    /// Asks for `mhz` (the load's), set now if it changes the rate: the level at or below the
    /// lower of it and [`limit_mhz`](Self::limit_mhz). `u32::MAX`: the limit itself.
    pub fn demand(&mut self, mhz: u32) -> Report {
        self.demand = mhz;
        let mut report = Report { celsius: None, trip: self.trip, mhz: self.mhz, changed: false, error: None };
        self.apply(&mut report);
        report
    }

    /// The rate set to the lower of the trips' limit and the demand.
    fn apply(&mut self, report: &mut Report) {
        let target = cpufreq::floor_level(self.limit_mhz().min(self.demand)).mhz;
        if target != self.mhz {
            match cpufreq::set_mhz(target) {
                Ok(()) => {
                    self.mhz = target;
                    report.mhz = target;
                    report.changed = true;
                }
                Err(error) => report.error = Some(error),
            }
        }
    }

    /// The hottest reading, without changing anything.
    pub fn celsius(&self) -> Option<i32> {
        self.tmu.hottest()
    }
}
