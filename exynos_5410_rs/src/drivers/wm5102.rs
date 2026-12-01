//! Wolfson WM5102 ("Arizona") audio codec on [`spi::SPI2`]: its power-up and register access.
//!
//! From the vendor kernel: `mach-exynos/board-universal5410-audio-w.c` (`MODE_WM5102_SPI`,
//! `arizona_platform_data`: `/RESET` on GPJ2(1), `LDOENA` on GPJ1(5), the interrupt on GPJ1(4);
//! SPI mode 0 at 10 MHz), `board-universal5410-pmic-sec.c` (all of its supplies are the
//! S2MPS11's LDO2, `vcc_1.8v_ap`, always on), `drivers/mfd/arizona-core.c` (`arizona_dev_init`,
//! `arizona_wait_for_boot`), `drivers/mfd/wm5102-tables.c` (`wm5102_spi_regmap`) and
//! `include/linux/mfd/arizona/registers.h`.
//!
//! # Bus format
//!
//! Registers have 32-bit addresses and 16-bit values. A transfer is the address, big-endian,
//! 16 bits of padding, then the value, big-endian; the address's top bit set means a read
//! (`regmap-spi.c` `read_flag_mask`), the value then coming from the codec.
//!
//! # Power-up
//!
//! The codec's core supply, DCVDD, comes from its own LDO1, which `LDOENA` switches on
//! (`arizona-ldo1.c`). [`Wm5102::power_up`] does what `arizona_dev_init` does with these
//! board's pins: `/RESET` low, DCVDD on, `/RESET` high, 1 ms, then the ID and revision, then
//! waits for the boot to finish (`BOOT_DONE_STS`, up to 5 ms) and acknowledges it, unless
//! register 0x19 says it was booted and patched before.
//!
//! # Boot
//!
//! [`Wm5102::boot`] does the rest of `arizona_dev_init` and the codec's probe (`wm5102_probe`)
//! as this board sets them: the revision's register patch (`wm5102_patch`; its `case 0` falls
//! through, so every revision takes rev B's) and the board's output power patch
//! (`wm5102t_output_pwr` = 4), the hardware patch (`arizona_apply_hardware_patch`: SYSCLK from
//! FLL1 free-running while the write sequencer runs its sequence at 160), FLL1 and FLL2 out of
//! free-running (`arizona_init_fll`), the 32 kHz clock from MCLK2 (the chip's default,
//! `clk32k_src` unset), sample rates 2 and 3 at 8 and 16 kHz, and the DAC volumes' update bits.
//!
//! # Clocks
//!
//! The board gives the codec MCLK1, the SoC's crystal on `CLKOUT` ([`enable_mclk`]).
//! [`Wm5102::start_sysclk`] is `adonisuniv_set_media_clocking`: FLL1 from MCLK1 to 512 times the
//! sample rate (`arizona_set_fll` with no REFCLK; [`FllConfig`] is `arizona_calc_fll`), SYSCLK
//! from FLL1 at that rate (`arizona_set_sysclk`), on. [`Wm5102::set_aif1`] is what
//! `adonisuniv_aif1_hw_params` asks for media: AIF1 clock master (BCLK and LRCLK out), I2S
//! (`arizona_set_fmt`), the rate, word length and BCLK (`arizona_hw_params`).

use crate::drivers::gpio::{self, Pin, Pull};
use crate::drivers::mct::Mct;
use crate::drivers::pmu;
use crate::drivers::spi::{self, Spi};
use crate::{mmio, soc};

/// `ARIZONA_SOFTWARE_RESET`: reads the device ID.
pub const REG_SOFTWARE_RESET: u32 = 0x00;
/// `ARIZONA_DEVICE_REVISION`, bits 0-7.
pub const REG_DEVICE_REVISION: u32 = 0x01;
/// `ARIZONA_INTERRUPT_STATUS_5`.
pub const REG_INTERRUPT_STATUS_5: u32 = 0xD04;
/// `ARIZONA_INTERRUPT_RAW_STATUS_5`.
pub const REG_INTERRUPT_RAW_STATUS_5: u32 = 0xD23;
/// `ARIZONA_BOOT_DONE_STS` in both.
pub const BOOT_DONE: u16 = 1 << 8;
/// Register 0x19: bit 0 set by the patch ([`Wm5102::boot`]) and kept through `/RESET`.
const REG_BOOT_MARK: u32 = 0x19;
/// What [`REG_SOFTWARE_RESET`] reads on a WM5102.
pub const DEVICE_ID: u16 = 0x5102;

/// `/RESET`, low holds the codec in reset (`.reset`, GPJ2(1)).
pub const RESET: Pin = gpio::GPJ2.pin(1);
/// `LDOENA`, high switches the codec's LDO1, its DCVDD, on (`.ldoena`, `GPIO_CODEC_LDO_EN`).
pub const LDO_ENABLE: Pin = gpio::GPJ1.pin(5);
/// The codec's interrupt line, `IRQ_EINT(21)`, high while active (`.irq_flags`).
pub const IRQ: Pin = gpio::GPJ1.pin(4);
/// The kernel asks for 10 MHz (`max_speed_hz`).
pub const BUS_MAX_HZ: u32 = 10_000_000;
/// Polls of [`REG_INTERRUPT_RAW_STATUS_5`], 1 ms apart (`arizona_wait_for_boot`).
const BOOT_POLLS: u32 = 5;

/// Why a codec operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// On the bus.
    Spi(spi::Error),
    /// The ID register read something else.
    WrongId(u16),
    /// `BOOT_DONE_STS` did not come up; the raw status read last.
    BootTimeout(u16),
    /// A register did not reach the value awaited in time.
    PollTimeout {
        /// The register.
        reg: u32,
        /// Its value, read last.
        value: u16,
    },
    /// No FLL, SYSCLK or AIF setting gives this rate.
    UnsupportedRate(u32),
    /// The speaker's thermal shutdown is set (raw status 3 as read).
    SpeakerShutdown(u16),
}

impl From<spi::Error> for Error {
    fn from(error: spi::Error) -> Self {
        Error::Spi(error)
    }
}

/// What [`Wm5102::power_up`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// The SPI bus clock, Hz.
    pub bus_hz: u32,
    /// [`REG_DEVICE_REVISION`], bits 0-7: 0 is rev A, 1 rev B and so on.
    pub revision: u8,
    /// Polls until `BOOT_DONE_STS`, 1 ms apart; 0 if it was not awaited (register 0x19 bit 0
    /// set: the codec booted and was patched before).
    pub boot_polls: u32,
}

/// The pins as they are: function, pull bits and level of `/RESET`, `LDOENA`, the interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pins {
    /// [`RESET`].
    pub reset: (u32, u32, bool),
    /// [`LDO_ENABLE`].
    pub ldo_enable: (u32, u32, bool),
    /// [`IRQ`].
    pub irq: (u32, u32, bool),
}

/// Reads the codec's pins, changing nothing.
pub fn pins() -> Pins {
    let state = |pin: Pin| (pin.function(), pin.pull_bits(), pin.read());
    Pins { reset: state(RESET), ldo_enable: state(LDO_ENABLE), irq: state(IRQ) }
}

/// The codec.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wm5102 {
    bus: Spi,
}

impl Default for Wm5102 {
    fn default() -> Self {
        Self::new()
    }
}

impl Wm5102 {
    /// The GT-I9500's codec, on [`spi::SPI2`].
    pub const fn new() -> Self {
        Self { bus: spi::SPI2 }
    }

    /// The bus it is on.
    pub const fn bus(&self) -> Spi {
        self.bus
    }

    /// Holds the codec in reset and switches its DCVDD off.
    pub fn power_down(&self) {
        RESET.set_output(false);
        LDO_ENABLE.set_output(false);
    }

    /// Sets the bus up, takes the codec through reset, checks its ID and waits for its boot.
    pub fn power_up(&self) -> Result<Info, Error> {
        let mct = Mct::new();
        let bus_hz = self.bus.init(spi::Mode::Mode0, BUS_MAX_HZ);
        IRQ.set_input(Pull::None);
        RESET.set_output(false);
        LDO_ENABLE.set_output(true);
        // LDO1's start-up on a WM5102 (`arizona_ldo_enable_time`).
        mct.delay_us(1500);
        RESET.write(true);
        mct.delay_ms(1);

        let id = self.read(REG_SOFTWARE_RESET)?;
        if id != DEVICE_ID {
            return Err(Error::WrongId(id));
        }
        let revision = self.read(REG_DEVICE_REVISION)? as u8;

        // `arizona_dev_init`: on a WM5102 whose register 0x19 still has bit 0 (the patch sets
        // it, and it outlives `/RESET`), the boot is not signalled again: no wait.
        if self.read(REG_BOOT_MARK)? & 1 != 0 {
            return Ok(Info { bus_hz, revision, boot_polls: 0 });
        }
        let mut raw = 0;
        for poll in 1..=BOOT_POLLS {
            raw = self.read(REG_INTERRUPT_RAW_STATUS_5)?;
            if raw & BOOT_DONE != 0 {
                self.write(REG_INTERRUPT_STATUS_5, BOOT_DONE)?;
                return Ok(Info { bus_hz, revision, boot_polls: poll });
            }
            mct.delay_ms(1);
        }
        Err(Error::BootTimeout(raw))
    }

    /// Reads register `reg`.
    pub fn read(&self, reg: u32) -> Result<u16, Error> {
        let a = (reg | 1 << 31).to_be_bytes();
        let tx = [a[0], a[1], a[2], a[3], 0, 0, 0, 0];
        let mut rx = [0; 8];
        self.bus.transfer(&tx, &mut rx)?;
        Ok(u16::from_be_bytes([rx[6], rx[7]]))
    }

    /// Writes `value` to register `reg`.
    pub fn write(&self, reg: u32, value: u16) -> Result<(), Error> {
        let a = (reg & !(1 << 31)).to_be_bytes();
        let v = value.to_be_bytes();
        let tx = [a[0], a[1], a[2], a[3], 0, 0, v[0], v[1]];
        let mut rx = [0; 8];
        self.bus.transfer(&tx, &mut rx)?;
        Ok(())
    }

    /// Reads `buffer.len()` registers from `first` on, one transfer each.
    pub fn read_many(&self, first: u32, buffer: &mut [u16]) -> Result<(), Error> {
        for (i, value) in buffer.iter_mut().enumerate() {
            *value = self.read(first + i as u32)?;
        }
        Ok(())
    }

    /// Sets the bits of `mask` in register `reg` to those of `value`.
    pub fn update(&self, reg: u32, mask: u16, value: u16) -> Result<(), Error> {
        let old = self.read(reg)?;
        let new = (old & !mask) | (value & mask);
        if new != old {
            self.write(reg, new)?;
        }
        Ok(())
    }

    /// Reads `reg` up to `polls` times, 1 ms apart, until its bits in `mask` equal `target`.
    /// Returns how many reads it took.
    fn poll(&self, reg: u32, mask: u16, target: u16, polls: u32) -> Result<u32, Error> {
        let mct = Mct::new();
        let mut value = 0;
        for poll in 1..=polls {
            value = self.read(reg)?;
            if value & mask == target {
                return Ok(poll);
            }
            mct.delay_ms(1);
        }
        Err(Error::PollTimeout { reg, value })
    }

    /// The rest of the codec's set-up after [`Wm5102::power_up`]; see the module's "Boot".
    pub fn boot(&self) -> Result<BootInfo, Error> {
        for &(reg, value) in PATCH_REV_B.iter().chain(PATCH_OUTPUT_POWER_4.iter()) {
            self.write(reg, value)?;
        }

        // `arizona_apply_hardware_patch`: the FLL and SYSCLK settings put back whatever happens.
        let fll = self.read(REG_FLL1_CONTROL_1)?;
        let sysclk = self.read(REG_SYSTEM_CLOCK_1)?;
        self.write(REG_FLL1_CONTROL_1, FLL1_ENA | FLL1_FREERUN)?;
        let fll_polls = self.poll(REG_INTERRUPT_RAW_STATUS_5, FLL1_CLOCK_OK, FLL1_CLOCK_OK, 25);
        let sequencer_polls = match fll_polls {
            Ok(_) => {
                self.write(REG_SYSTEM_CLOCK_1, HARDWARE_PATCH_SYSCLK)?;
                self.write(REG_WRITE_SEQUENCER_CTRL_0, WSEQ_ENA | WSEQ_START | HARDWARE_PATCH_SEQUENCE)?;
                let done = self.poll(REG_WRITE_SEQUENCER_CTRL_1, WSEQ_BUSY, 0, 5);
                if done.is_err() {
                    self.write(REG_WRITE_SEQUENCER_CTRL_0, WSEQ_ABORT)?;
                }
                self.write(REG_SYSTEM_CLOCK_1, sysclk)?;
                done
            }
            Err(error) => Err(error),
        };
        self.write(REG_FLL1_CONTROL_1, fll)?;
        let fll_polls = fll_polls?;
        let sequencer_polls = sequencer_polls?;

        // `arizona_init_fll` for FLL1 and FLL2.
        self.update(REG_FLL1_CONTROL_1, FLL1_FREERUN, 0)?;
        self.update(REG_FLL2_CONTROL_1, FLL1_FREERUN, 0)?;
        // The 32 kHz clock from MCLK2 (`ARIZONA_32KZ_MCLK2` - 1), on (`arizona_clk32k_enable`).
        self.update(REG_CLOCK_32K_1, CLK_32K_SRC_MASK, 1)?;
        self.update(REG_CLOCK_32K_1, CLK_32K_ENA, CLK_32K_ENA)?;
        // `wm5102_probe`: "SR2 fixed at 8kHz, SR3 fixed at 16kHz", "Latch volume update bits".
        self.update(REG_SAMPLE_RATE_2, SAMPLE_RATE_MASK, 0x11)?;
        self.update(REG_SAMPLE_RATE_3, SAMPLE_RATE_MASK, 0x12)?;
        for &reg in DAC_DIGITAL_VOLUMES.iter() {
            self.update(reg, DIGITAL_VU, DIGITAL_VU)?;
        }
        Ok(BootInfo { fll_polls, sequencer_polls, sequencer_ctrl_1: self.read(REG_WRITE_SEQUENCER_CTRL_1)? })
    }

    /// FLL1 from MCLK1 ([`MCLK1_HZ`]) to 512 times `rate`, then SYSCLK from it, on; waits for
    /// FLL1's clock to be good (up to 250 ms, as `arizona_enable_fll`). Returns the FLL1 setting
    /// and how many reads, 1 ms apart, the clock took.
    pub fn start_sysclk(&self, rate: u32) -> Result<(FllConfig, u32), Error> {
        let fs = if rate >= 192_000 { 256 } else { 512 };
        let sysclk_hz = rate * fs;
        let config = FllConfig::new(MCLK1_HZ, sysclk_hz).ok_or(Error::UnsupportedRate(sysclk_hz))?;
        let freq = sysclk_freq(sysclk_hz).ok_or(Error::UnsupportedRate(sysclk_hz))?;

        // Off first, SYSCLK then FLL1 (`adonisuniv_stop_sysclk`).
        self.update(REG_SYSTEM_CLOCK_1, SYSCLK_ENA, 0)?;
        self.update(REG_FLL1_CONTROL_1, FLL1_ENA, 0)?;

        // `arizona_enable_fll` given a SYNCCLK only: its setting goes into REFCLK's registers
        // (`arizona_apply_fll`), the synchroniser off, its bandwidth bit set.
        self.update(REG_FLL1_CONTROL_5, FLL1_OUTDIV_MASK, (config.outdiv as u16) << 1)?;
        self.update(REG_FLL1_CONTROL_3, 0xFFFF, config.theta as u16)?;
        self.update(REG_FLL1_CONTROL_4, 0xFFFF, config.lambda as u16)?;
        self.update(REG_FLL1_CONTROL_5, FLL1_FRATIO_MASK, (config.fratio as u16) << 8)?;
        self.update(
            REG_FLL1_CONTROL_6,
            FLL1_CLK_REF_DIV_MASK | FLL1_CLK_REF_SRC_MASK,
            (config.refdiv as u16) << 6 | CLK_SRC_MCLK1,
        )?;
        self.update(REG_FLL1_CONTROL_7, FLL1_GAIN_MASK, (config.gain as u16) << 2)?;
        self.update(REG_FLL1_CONTROL_2, FLL1_CTRL_UPD | FLL1_N_MASK, FLL1_CTRL_UPD | config.n as u16)?;
        self.update(REG_FLL1_SYNCHRONISER_1, FLL1_SYNC_ENA, 0)?;
        self.update(REG_FLL1_SYNCHRONISER_7, FLL1_SYNC_BW, FLL1_SYNC_BW)?;
        self.update(REG_FLL1_CONTROL_1, FLL1_ENA, FLL1_ENA)?;
        let polls = self.poll(REG_INTERRUPT_RAW_STATUS_5, FLL1_CLOCK_OK, FLL1_CLOCK_OK, 250)?;

        // `arizona_set_sysclk`; sample rate 1 as `arizona_hw_params_rate` sets it, which Linux
        // does before the "SYSCLK" supply widget sets the enable bit.
        let frac = if sysclk_hz % 6_144_000 != 0 { SYSCLK_FRAC } else { 0 };
        self.update(
            REG_SYSTEM_CLOCK_1,
            SYSCLK_FRAC | SYSCLK_FREQ_MASK | SYSCLK_SRC_MASK,
            frac | freq << 8 | CLK_SRC_FLL1,
        )?;
        self.update(REG_SAMPLE_RATE_1, SAMPLE_RATE_MASK, sample_rate_index(rate)?)?;
        self.update(REG_SYSTEM_CLOCK_1, SYSCLK_ENA, SYSCLK_ENA)?;
        // `wm5102_sysclk_ev` after SYSCLK powers up: the rev B patch, then `wm5102t_sysclk_pwr`
        // for a board with `wm5102t_output_pwr`.
        for &(reg, value) in PATCH_SYSCLK_REV_B.iter().chain(PATCH_SYSCLK_OUTPUT_POWER.iter()) {
            self.write(reg, value)?;
        }
        Ok((config, polls))
    }

    /// SYSCLK off, then FLL1.
    pub fn stop_sysclk(&self) -> Result<(), Error> {
        self.update(REG_SYSTEM_CLOCK_1, SYSCLK_ENA, 0)?;
        self.update(REG_FLL1_CONTROL_1, FLL1_ENA, 0)
    }

    /// AIF1 as clock master in I2S, `rate` frames per second of two `bits`-bit slots, from
    /// SYSCLK: `arizona_set_fmt` (I2S, BCLK and LRCLK masters, not inverted) and
    /// `arizona_hw_params`. Its channels are left as they were. Returns the BCLK rate.
    pub fn set_aif1(&self, rate: u32, bits: u16) -> Result<u32, Error> {
        let sample_rate = sample_rate_index(rate)?;
        let rates = if rate % 4000 != 0 { &BCLK_RATES_44K1 } else { &BCLK_RATES_48K };
        let target = rate * 2 * u32::from(bits);
        let bclk = rates.iter().position(|&r| r >= target && r % rate == 0).ok_or(Error::UnsupportedRate(rate))?;
        let lrclk = rates[bclk] / rate;

        // `arizona_set_fmt`.
        self.update(REG_AIF1_BCLK_CTRL, AIF1_BCLK_INV | AIF1_BCLK_MSTR, AIF1_BCLK_MSTR)?;
        self.update(REG_AIF1_TX_PIN_CTRL, AIF1_LRCLK_INV | AIF1_LRCLK_MSTR, AIF1_LRCLK_MSTR)?;
        self.update(REG_AIF1_RX_PIN_CTRL, AIF1_LRCLK_INV | AIF1_LRCLK_MSTR, AIF1_LRCLK_MSTR)?;
        self.update(REG_AIF1_FORMAT, AIF1_FMT_MASK, AIF1_FMT_I2S)?;

        // `arizona_hw_params`, the channels off meanwhile.
        let tx = self.read(REG_AIF1_TX_ENABLES)?;
        let rx = self.read(REG_AIF1_RX_ENABLES)?;
        self.update(REG_AIF1_TX_ENABLES, 0xFF, 0)?;
        self.update(REG_AIF1_RX_ENABLES, 0xFF, 0)?;
        // `arizona_wm5102_set_dac_comp` below 176.4 kHz, then `arizona_hw_params_rate`.
        self.write(REG_TEST_KEY, 0x3)?;
        self.write(REG_DAC_COMP_2, 0)?;
        self.write(REG_TEST_KEY, 0x0)?;
        self.update(REG_SAMPLE_RATE_1, SAMPLE_RATE_MASK, sample_rate)?;
        self.update(REG_AIF1_RATE_CTRL, AIF1_RATE_MASK, 0)?;
        self.update(REG_AIF1_BCLK_CTRL, AIF1_BCLK_FREQ_MASK, bclk as u16)?;
        self.update(REG_AIF1_TX_BCLK_RATE, AIF1_BCPF_MASK, lrclk as u16)?;
        self.update(REG_AIF1_RX_BCLK_RATE, AIF1_BCPF_MASK, lrclk as u16)?;
        let frame = bits << 8 | bits;
        self.update(REG_AIF1_FRAME_CTRL_1, AIF1_WL_MASK | AIF1_SLOT_LEN_MASK, frame)?;
        self.update(REG_AIF1_FRAME_CTRL_2, AIF1_WL_MASK | AIF1_SLOT_LEN_MASK, frame)?;
        self.update(REG_AIF1_TX_ENABLES, 0xFF, tx)?;
        self.update(REG_AIF1_RX_ENABLES, 0xFF, rx)?;
        Ok(rates[bclk])
    }

    /// Makes AIF1 drive BCLK and LRCLK while none of its channels is on (`AIF1_BCLK_FRC`,
    /// `AIF1TX_LRCLK_FRC`, `AIF1RX_LRCLK_FRC`), or only while one is.
    pub fn force_aif1_clocks(&self, on: bool) -> Result<(), Error> {
        let bit = |bit: u16| if on { bit } else { 0 };
        self.update(REG_AIF1_BCLK_CTRL, AIF1_BCLK_FRC, bit(AIF1_BCLK_FRC))?;
        self.update(REG_AIF1_TX_PIN_CTRL, AIF1_LRCLK_FRC, bit(AIF1_LRCLK_FRC))?;
        self.update(REG_AIF1_RX_PIN_CTRL, AIF1_LRCLK_FRC, bit(AIF1_LRCLK_FRC))
    }

    /// AIF1's receive channels 1 and 2 (left and right) into `output`'s mixers at `mix_db` dB
    /// (-32 to +12), the channels on. The headphones take left to HPOUT1L and right to HPOUT1R
    /// (`HPOUT1L Input 1`, `HPOUT1R Input 1`); the speaker is mono and takes both
    /// (`SPKOUTL Input 1` and `2`), summed.
    pub fn route_aif1(&self, output: Output, mix_db: i8) -> Result<(), Error> {
        let volume = mixer_volume(mix_db);
        match output {
            Output::Headphones => {
                self.write(REG_OUT1LMIX_INPUT_1_SOURCE, MIXER_SOURCE_AIF1RX1)?;
                self.write(REG_OUT1LMIX_INPUT_1_SOURCE + 1, volume)?;
                self.write(REG_OUT1RMIX_INPUT_1_SOURCE, MIXER_SOURCE_AIF1RX1 + 1)?;
                self.write(REG_OUT1RMIX_INPUT_1_SOURCE + 1, volume)?;
            }
            Output::Speaker => {
                self.write(REG_OUT4LMIX_INPUT_1_SOURCE, MIXER_SOURCE_AIF1RX1)?;
                self.write(REG_OUT4LMIX_INPUT_1_SOURCE + 1, volume)?;
                self.write(REG_OUT4LMIX_INPUT_1_SOURCE + 2, MIXER_SOURCE_AIF1RX1 + 1)?;
                self.write(REG_OUT4LMIX_INPUT_1_SOURCE + 3, volume)?;
            }
        }
        self.update(REG_AIF1_RX_ENABLES, AIF1RX1_ENA | AIF1RX2_ENA, AIF1RX1_ENA | AIF1RX2_ENA)
    }

    /// `output` on, at `volume`, unmuted; or muted and off.
    ///
    /// The speaker: `arizona_spk_ev`, which refuses while the thermal shutdown status is set.
    /// The headphones: `arizona_hp_ev` and `arizona_out_ev`, 17 ms for the output stage to
    /// settle after the enable.
    pub fn set_output(&self, output: Output, on: bool, volume: DigitalVolume) -> Result<(), Error> {
        if on {
            if output == Output::Speaker {
                let status = self.read(REG_INTERRUPT_RAW_STATUS_3)?;
                if status & SPK_SHUTDOWN != 0 {
                    return Err(Error::SpeakerShutdown(status));
                }
            }
            self.update(REG_OUTPUT_ENABLES_1, output.enables(), output.enables())?;
            if output == Output::Headphones {
                Mct::new().delay_us(HP_SETTLE_US);
            }
            self.set_volume(output, volume)?;
            self.set_mute(output, false)
        } else {
            self.set_mute(output, true)?;
            self.update(REG_OUTPUT_ENABLES_1, output.enables(), 0)
        }
    }

    /// `output`'s digital volume (`Speaker Digital Volume`, `HPOUT1 Digital Volume`), its mute
    /// left as it is. Both channels of the headphones are written, the update bit with the
    /// second, so they change together.
    pub fn set_volume(&self, output: Output, volume: DigitalVolume) -> Result<(), Error> {
        let regs = output.volume_registers();
        let last = regs.len() - 1;
        for (n, &reg) in regs.iter().enumerate() {
            let vu = if n == last { DIGITAL_VU } else { 0 };
            self.update(reg, DIGITAL_VU | OUT_VOLUME_MASK, vu | volume.code())?;
        }
        Ok(())
    }

    /// `output` muted or not (`Speaker Digital Switch`, `HPOUT1 Digital Switch`), its volume
    /// left as it is.
    pub fn set_mute(&self, output: Output, mute: bool) -> Result<(), Error> {
        let regs = output.volume_registers();
        let last = regs.len() - 1;
        for (n, &reg) in regs.iter().enumerate() {
            let vu = if n == last { DIGITAL_VU } else { 0 };
            self.update(reg, DIGITAL_VU | OUT_MUTE, vu | if mute { OUT_MUTE } else { 0 })?;
        }
        Ok(())
    }

    /// `output`'s registers, as read: output enables (0x400), its digital volumes (one or two),
    /// its mixers' first two inputs (source, volume, source, volume; the headphones' left then
    /// right), AIF1's receive enables (0x51A), raw status 3.
    pub fn output_registers(&self, output: Output) -> Result<OutputRegisters, Error> {
        let mut volumes = [0; 2];
        for (value, &reg) in volumes.iter_mut().zip(output.volume_registers()) {
            *value = self.read(reg)?;
        }
        let mut mixers = [0; 8];
        match output {
            Output::Headphones => {
                self.read_many(REG_OUT1LMIX_INPUT_1_SOURCE, &mut mixers[..4])?;
                self.read_many(REG_OUT1RMIX_INPUT_1_SOURCE, &mut mixers[4..])?;
            }
            Output::Speaker => self.read_many(REG_OUT4LMIX_INPUT_1_SOURCE, &mut mixers[..4])?,
        }
        Ok(OutputRegisters {
            enables: self.read(REG_OUTPUT_ENABLES_1)?,
            volumes,
            mixers,
            aif1_rx_enables: self.read(REG_AIF1_RX_ENABLES)?,
            raw_status_3: self.read(REG_INTERRUPT_RAW_STATUS_3)?,
        })
    }

    /// The clocking registers and status, as read.
    pub fn clocks(&self) -> Result<Clocks, Error> {
        let mut fll1 = [0; 7];
        self.read_many(REG_FLL1_CONTROL_1, &mut fll1[..6])?;
        fll1[6] = self.read(REG_FLL1_CONTROL_7)?;
        let mut aif1 = [0; 9];
        self.read_many(REG_AIF1_BCLK_CTRL, &mut aif1)?;
        Ok(Clocks {
            clock_32k: self.read(REG_CLOCK_32K_1)?,
            system_clock: self.read(REG_SYSTEM_CLOCK_1)?,
            sample_rate_1: self.read(REG_SAMPLE_RATE_1)?,
            sample_rate_1_status: self.read(REG_SAMPLE_RATE_1_STATUS)?,
            fll1,
            aif1,
            raw_status_3: self.read(REG_INTERRUPT_RAW_STATUS_3)?,
            raw_status_5: self.read(REG_INTERRUPT_RAW_STATUS_5)?,
        })
    }
}

/// What [`Wm5102::boot`] saw.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootInfo {
    /// Reads, 1 ms apart, until FLL1 free-running gave a good clock.
    pub fll_polls: u32,
    /// Reads, 1 ms apart, until the write sequencer finished the hardware patch.
    pub sequencer_polls: u32,
    /// `WRITE_SEQUENCER_CTRL_1` (0x17) afterwards.
    pub sequencer_ctrl_1: u16,
}

/// The codec's clocking, as read by [`Wm5102::clocks`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clocks {
    /// `CLOCK_32K_1` (0x100): bit 6 on, bits 0-1 the source (1 MCLK2).
    pub clock_32k: u16,
    /// `SYSTEM_CLOCK_1` (0x101): bit 6 on, bits 8-10 the rate, bits 0-3 the source (4 FLL1).
    pub system_clock: u16,
    /// `SAMPLE_RATE_1` (0x102).
    pub sample_rate_1: u16,
    /// `SAMPLE_RATE_1_STATUS` (0x10A): the rate the codec runs at.
    pub sample_rate_1_status: u16,
    /// FLL1's control registers 1-6 (0x171-0x176) and 7 (0x179).
    pub fll1: [u16; 7],
    /// AIF1's registers 0x500-0x508.
    pub aif1: [u16; 9],
    /// `INTERRUPT_RAW_STATUS_3` (0xD21): FLL1 locked bit 2, clock generator error bit 1,
    /// overclocked bit 5, underclocked bit 6.
    pub raw_status_3: u16,
    /// `INTERRUPT_RAW_STATUS_5` (0xD23): FLL1's clock good bit 0, boot done bit 8.
    pub raw_status_5: u16,
}

impl Clocks {
    /// FLL1 locked to its reference.
    pub const fn fll1_locked(&self) -> bool {
        self.raw_status_3 & FLL1_LOCK != 0
    }

    /// FLL1's output good.
    pub const fn fll1_clock_ok(&self) -> bool {
        self.raw_status_5 & FLL1_CLOCK_OK != 0
    }
}

/// The SoC's side of MCLK1: the crystal out on `CLKOUT` ([`pmu::set_clkout`]) with the pad's
/// drive raised as `exynos5_audio_set_mclk` does (0x4 into `GPIO_LB` + 0x16C); or `CLKOUT` off.
pub fn enable_mclk(on: bool) {
    if on {
        mmio::write(soc::GPIO_LB_BASE + MCLK_DRIVE_OFFSET, MCLK_DRIVE);
        pmu::set_clkout(Some(pmu::CLKOUT_XXTI));
    } else {
        pmu::set_clkout(None);
    }
}

/// The MCLK pad's drive register (`GPIO_LB` + 0x16C), as read.
pub fn mclk_drive() -> u32 {
    mmio::read(soc::GPIO_LB_BASE + MCLK_DRIVE_OFFSET)
}

/// One FLL setting: `Fout = Fref / 2^refdiv × ratio(fratio) × (n + theta / lambda) / outdiv`
/// (`struct arizona_fll_cfg`; `vco_mult` 1, as `wm5102_probe` sets).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FllConfig {
    /// Integer part of the multiplier.
    pub n: u32,
    /// Fractional part's numerator.
    pub theta: u32,
    /// Fractional part's denominator.
    pub lambda: u32,
    /// The reference is divided by 2 to this power.
    pub refdiv: u32,
    /// The VCO is divided by this for the output.
    pub outdiv: u32,
    /// `FLL1_FRATIO`'s field.
    pub fratio: u32,
    /// `FLL1_GAIN`'s field.
    pub gain: u32,
}

impl FllConfig {
    /// `arizona_calc_fll`: the setting for `fout` from `fref`, or `None` if there is none.
    pub const fn new(fref: u32, fout: u32) -> Option<Self> {
        // The reference at most 13.5 MHz.
        let mut refdiv = 0;
        let mut fref = fref;
        while fref > 13_500_000 {
            fref /= 2;
            refdiv += 1;
            if refdiv > 3 {
                return None;
            }
        }
        // The VCO at 90 MHz or more.
        let mut outdiv = 1;
        while (fout as u64) * (outdiv as u64) < 90_000_000 {
            outdiv += 1;
            if outdiv > 7 {
                return None;
            }
        }
        let target = fout * outdiv;
        let (fratio, ratio) = if fref <= 64_000 {
            (4, 16)
        } else if fref <= 128_000 {
            (3, 8)
        } else if fref <= 256_000 {
            (2, 4)
        } else if fref <= 1_000_000 {
            (1, 2)
        } else {
            (0, 1)
        };
        let gain = if fref <= 256_000 {
            0
        } else if fref <= 1_000_000 {
            2
        } else {
            4
        };
        let step = ratio * fref;
        let n = target / step;
        let (mut theta, mut lambda) = if target % step != 0 {
            let g = gcd(target, step);
            ((target - n * step) / g, step / g)
        } else {
            (0, 0)
        };
        while lambda >= 1 << 16 {
            theta >>= 1;
            lambda >>= 1;
        }
        Some(Self { n, theta, lambda, refdiv, outdiv, fratio, gain })
    }
}

const fn gcd(mut a: u32, mut b: u32) -> u32 {
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    a
}

/// `SAMPLE_RATE_n` for a rate (`arizona_hw_params_rate`).
fn sample_rate_index(rate: u32) -> Result<u16, Error> {
    match SAMPLE_RATES.iter().position(|&r| r == rate) {
        Some(index) if rate != 0 => Ok(index as u16),
        _ => Err(Error::UnsupportedRate(rate)),
    }
}

/// `SYSCLK_FREQ` for a SYSCLK rate (`arizona_set_sysclk`): 6.144 or 5.6448 MHz times 1, 2, 4,
/// 8, 12, 16 or 24.
const fn sysclk_freq(hz: u32) -> Option<u16> {
    let base = if hz % 6_144_000 == 0 { 6_144_000 } else { 5_644_800 };
    if hz % base != 0 {
        return None;
    }
    match hz / base {
        1 => Some(0),
        2 => Some(1),
        4 => Some(2),
        8 => Some(3),
        12 => Some(4),
        16 => Some(5),
        24 => Some(6),
        _ => None,
    }
}

/// The board's MCLK1, the SoC's crystal (`ADONISUNIV_DEFAULT_MCLK1`).
pub const MCLK1_HZ: u32 = soc::FIN_HZ;
/// `exynos5_audio_set_mclk`: "Change MCLK drive strength".
const MCLK_DRIVE_OFFSET: usize = 0x16C;
const MCLK_DRIVE: u32 = 0x4;

/// `arizona_sr_vals`: `SAMPLE_RATE_n` holds the index of the rate (0 and 8 unused).
const SAMPLE_RATES: [u32; 24] = [
    0, 12000, 24000, 48000, 96000, 192000, 384000, 768000, 0, 11025, 22050, 44100, 88200, 176400, 352800, 705600, 4000,
    8000, 16000, 32000, 64000, 128000, 256000, 512000,
];
/// `arizona_48k_bclk_rates`: `AIF1_BCLK_FREQ` holds the index (0 unused).
const BCLK_RATES_48K: [u32; 19] = [
    0, 48000, 64000, 96000, 128000, 192000, 256000, 384000, 512000, 768000, 1024000, 1536000, 2048000, 3072000,
    4096000, 6144000, 8192000, 12288000, 24576000,
];
/// `arizona_44k1_bclk_rates`.
const BCLK_RATES_44K1: [u32; 19] = [
    0, 44100, 58800, 88200, 117600, 177640, 235200, 352800, 470400, 705600, 940800, 1411200, 1881600, 2822400, 3763200,
    5644800, 7526400, 11289600, 22579200,
];

/// `wm5102_revb_patch` (`wm5102-tables.c`).
const PATCH_REV_B: [(u32, u16); 17] = [
    (0x19, 0x0001),
    (0x80, 0x0003),
    (0x81, 0xE022),
    (0x410, 0x6080),
    (0x418, 0xA080),
    (0x420, 0xA080),
    (0x428, 0xE000),
    (0x442, 0x3F0A),
    (0x443, 0xDC1F),
    (0x4B0, 0x0066),
    (0x458, 0x000B),
    (0x212, 0x0000),
    (0x171, 0x0000),
    (0x35E, 0x000C),
    (0x2D4, 0x0000),
    (0x4DC, 0x0900),
    (0x80, 0x0000),
];
/// `wm5102t_pwr_4`, for the board's `wm5102t_output_pwr` = 4.
const PATCH_OUTPUT_POWER_4: [(u32, u16); 15] = [
    (0x462, 0xC00),
    (0x464, 0xC00),
    (0x466, 0xC00),
    (0x468, 0xC00),
    (0x46A, 0xC00),
    (0x46C, 0xC00),
    (0x46E, 0xC00),
    (0x470, 0xC00),
    (0x472, 0xC00),
    (0x474, 0xC00),
    (0x476, 0xC00),
    (0x478, 0xC00),
    (0x47A, 0xC00),
    (0x47C, 0xC00),
    (0x47E, 0xC00),
];
/// `wm5102_sysclk_revb_patch`, written each time SYSCLK comes on (`wm5102_sysclk_ev`).
const PATCH_SYSCLK_REV_B: [(u32, u16); 4] = [(0x3081, 0x08FE), (0x3083, 0x00ED), (0x30C1, 0x08FE), (0x30C3, 0x00ED)];
/// `wm5102t_sysclk_pwr`, after it.
const PATCH_SYSCLK_OUTPUT_POWER: [(u32, u16); 3] = [(0x3125, 0x0A03), (0x3127, 0x0A03), (0x3129, 0x0A03)];
/// `wm5102_digital_vu`:`ARIZONA_DAC_DIGITAL_VOLUME_1L`..`5R`.
const DAC_DIGITAL_VOLUMES: [u32; 10] = [0x411, 0x415, 0x419, 0x41D, 0x421, 0x425, 0x429, 0x42D, 0x431, 0x435];
/// `WM5102_DIG_VU`.
const DIGITAL_VU: u16 = 0x0200;
/// The hardware patch's SYSCLK (FLL1, on) and the write sequence it runs.
const HARDWARE_PATCH_SYSCLK: u16 = 0x0144;
const HARDWARE_PATCH_SEQUENCE: u16 = 160;
/// The register the patches and `arizona_wm5102_set_dac_comp` write 3 to before their writes
/// and 0 after.
const REG_TEST_KEY: u32 = 0x80;

const REG_WRITE_SEQUENCER_CTRL_0: u32 = 0x16;
const REG_WRITE_SEQUENCER_CTRL_1: u32 = 0x17;
const WSEQ_ABORT: u16 = 0x0800;
const WSEQ_START: u16 = 0x0400;
const WSEQ_ENA: u16 = 0x0200;
const WSEQ_BUSY: u16 = 0x0200;
const REG_CLOCK_32K_1: u32 = 0x100;
const CLK_32K_ENA: u16 = 0x0040;
const CLK_32K_SRC_MASK: u16 = 0x0003;
const REG_SYSTEM_CLOCK_1: u32 = 0x101;
const SYSCLK_FRAC: u16 = 0x8000;
const SYSCLK_FREQ_MASK: u16 = 0x0700;
const SYSCLK_ENA: u16 = 0x0040;
const SYSCLK_SRC_MASK: u16 = 0x000F;
const REG_SAMPLE_RATE_1: u32 = 0x102;
const REG_SAMPLE_RATE_2: u32 = 0x103;
const REG_SAMPLE_RATE_3: u32 = 0x104;
const REG_SAMPLE_RATE_1_STATUS: u32 = 0x10A;
const SAMPLE_RATE_MASK: u16 = 0x001F;
/// `ARIZONA_CLK_SRC_MCLK1`, `ARIZONA_CLK_SRC_FLL1`.
const CLK_SRC_MCLK1: u16 = 0x0;
const CLK_SRC_FLL1: u16 = 0x4;
const REG_FLL1_CONTROL_1: u32 = 0x171;
const REG_FLL1_CONTROL_2: u32 = 0x172;
const REG_FLL1_CONTROL_3: u32 = 0x173;
const REG_FLL1_CONTROL_4: u32 = 0x174;
const REG_FLL1_CONTROL_5: u32 = 0x175;
const REG_FLL1_CONTROL_6: u32 = 0x176;
const REG_FLL1_CONTROL_7: u32 = 0x179;
const REG_FLL1_SYNCHRONISER_1: u32 = 0x181;
const REG_FLL1_SYNCHRONISER_7: u32 = 0x187;
const REG_FLL2_CONTROL_1: u32 = 0x191;
const FLL1_FREERUN: u16 = 0x0002;
const FLL1_ENA: u16 = 0x0001;
const FLL1_CTRL_UPD: u16 = 0x8000;
const FLL1_N_MASK: u16 = 0x03FF;
const FLL1_FRATIO_MASK: u16 = 0x0700;
const FLL1_OUTDIV_MASK: u16 = 0x000E;
const FLL1_CLK_REF_DIV_MASK: u16 = 0x00C0;
const FLL1_CLK_REF_SRC_MASK: u16 = 0x000F;
const FLL1_GAIN_MASK: u16 = 0x003C;
const FLL1_SYNC_ENA: u16 = 0x0001;
const FLL1_SYNC_BW: u16 = 0x0001;
const REG_DAC_COMP_2: u32 = 0x4DD;
const REG_AIF1_BCLK_CTRL: u32 = 0x500;
const REG_AIF1_TX_PIN_CTRL: u32 = 0x501;
const REG_AIF1_RX_PIN_CTRL: u32 = 0x502;
const REG_AIF1_RATE_CTRL: u32 = 0x503;
const REG_AIF1_FORMAT: u32 = 0x504;
const REG_AIF1_TX_BCLK_RATE: u32 = 0x505;
const REG_AIF1_RX_BCLK_RATE: u32 = 0x506;
const REG_AIF1_FRAME_CTRL_1: u32 = 0x507;
const REG_AIF1_FRAME_CTRL_2: u32 = 0x508;
const REG_AIF1_TX_ENABLES: u32 = 0x519;
const REG_AIF1_RX_ENABLES: u32 = 0x51A;
const AIF1_BCLK_INV: u16 = 0x0080;
const AIF1_BCLK_FRC: u16 = 0x0040;
const AIF1_BCLK_MSTR: u16 = 0x0020;
const AIF1_BCLK_FREQ_MASK: u16 = 0x001F;
/// Bits alike in the TX and RX pin registers.
const AIF1_LRCLK_INV: u16 = 0x0004;
const AIF1_LRCLK_FRC: u16 = 0x0002;
const AIF1_LRCLK_MSTR: u16 = 0x0001;
const AIF1_RATE_MASK: u16 = 0x7800;
const AIF1_FMT_MASK: u16 = 0x0007;
/// `arizona_set_fmt`: `SND_SOC_DAIFMT_I2S` is mode 2.
const AIF1_FMT_I2S: u16 = 2;
const AIF1_BCPF_MASK: u16 = 0x1FFF;
const AIF1_WL_MASK: u16 = 0x3F00;
const AIF1_SLOT_LEN_MASK: u16 = 0x00FF;
const REG_INTERRUPT_RAW_STATUS_3: u32 = 0xD21;
const FLL1_LOCK: u16 = 0x0004;
const FLL1_CLOCK_OK: u16 = 0x0001;
/// `ARIZONA_SPK_SHUTDOWN_STS` in raw status 3.
const SPK_SHUTDOWN: u16 = 0x4000;
const REG_OUTPUT_ENABLES_1: u32 = 0x400;
const OUT4L_ENA: u16 = 0x0080;
/// `ARIZONA_OUT1L_ENA`, `ARIZONA_OUT1R_ENA`.
const OUT1L_ENA: u16 = 0x0002;
const OUT1R_ENA: u16 = 0x0001;
const REG_DAC_DIGITAL_VOLUME_1L: u32 = 0x411;
const REG_DAC_DIGITAL_VOLUME_1R: u32 = 0x415;
const REG_DAC_DIGITAL_VOLUME_4L: u32 = 0x429;
/// `ARIZONA_OUT4L_MUTE`, and the other outputs' alike.
const OUT_MUTE: u16 = 0x0100;
/// `ARIZONA_OUT4L_VOL_MASK`, and the other outputs' alike.
const OUT_VOLUME_MASK: u16 = 0x00FF;
/// `ARIZONA_OUT1LMIX_INPUT_1_SOURCE`, `ARIZONA_OUT1RMIX_INPUT_1_SOURCE`.
const REG_OUT1LMIX_INPUT_1_SOURCE: u32 = 0x680;
const REG_OUT1RMIX_INPUT_1_SOURCE: u32 = 0x688;
/// `arizona_out_ev`: `msleep(17)` after OUT1-3 come on.
const HP_SETTLE_US: u64 = 17_000;

/// One of the codec's outputs the phone uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Output {
    /// HPOUT1 (OUT1L and OUT1R), the headset jack.
    Headphones,
    /// SPKOUTL (OUT4L), the codec's class-D amplifier on the bottom speaker.
    Speaker,
}

impl Output {
    fn enables(self) -> u16 {
        match self {
            Self::Headphones => OUT1L_ENA | OUT1R_ENA,
            Self::Speaker => OUT4L_ENA,
        }
    }

    fn volume_registers(self) -> &'static [u32] {
        match self {
            Self::Headphones => &[REG_DAC_DIGITAL_VOLUME_1L, REG_DAC_DIGITAL_VOLUME_1R],
            Self::Speaker => &[REG_DAC_DIGITAL_VOLUME_4L],
        }
    }
}

/// An output's registers as read, [`Wm5102::output_registers`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OutputRegisters {
    /// `OUTPUT_ENABLES_1` (0x400).
    pub enables: u16,
    /// The digital volumes: the speaker's in the first, the headphones' left and right.
    pub volumes: [u16; 2],
    /// The mixers' first two inputs, source then volume: the speaker's in the first four, the
    /// headphones' left in the first four, right in the last.
    pub mixers: [u16; 8],
    /// `AIF1_RX_ENABLES` (0x51A).
    pub aif1_rx_enables: u16,
    /// Raw status 3 (0xD21), with the speaker's thermal bits and `UNDERCLOCKED_STS`.
    pub raw_status_3: u16,
}
/// `ARIZONA_OUT4LMIX_INPUT_1_SOURCE`; input 1's volume follows, then input 2's source and
/// volume.
const REG_OUT4LMIX_INPUT_1_SOURCE: u32 = 0x6B0;
/// `arizona_mixer_values` of "AIF1RX1"; AIF1RX2 is the next.
const MIXER_SOURCE_AIF1RX1: u16 = 0x20;
const AIF1RX1_ENA: u16 = 0x0001;
const AIF1RX2_ENA: u16 = 0x0002;

/// A mixer input's volume register for `db` dB (`arizona_mixer_tlv`: -32 dB at field 0x20, 1 dB
/// a step, up to +12 dB at 0x50; the field in bits 1-7).
const fn mixer_volume(db: i8) -> u16 {
    let db = if db < -32 {
        -32
    } else if db > 12 {
        12
    } else {
        db
    };
    ((0x40 + db as i16) as u16) << 1
}

/// An output's digital volume: -64 dB plus 0.5 dB a step, 0 to 0xBF (+31.5 dB); 0x80 is 0 dB
/// (`digital_tlv` in `wm5102.c`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DigitalVolume(u8);

impl DigitalVolume {
    /// 0 dB.
    pub const UNITY: Self = Self(0x80);

    /// The volume nearest `half_db` half-decibels, from -128 (-64 dB) to +63 (+31.5 dB).
    pub const fn from_half_db(half_db: i16) -> Self {
        let code = 0x80 + half_db;
        Self(if code < 0 {
            0
        } else if code > 0xBF {
            0xBF
        } else {
            code as u8
        })
    }

    /// Its register code.
    pub const fn code(self) -> u16 {
        self.0 as u16
    }

    /// Its level in half-decibels.
    pub const fn half_db(self) -> i16 {
        self.0 as i16 - 0x80
    }
}
