//! Brings the WM5102 audio codec up over SPI2 ([`Wm5102`]) and starts its clocks.
//!
//! At start: SPI2, its clock, the codec's pins, `CLKOUT` and the audio power domain as SBOOT
//! left them, then the codec from reset to AIF1 clocking out 48 kHz I2S: [`Wm5102::power_up`],
//! [`Wm5102::boot`], MCLK1 on ([`wm5102::enable_mclk`]), [`Wm5102::start_sysclk`] and
//! [`Wm5102::set_aif1`]. Then the clocks are forced out and I2S0's pins (GPZ, in the audio
//! power domain, switched on for it) are sampled to count BCLK's and LRCLK's edges. Then the
//! Audience ES325, which sits in the data lines between I2S0 and the codec, booted into
//! passthrough ([`Es325`], its firmware from `firmware/audio/`), the speaker path
//! ([`Wm5102::route_aif1`], [`Wm5102::set_output`]), the audio subsystem's clocks and I2S0 as
//! slave, a 1 kHz tone for 2 s with the CPU keeping I2S0's FIFO full, and one for 5 s by DMA.
//!
//! Keys: `t` the CPU's tone again, `y` the DMA tone, `L` `R` on one channel only, `e` speaker or
//! headphones, `+` `-` the volume by 3 dB and `u` mute (also while a DMA tone plays), `a` halves
//! the tone's amplitude (back to -6 dBFS below 1000), `b` loops AIF1 back to I2S0's receiver,
//! `w` the ES325 again, `v` the PMIC's LDOs, `p` all of the bring-up again, `o` power down, `c`
//! MCLK1 off or on and SYSCLK restarted (FLL1 should only lock with it on), `k` the clocking
//! registers, `f` the forced AIF1 clocks off or on, `g` samples the pins, `i` ID and revision,
//! `m` dumps registers 0x00-0x1F, `s` the state, `q REG` reads a register and `x REG VALUE`
//! writes one (hex, ended by Enter), `r` restarts, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::audss;
use exynos_5410_rs::drivers::es325::{self, Es325};
use exynos_5410_rs::drivers::gpio::{self, Pull};
use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::i2s::{I2S0, IdmaBuffer, SINE_48, frame};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::S2mps11;
use exynos_5410_rs::drivers::wdt;
use exynos_5410_rs::drivers::wm5102::{self, DigitalVolume, FllConfig, Output, Wm5102};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// The codec's supplies, `vcc_1.8v_ap` (`board-universal5410-pmic-sec.c`).
const LDO_CODEC: u8 = 2;
const RATE: u32 = 48_000;
const BITS: u16 = 16;
/// How long the pins are sampled, ms.
const SAMPLE_MS: u64 = 20;
/// The speaker's digital volume at start: -6 dB.
const START_VOLUME_HALF_DB: i16 = -12;
/// The headphones' at start: -20 dB.
const START_HP_VOLUME_HALF_DB: i16 = -40;
/// The IDMA's ring: 4096 frames (85 ms) at the start of the audio subsystem's RAM.
const RING: IdmaBuffer = IdmaBuffer::new(0, 4096);
/// Where the level flag is set, every this many frames.
const PERIOD_FRAMES: u32 = 1024;
/// How long the CPU leaves the ring between refills, µs (20 ms, 960 frames).
const REFILL_US: u64 = 20_000;
/// Frames left unwritten just behind the IDMA's position.
const REFILL_MARGIN: u64 = 16;
/// How long a DMA tone plays, ms.
const DMA_TONE_MS: u64 = 5000;
/// The tone's amplitude at start, of 32767: -6 dBFS.
const TONE_AMPLITUDE: i32 = 16384;
/// How long a tone plays, ms.
const TONE_MS: u64 = 2000;
/// At most this many frames written without the FIFO filling.
const FILL_LIMIT: u32 = 256;
/// The watchdog's timeout, ms: a hang restarts the phone.
const WATCHDOG_MS: u32 = 30_000;

fn print_state(label: &str, codec: &Wm5102) {
    println!("{}:", label);
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    match pmic.ldo(LDO_CODEC) {
        Ok(ldo) => println!("  LDO{} {:#04x} {:?} {} mV", ldo.number, ldo.raw, ldo.mode, ldo.millivolts),
        Err(error) => println!("  LDO{} read failed: {:?}", LDO_CODEC, error),
    }
    let spi = codec.bus().registers();
    println!(
        "  SPI2 CH_CFG {:#010x} MODE_CFG {:#010x} STATUS {:#010x}; sclk_spi2 source {} ratio {} pre-ratio {} -> bus {} Hz",
        spi.ch_cfg, spi.mode_cfg, spi.status, spi.clock_source, spi.clock_ratio, spi.clock_pre_ratio, spi.bus_hz
    );
    let pins = wm5102::pins();
    println!("  /RESET {:?}  LDOENA {:?}  IRQ {:?}  (function, pull, level)", pins.reset, pins.ldo_enable, pins.irq);
    println!("  PMU_DEBUG (CLKOUT) {:#010x}, MCLK drive {:#010x}", pmu::clkout(), wm5102::mclk_drive());
    println!("  audio power domain {:x?}", audss::power());
}

fn print_clocks(codec: &Wm5102) {
    match codec.clocks() {
        Ok(c) => {
            println!(
                "  32K {:#06x} SYSCLK {:#06x} SR1 {:#06x} SR1 status {:#06x}",
                c.clock_32k, c.system_clock, c.sample_rate_1, c.sample_rate_1_status
            );
            println!("  FLL1 0x171-0x176,0x179 {:04x?}", c.fll1);
            println!("  AIF1 0x500-0x508 {:04x?}", c.aif1);
            println!(
                "  raw status 3 {:#06x} 5 {:#06x}: FLL1 locked {} clock ok {}",
                c.raw_status_3,
                c.raw_status_5,
                c.fll1_locked(),
                c.fll1_clock_ok()
            );
        }
        Err(error) => println!("  read failed: {:?}", error),
    }
}

fn dump(codec: &Wm5102) {
    let mut values = [0u16; 0x20];
    match codec.read_many(0, &mut values) {
        Ok(()) => {
            for (row, chunk) in values.chunks(8).enumerate() {
                println!("  {:#05x}: {:04x?}", row * 8, chunk);
            }
        }
        Err(error) => println!("  read failed: {:?}", error),
    }
}

fn start_sysclk(codec: &Wm5102, mct: &Mct) {
    let begin = mct.micros();
    let result = codec.start_sysclk(RATE);
    println!("start_sysclk({}) in {} us: {:?}", RATE, mct.micros() - begin, result);
}

/// From reset to AIF1 clocking out.
fn bring_up(codec: &Wm5102, mct: &Mct) {
    let begin = mct.micros();
    let result = codec.power_up();
    println!("power_up in {} us: {:?}", mct.micros() - begin, result);
    if result.is_err() {
        return;
    }
    let begin = mct.micros();
    let result = codec.boot();
    println!("boot in {} us: {:?}", mct.micros() - begin, result);
    if result.is_err() {
        return;
    }
    wm5102::enable_mclk(true);
    println!("MCLK1 on: PMU_DEBUG {:#010x}", pmu::clkout());
    start_sysclk(codec, mct);
    println!("set_aif1({}, {}): BCLK {:?} Hz", RATE, BITS, codec.set_aif1(RATE, BITS));
    print_clocks(codec);
}

/// Sends `source` (a codec mixer source: 4 the tone generator, 0x20 AIF1RX1) back out on AIF1
/// TX1 and receives it on I2S0 while the IDMA plays a 1 kHz sine: whether the codec hears what
/// I2S0 sends, and I2S0 what the codec sends. `channels` picks the sine's channels, to see
/// which half of a frame reaches AIF1RX1 (0x20) and AIF1RX2 (0x21).
fn loopback(codec: &Wm5102, mct: &Mct, source: u16, channels: Channels) {
    let setup = [(0x700, source), (0x701, 0x80), (0x519, 1), (0x20, u16::from(source == 4))];
    for (reg, value) in setup {
        if let Err(error) = codec.write(reg, value) {
            println!("write {:#x}: {:?}", reg, error);
        }
    }
    let mut tone = Tone { index: 0, amplitude: TONE_AMPLITUDE, channels };
    for n in 0..RING.frames() {
        RING.write(n, tone.next());
    }
    I2S0.init_slave_tx();
    I2S0.start_idma(&RING, PERIOD_FRAMES);
    I2S0.set_rx(true);
    let mut window = [0u32; 24];
    let (mut count, mut nonzero) = (0u32, 0u32);
    let (mut min, mut max) = ([i16::MAX; 2], [i16::MIN; 2]);
    let end = mct.micros() + 50_000;
    while mct.micros() < end {
        if let Some(frame) = I2S0.try_read() {
            if let Some(slot) = window.get_mut(count.wrapping_sub(2400) as usize) {
                *slot = frame;
            }
            for (half, sample) in [frame as u16 as i16, (frame >> 16) as u16 as i16].into_iter().enumerate() {
                min[half] = min[half].min(sample);
                max[half] = max[half].max(sample);
            }
            nonzero += u32::from(frame != 0);
            count += 1;
        }
    }
    let (edges, ones, samples) = gpz_edges(mct);
    println!("  GPZ(0-6), {} samples: edges {:?}, high {:?}", samples, edges, ones);
    I2S0.set_rx(false);
    I2S0.stop_idma();
    for (reg, value) in [(0x20, 0), (0x519, 0), (0x700, 0)] {
        let _ = codec.write(reg, value);
    }
    println!(
        "loopback of source {:#x}, {:?} sent: {} frames in 50 ms, {} not zero, left {}..{}, right {}..{}; frames 2400-2423 {:08x?}",
        source, channels, count, nonzero, min[0], max[0], min[1], max[1], window
    );
}

/// GPZ(0-6)'s levels read for [`SAMPLE_MS`], their functions left as they are: edges and
/// samples read high for each, and how many samples.
fn gpz_edges(mct: &Mct) -> ([u32; 7], [u32; 7], u32) {
    let mut edges = [0u32; 7];
    let mut ones = [0u32; 7];
    let mut samples = 0u32;
    let mut last = gpio::GPZ.levels();
    let end = mct.micros() + SAMPLE_MS * 1000;
    while mct.micros() < end {
        for _ in 0..64 {
            let levels = gpio::GPZ.levels();
            let changed = levels ^ last;
            for n in 0..7 {
                edges[n] += (changed >> n) & 1;
                ones[n] += (levels >> n) & 1;
            }
            last = levels;
        }
        samples += 64;
    }
    (edges, ones, samples)
}

fn sample_pins(mct: &Mct) {
    if !audss::power().is_on() {
        println!("audio power domain on: {:x?}", audss::set_power(true));
    }
    if !audss::power().is_on() {
        return;
    }
    for n in 0..7 {
        gpio::GPZ.pin(n).set_input(Pull::None);
    }
    let mut edges = [0u32; 7];
    let mut samples = 0u32;
    let mut last = gpio::GPZ.levels();
    let begin = mct.micros();
    let end = begin + SAMPLE_MS * 1000;
    let mut now = begin;
    while now < end {
        for _ in 0..64 {
            let levels = gpio::GPZ.levels();
            let changed = levels ^ last;
            for (n, count) in edges.iter_mut().enumerate() {
                *count += (changed >> n) & 1;
            }
            last = levels;
        }
        samples += 64;
        now = mct.micros();
        wdt::feed();
    }
    let us = now - begin;
    println!("GPZ over {} us, {} samples ({} per ms):", us, samples, samples as u64 * 1000 / us);
    for (n, &count) in edges.iter().enumerate() {
        // Two edges a period.
        println!("  GPZ({}) {} edges, {} Hz", n, count, count as u64 * 500_000 / us);
    }
}

/// Reads hex numbers separated by spaces up to Enter, echoing; at most `N`.
fn read_hex<const N: usize>(uart: &exynos_5410_rs::drivers::uart::Uart) -> ([u32; N], usize) {
    let mut values = [0u32; N];
    let mut count = 0;
    let mut in_number = false;
    loop {
        let byte = uart.read_byte();
        uart.write_byte(byte);
        let digit = (byte as char).to_digit(16);
        match digit {
            Some(d) if count < N => {
                values[count] = values[count] << 4 | d;
                in_number = true;
            }
            _ => {
                if in_number {
                    count += 1;
                    in_number = false;
                }
                if byte == b'\r' || byte == b'\n' {
                    println!();
                    return (values, count);
                }
            }
        }
    }
}

/// The ES325's firmware, from the ignored `firmware/audio/` (empty if it was not there).
static ES325_FIRMWARE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/es325_fw.bin"));

/// The ES325 booted and set to pass I2S0's and the codec's data through.
fn es325_setup(mct: &Mct) {
    let chip = Es325::new();
    println!("ES325 init (LDO{} on at {} mV): {:?}", es325::LDO, es325::LDO_MILLIVOLTS, chip.init());
    let begin = mct.micros();
    let boot = chip.boot(ES325_FIRMWARE);
    println!("ES325 boot ({} bytes of firmware): {:?} in {} us", ES325_FIRMWARE.len(), boot, mct.micros() - begin);
    if boot.is_ok() {
        println!("ES325 passthrough {:x?} and sleep: {:?}", es325::PASSTHROUGH, chip.set_passthrough());
    }
}

/// Every LDO of the PMIC, and the ES325's pins: its bus (GPA2(0-1)), reset and wake-up.
fn print_ldos() {
    let pmic = S2mps11::new();
    pmic.bus().init(hsi2c::DEFAULT_SPEED_HZ);
    for number in 1..=38 {
        match pmic.ldo(number) {
            Ok(ldo) => println!("  LDO{:2} {:#04x} {:?} {} mV", ldo.number, ldo.raw, ldo.mode, ldo.millivolts),
            Err(error) => println!("  LDO{:2} read failed: {:?}", number, error),
        }
    }
    let pins = |pin: gpio::Pin| (pin.function(), pin.pull_bits(), pin.read());
    println!(
        "  GPA2(0) SDA {:?} GPA2(1) SCL {:?} RESET {:?} WAKEUP {:?} (function, pull, level)",
        pins(gpio::GPA2.pin(0)),
        pins(gpio::GPA2.pin(1)),
        pins(es325::RESET),
        pins(es325::WAKEUP)
    );
}

/// The audio subsystem's clocks and I2S0 as slave.
fn i2s_setup() {
    if !audss::power().is_on() {
        println!("audio power domain on: {:x?}", audss::set_power(true));
    }
    println!("AUDSS clocks before (src, div, gate): {:#x?}", audss::clocks());
    audss::set_clocks();
    println!("audio pads: {:x?}", audss::power());
    audss::release_pads();
    println!("  released: {:x?}", audss::power());
    I2S0.init_slave_tx();
    println!("I2S0 CON, MOD, FIC: {:#010x?}", I2S0.registers());
}

/// `output` on at `volume` (the other one off), AIF1 routed to it: the speaker's two inputs at
/// -6 dB each (left and right summed), the headphones' at 0 dB.
fn output_setup(codec: &Wm5102, output: Output, volume: DigitalVolume) {
    let other = if output == Output::Speaker { Output::Headphones } else { Output::Speaker };
    println!("{:?} off: {:?}", other, codec.set_output(other, false, volume));
    let mix_db = if output == Output::Speaker { -6 } else { 0 };
    println!("route_aif1({:?}, {} dB): {:?}", output, mix_db, codec.route_aif1(output, mix_db));
    println!("{:?} on at {} dB/2: {:?}", output, volume.half_db(), codec.set_output(output, true, volume));
    println!("  {:04x?}", codec.output_registers(output));
}

/// Which channels a tone is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Channels {
    Both,
    Left,
    Right,
}

/// A 1 kHz sine, frame after frame.
struct Tone {
    index: usize,
    amplitude: i32,
    channels: Channels,
}

impl Tone {
    fn next(&mut self) -> u32 {
        let sample = (i32::from(SINE_48[self.index]) * self.amplitude / 32767) as i16;
        self.index = (self.index + 1) % SINE_48.len();
        match self.channels {
            Channels::Both => frame(sample, sample),
            Channels::Left => frame(sample, 0),
            Channels::Right => frame(0, sample),
        }
    }
}

/// What the keys change while a DMA tone plays.
struct Controls {
    output: Output,
    volumes: [DigitalVolume; 2],
    muted: bool,
}

impl Controls {
    fn volume(&self) -> DigitalVolume {
        self.volumes[self.output as usize]
    }

    /// `+` `-` (3 dB) and `u` (mute); whether the key was one of them.
    fn key(&mut self, codec: &Wm5102, key: u8) -> bool {
        match key {
            b'+' | b'-' => {
                let step = if key == b'+' { 6 } else { -6 };
                let volume = DigitalVolume::from_half_db(self.volume().half_db() + step);
                self.volumes[self.output as usize] = volume;
                println!(
                    "{:?} volume {} dB/2: {:?}",
                    self.output,
                    volume.half_db(),
                    codec.set_volume(self.output, volume)
                );
            }
            b'u' => {
                self.muted = !self.muted;
                println!("{:?} muted {}: {:?}", self.output, self.muted, codec.set_mute(self.output, self.muted));
            }
            _ => return false,
        }
        true
    }
}

/// Plays `tone` for `ms` milliseconds through the IDMA: a ring of [`RING`]'s frames in the
/// audio subsystem's RAM, filled ahead of the IDMA's position every [`REFILL_US`], the CPU
/// otherwise idle (and reading keys: volume and mute).
fn play_dma(codec: &Wm5102, mct: &Mct, tone: &mut Tone, ms: u64, controls: &mut Controls) {
    // The RAM first: a word written and read back at each end.
    let last = RING.frames() - 1;
    RING.write(0, 0x1234_5678);
    RING.write(last, 0x9ABC_DEF0);
    let check = (RING.read(0), RING.read(last));
    if check != (0x1234_5678, 0x9ABC_DEF0) {
        println!("AUDSS RAM reads back {:08x?}: not usable", check);
        return;
    }
    for n in 0..RING.frames() {
        RING.write(n, tone.next());
    }
    let mut written = u64::from(RING.frames());
    I2S0.init_slave_tx();
    let _ = I2S0.take_secondary_underrun();
    I2S0.start_idma(&RING, PERIOD_FRAMES);
    // The first positions, to see how `I2STRNCNT` counts.
    let mut first = [0u32; 6];
    for slot in first.iter_mut() {
        *slot = I2S0.idma_position();
        mct.delay_us(500);
    }
    // The pins as they are, on I2S: whether data goes out on GPZ(4).
    let (edges, ones, samples) = gpz_edges(mct);
    println!("  GPZ(0-6) on I2S, {} samples: edges {:?}, high {:?}", samples, edges, ones);

    let uart = console::uart();
    let begin = mct.micros();
    let end = begin + ms * 1000;
    let mut wraps = 0u64;
    let mut last_position = 0u32;
    let mut played = 0u64;
    let (mut levels, mut level_frame) = (0u32, PERIOD_FRAMES);
    let (mut underruns, mut late) = (0u32, 0u32);
    let (mut busy_us, mut max_refill_us) = (0u64, 0u64);
    let mut now = mct.micros();
    while now < end {
        let start = mct.micros();
        let position = I2S0.idma_position();
        if position < last_position {
            wraps += 1;
        }
        last_position = position;
        played = wraps * u64::from(RING.frames()) + u64::from(position);
        if played > written {
            late += 1;
            written = played;
        }
        while written + REFILL_MARGIN < played + u64::from(RING.frames()) {
            RING.write((written % u64::from(RING.frames())) as u32, tone.next());
            written += 1;
        }
        if I2S0.take_idma_level() {
            levels += 1;
            level_frame = (level_frame + PERIOD_FRAMES) % RING.frames();
            I2S0.set_idma_level(&RING, level_frame);
        }
        if I2S0.take_secondary_underrun() {
            underruns += 1;
        }
        let refill = mct.micros() - start;
        busy_us += refill;
        max_refill_us = max_refill_us.max(refill);
        wdt::feed();
        if let Some(key) = uart.try_read_byte() {
            controls.key(codec, key);
        }
        mct.delay_us(REFILL_US);
        now = mct.micros();
    }
    I2S0.stop_idma();
    let us = now - begin;
    println!(
        "DMA tone {:?} {} for {} us: first positions {:?}; {} frames played ({} frames/s), \
         {} level flags, {} underruns, {} times behind; refills {} us in all ({} per mille), the longest {} us",
        tone.channels,
        tone.amplitude,
        us,
        first,
        played,
        played * 1_000_000 / us,
        levels,
        underruns,
        late,
        busy_us,
        busy_us * 1000 / us,
        max_refill_us
    );
}

/// Plays a 1 kHz sine at `amplitude` (of 32767) for `ms` milliseconds, polling the FIFO.
fn play_tone(mct: &Mct, amplitude: i32, ms: u64) {
    I2S0.flush_tx();
    let mut index = 0usize;
    let mut next = || {
        let sample = (i32::from(SINE_48[index]) * amplitude / 32767) as i16;
        index = (index + 1) % SINE_48.len();
        frame(sample, sample)
    };
    // The FIFO's depth: filled before the start.
    let mut depth = 0u32;
    while depth < FILL_LIMIT && I2S0.try_write(next()) {
        depth += 1;
    }
    let level = I2S0.tx_level();
    if depth == FILL_LIMIT {
        println!("FIFO never full after {} writes: CON, MOD, FIC {:08x?}", depth, I2S0.registers());
        return;
    }
    let _ = I2S0.take_underrun();
    I2S0.start_tx();
    let begin = mct.micros();
    let end = begin + ms * 1000;
    let mut frames = 0u64;
    let mut underruns = 0u32;
    let mut now = begin;
    while now < end {
        let mut burst = 0;
        while burst < FILL_LIMIT && I2S0.try_write(next()) {
            burst += 1;
        }
        frames += u64::from(burst);
        if I2S0.take_underrun() {
            underruns += 1;
        }
        now = mct.micros();
        wdt::feed();
    }
    I2S0.stop_tx();
    let us = now - begin;
    println!(
        "tone {} for {} us: FIFO depth {} (level read {}), {} frames sent after it, {} frames/s, {} underruns",
        amplitude,
        us,
        depth,
        level,
        frames,
        frames * 1_000_000 / us,
        underruns
    );
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== audio_test ===");
    mmu::enable();
    pmu::set_boot_mode(BootMode::Normal);
    wdt::start(WATCHDOG_MS);

    let expected = FllConfig::new(wm5102::MCLK1_HZ, RATE * 512);
    println!("FLL1 for {} Hz from {} Hz: {:?}", RATE * 512, wm5102::MCLK1_HZ, expected);

    let codec = Wm5102::new();
    print_state("as SBOOT left it", &codec);
    bring_up(&codec, &mct);
    print_state("after bring-up", &codec);
    println!("forced AIF1 clocks: {:?}", codec.force_aif1_clocks(true));
    sample_pins(&mct);

    let mut controls = Controls {
        output: Output::Speaker,
        volumes: [
            DigitalVolume::from_half_db(START_HP_VOLUME_HALF_DB),
            DigitalVolume::from_half_db(START_VOLUME_HALF_DB),
        ],
        muted: false,
    };
    let mut amplitude = TONE_AMPLITUDE;
    es325_setup(&mct);
    i2s_setup();
    output_setup(&codec, controls.output, controls.volume());
    play_tone(&mct, amplitude, TONE_MS);
    let mut tone = Tone { index: 0, amplitude, channels: Channels::Both };
    play_dma(&codec, &mct, &mut tone, DMA_TONE_MS, &mut controls);

    println!("Keys: t tone (CPU), y tone (DMA), L R tone (DMA) left or right only, e speaker/headphones,");
    println!("      + - volume 3 dB, u mute (also while a DMA tone plays), a tone amplitude halved/reset,");
    println!("      p bring-up, o power down, c MCLK1 off/on, k clocks, f forced clocks, g pins, i id,");
    println!("      m dump, s state, q/x read/write, r restart, d download");
    let uart = console::uart();
    let mut mclk = true;
    let mut forced = true;
    loop {
        wdt::feed();
        let key = uart.try_read_byte();
        if let Some(key) = key
            && controls.key(&codec, key)
        {
            continue;
        }
        match key {
            Some(b't') => {
                I2S0.init_slave_tx();
                play_tone(&mct, amplitude, TONE_MS);
            }
            Some(key @ (b'y' | b'L' | b'R')) => {
                let channels = match key {
                    b'L' => Channels::Left,
                    b'R' => Channels::Right,
                    _ => Channels::Both,
                };
                let mut tone = Tone { index: 0, amplitude, channels };
                play_dma(&codec, &mct, &mut tone, DMA_TONE_MS, &mut controls);
            }
            Some(b'w') => es325_setup(&mct),
            Some(b'v') => print_ldos(),
            Some(b'b') => {
                loopback(&codec, &mct, 0x04, Channels::Both);
                for (source, channels) in
                    [(0x20, Channels::Left), (0x20, Channels::Right), (0x21, Channels::Left), (0x21, Channels::Right)]
                {
                    loopback(&codec, &mct, source, channels);
                }
            }
            Some(b'e') => {
                controls.output = if controls.output == Output::Speaker { Output::Headphones } else { Output::Speaker };
                controls.muted = false;
                output_setup(&codec, controls.output, controls.volume());
            }
            Some(b'a') => {
                amplitude = if amplitude > 1000 { amplitude / 2 } else { TONE_AMPLITUDE };
                println!("tone amplitude {}", amplitude);
            }
            Some(b'p') => {
                bring_up(&codec, &mct);
                mclk = true;
                println!("forced AIF1 clocks: {:?}", codec.force_aif1_clocks(forced));
                i2s_setup();
                controls.muted = false;
                output_setup(&codec, controls.output, controls.volume());
            }
            Some(b'o') => {
                codec.power_down();
                wm5102::enable_mclk(false);
                mclk = false;
                println!("powered down, MCLK1 off");
            }
            Some(b'c') => {
                mclk = !mclk;
                wm5102::enable_mclk(mclk);
                println!("MCLK1 {}: PMU_DEBUG {:#010x}", if mclk { "on" } else { "off" }, pmu::clkout());
                start_sysclk(&codec, &mct);
                print_clocks(&codec);
            }
            Some(b'k') => print_clocks(&codec),
            Some(b'f') => {
                forced = !forced;
                println!("forced AIF1 clocks {}: {:?}", forced, codec.force_aif1_clocks(forced));
            }
            Some(b'g') => sample_pins(&mct),
            Some(b'i') => println!(
                "id {:x?} revision {:x?}",
                codec.read(wm5102::REG_SOFTWARE_RESET),
                codec.read(wm5102::REG_DEVICE_REVISION)
            ),
            Some(b'm') => dump(&codec),
            Some(b'q') => {
                let (values, count) = read_hex::<1>(&uart);
                if count == 1 {
                    println!("{:#x} reads {:x?}", values[0], codec.read(values[0]));
                }
            }
            Some(b'x') => {
                let (values, count) = read_hex::<2>(&uart);
                if count == 2 {
                    let written = codec.write(values[0], values[1] as u16);
                    println!(
                        "{:#x} <- {:#06x} ({:?}), reads {:x?}",
                        values[0],
                        values[1],
                        written,
                        codec.read(values[0])
                    );
                }
            }
            Some(b's') => print_state("now", &codec),
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
        mct.delay_ms(10);
    }
}
