//! Brings the WM5102 audio codec up over SPI2 ([`Wm5102`]) and reads its registers.
//!
//! At start: SPI2, its clock and the codec's pins as SBOOT left them, then
//! [`Wm5102::power_up`] (the ID, the revision, the boot), the same state again, and the first
//! registers.
//!
//! Keys: `p` power up again, `o` power down, `i` reads the ID and revision, `m` dumps
//! registers 0x00-0x1F, `w` writes and reads back a scratch register, `s` prints the state,
//! `r` restarts, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::hsi2c;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::S2mps11;
use exynos_5410_rs::drivers::wm5102::{self, Wm5102};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// The codec's supplies, `vcc_1.8v_ap` (`board-universal5410-pmic-sec.c`).
const LDO_CODEC: u8 = 2;
/// `ARIZONA_OUT1LMIX_INPUT_1_VOLUME` (default 0x0080): a mixer gain, read-write, unused while
/// no clock runs.
const SCRATCH_REG: u32 = 0x681;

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
        "  SPI2 CH_CFG {:#010x} MODE_CFG {:#010x} SLAVE_SEL {:#x} STATUS {:#010x} SWAP {:#x} FB_CLK {:#x}",
        spi.ch_cfg, spi.mode_cfg, spi.slave_sel, spi.status, spi.swap_cfg, spi.fb_clk
    );
    println!(
        "  sclk_spi2 source {} ratio {} pre-ratio {} unmasked {} gate {} -> bus {} Hz (if crystal)",
        spi.clock_source, spi.clock_ratio, spi.clock_pre_ratio, spi.clock_unmasked, spi.clock_gate_on, spi.bus_hz
    );
    println!("  GPB1(1,3,4,2) functions {:?}", spi.pin_functions);
    let pins = wm5102::pins();
    println!("  /RESET {:?}  LDOENA {:?}  IRQ {:?}  (function, pull, level)", pins.reset, pins.ldo_enable, pins.irq);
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

fn power_up(codec: &Wm5102, mct: &Mct) {
    let begin = mct.micros();
    let result = codec.power_up();
    println!("power_up in {} us: {:x?}", mct.micros() - begin, result);
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== audio_test ===");
    mmu::enable();

    let codec = Wm5102::new();
    print_state("as SBOOT left it", &codec);
    power_up(&codec, &mct);
    print_state("after power_up", &codec);
    dump(&codec);

    println!("Keys: p power up, o power down, i id, m dump, w write test, s state, r restart, d download");
    let uart = console::uart();
    loop {
        match uart.try_read_byte() {
            Some(b'p') => power_up(&codec, &mct),
            Some(b'o') => {
                codec.power_down();
                println!("powered down");
            }
            Some(b'i') => println!(
                "id {:x?} revision {:x?}",
                codec.read(wm5102::REG_SOFTWARE_RESET),
                codec.read(wm5102::REG_DEVICE_REVISION)
            ),
            Some(b'm') => dump(&codec),
            Some(b'w') => {
                let before = codec.read(SCRATCH_REG);
                println!("reg {:#x} before {:x?}", SCRATCH_REG, before);
                if let Ok(before) = before {
                    for value in [before ^ 0x0002, before] {
                        let written = codec.write(SCRATCH_REG, value);
                        println!("  wrote {:#06x} ({:?}), reads {:x?}", value, written, codec.read(SCRATCH_REG));
                    }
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
