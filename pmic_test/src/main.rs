//! Reads the S2MPS11 PMIC over HS-I2C1, and writes nothing to it: the controller's state as
//! the bootloader leaves it, the clocks, the controller after `init`, the PMIC's ID, status and power-on source, and every LDO's mode
//! and voltage, the display's among them.
//!
//! Keys afterwards: `r` restart, `d` restart into download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::{gpio, hsi2c};
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::s2mps11::{self, S2mps11};
use exynos_5410_rs::{BootArgs, clock, console, println, soc};

exynos_5410_rs::entry!(main);

fn main(_args: BootArgs) -> ! {
    Mct::new().start();
    println!("\n=== pmic_test ===");
    let pmic = S2mps11::new();
    let bus = pmic.bus();

    for n in [2, 3] {
        let pin = gpio::GPA2.pin(n);
        println!("GPA2({}): function {}, pull {}, level {}", n, pin.function(), pin.pull_bits(), pin.read() as u8);
    }
    println!("HS-I2C{} at {:#x}, clock gate {}:", soc::PMIC_I2C, soc::HSI2C_BASES[soc::PMIC_I2C], if bus.clock_enabled() { "open" } else { "closed" });
    for (name, value) in bus.registers() {
        println!("  {:10} {:#010x}", name, value);
    }
    println!(
        "MPLL_CON0 {:#010x}: MPLL {} Hz, mout_mpll_user {} Hz, aclk_66 {} Hz",
        clock::mpll_con0(), clock::pll35xx_hz(clock::mpll_con0()), clock::mpll_user_hz(), clock::aclk_66_hz()
    );
    bus.init(hsi2c::DEFAULT_SPEED_HZ);
    println!("init at {} Hz:", hsi2c::DEFAULT_SPEED_HZ);
    for n in [2, 3] {
        let pin = gpio::GPA2.pin(n);
        println!("  GPA2({}): function {}, pull {}, level {}", n, pin.function(), pin.pull_bits(), pin.read() as u8);
    }
    for (name, value) in bus.registers() {
        println!("  {:10} {:#010x}", name, value);
    }

    match pmic.read(s2mps11::REG_ID) {
        Ok(id) => println!("S2MPS11 at {:#x}: ID {:#04x}", soc::PMIC_ADDRESS, id),
        Err(error) => {
            println!("S2MPS11 at {:#x}: no answer: {:?}", soc::PMIC_ADDRESS, error);
            for (name, value) in bus.registers() {
                println!("  {:10} {:#010x}", name, value);
            }
            done()
        }
    }
    let mut head = [0u8; 13];
    match pmic.read_many(0, &mut head) {
        Ok(()) => {
            println!("registers 0x00-0x0c: {:02x?}", head);
            println!(
                "  ST1 {:#04x}  OFFSRC {:#04x}  PWRONSRC {:#04x}  CTRL1 {:#04x}",
                head[s2mps11::REG_ST1 as usize], head[s2mps11::REG_OFFSRC as usize], head[s2mps11::REG_PWRONSRC as usize], head[s2mps11::REG_CTRL1 as usize]
            );
        }
        Err(error) => println!("burst read failed: {:?}", error),
    }

    let mut ctrl = [0u8; s2mps11::LDOS as usize];
    match pmic.read_many(s2mps11::REG_L1CTRL, &mut ctrl) {
        Ok(()) => {
            for (i, &raw) in ctrl.iter().enumerate() {
                let ldo = S2mps11::decode_ldo(i as u8 + 1, raw);
                let note = match ldo.number {
                    s2mps11::LDO_MIPI_1V0 => "  <- vmipi_1.0v_ap",
                    s2mps11::LDO_MIPI_1V8 => "  <- vmipi_1.8v_ap",
                    s2mps11::LDO_LCD_1V8 => "  <- vcc_1.8v_lcd",
                    s2mps11::LDO_LCD_2V8 => "  <- vcc_2.8v_lcd",
                    _ => "",
                };
                println!("  LDO{:2}: {:#04x} {:?}, {} mV{}", ldo.number, ldo.raw, ldo.mode, ldo.millivolts, note);
            }
        }
        Err(error) => println!("LDO read failed: {:?}", error),
    }
    for n in [s2mps11::LDO_LCD_1V8, s2mps11::LDO_LCD_2V8] {
        match pmic.ldo(n) {
            Ok(ldo) => println!("single read LDO{}: {:?}, {} mV", n, ldo.mode, ldo.millivolts),
            Err(error) => println!("single read LDO{}: {:?}", n, error),
        }
    }
    println!(
        "panel GPIOs: MIPI_18V_EN GPF1(6) fn {} level {}, MLCD_RST GPJ1(0) fn {} level {}, OLED_ID GPG0(6) level {}",
        gpio::GPF1.pin(6).function(), gpio::GPF1.pin(6).read() as u8, gpio::GPJ1.pin(0).function(), gpio::GPJ1.pin(0).read() as u8, gpio::GPG0.pin(6).read() as u8
    );
    done()
}

fn done() -> ! {
    println!("pmic_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
