//! Phase G2 of the PowerVR SGX544MP3 (`docs/PLAN.md`), first step: the stock microkernel
//! loaded and started, as `libsrv_init.so` and the kernel do (`drivers::sgx_uk`).
//!
//! 1. The GPU woken as in `gpu_test`: VPLL at 350 MHz, the power domain, init script part 1,
//!    the MP reset.
//! 2. The microkernel and its programs (from `firmware/sgx/`, `tools/sgx_blobs.py`) in the
//!    kernel code heap, its buffers in the kernel data heap, all mapped in a page directory of
//!    ours, in every BIF directory list.
//! 3. Init script part 2, `EVENT_KICK2`, then `HostCtl.ui32InitStatus` watched for 1 s: bit 0
//!    is the microkernel saying it is initialised. Then the BIF faults, host control and the
//!    registers the stock debug script prints.
//! 4. A first command through the kernel CCB, `GETMISCINFO`: the microkernel writes what it
//!    knows of the core and its build into a buffer of ours.
//!
//! Keys afterwards: `r` restart, `d` restart into download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::drivers::sgx::{self, BifFault};
use exynos_5410_rs::drivers::sgx_mmu::{self, Mmu};
use exynos_5410_rs::drivers::sgx_uk::{self, Blobs, Microkernel};
use exynos_5410_rs::{BootArgs, console, println};

exynos_5410_rs::entry!(main);

macro_rules! blob {
    ($name:literal) => {
        include_bytes!(concat!(env!("OUT_DIR"), "/", $name, ".bin"))
    };
}

static BLOBS: Blobs<'static> = Blobs {
    kernel: blob!("pbuKernelProgram"),
    slave: blob!("pbSlaveuKernelProgram"),
    init_prim1: blob!("g_pui32PDSUKERNEL_INIT_PRIM1"),
    init_sec: blob!("g_pui32PDSUKERNEL_INIT_SEC"),
    init_prim2: blob!("g_pui32PDSUKERNEL_INIT_PRIM2"),
    events: blob!("g_pui32PDSUKERNEL_EVENTS"),
    slave_events: blob!("g_pui32PDSSLAVE_UKERNEL_EVENTS"),
    loopback: blob!("g_pui32PDSUKERNEL_LB"),
    vdm_store_use: blob!("pbUSEProgramVDMContextStore"),
    vdm_store_pds: blob!("g_pui32PDSVDMCONTEXT_STORE"),
    ta_restore_use: blob!("pbUSEProgramTAStateRestore"),
    ta_restore_pds: blob!("g_pui32PDSTASTATERESTORE"),
    sa_restore_use: blob!("pbUSEProgramTASARestore"),
    sa_restore_pds: blob!("g_pui32PDSTASARESTORE"),
    clip_vdm: blob!("aui32ClipperBugVDMStream"),
    clip_pds: blob!("aui32ClipperBugPDSProgram"),
    clip_use: blob!("pbuClipperBugUSEProgram"),
};

/// DRAM for the GPU's buffers: 1 MiB at 0x58000000, clear of this image (0x40008000, 4 MiB),
/// the stock `sec_log` (0x46000000), `uart_boot`'s load address (0x50000000) and the
/// bootloader's framebuffer (0x67000000).
const GPU_MEMORY: u32 = 0x5800_0000;
const GPU_MEMORY_SIZE: u32 = 1 << 20;

fn main(_args: BootArgs) -> ! {
    Mct::new().start();
    println!("\n=== gpu_uk_test ===");

    let mut missing = false;
    for (name, size, ok) in BLOBS.check() {
        if !ok {
            println!("  {}: {} bytes, not the documented build's", name, size);
            missing = true;
        }
    }
    if missing {
        println!("firmware/sgx/ is missing or another build: run tools/sgx_blobs.py, rebuild");
        done()
    }

    if let Err(error) = sgx::start_vpll() {
        println!("VPLL: {:?}", error);
        done()
    }
    sgx::clocks_on();
    if let Err(error) = sgx::power_on() {
        println!("G3D power domain: {:?}", error);
        done()
    }
    sgx::init_part1();
    sgx::reset();
    println!("GPU on at {} Hz, reset", sgx::core_clock_hz());

    let pages = sgx_mmu::take_pages().expect("pages taken");
    let (directory, tables) = pages.split_first_mut().expect("pages");
    let mut mmu = Mmu::new(directory, tables);
    let uk = match sgx_uk::load(&mut mmu, &BLOBS, GPU_MEMORY, GPU_MEMORY_SIZE) {
        Ok(uk) => uk,
        Err(error) => {
            println!("load: {:?}", error);
            done()
        }
    };
    mmu.sync();
    println!(
        "loaded: microkernel at {:#010x}, slave at {:#010x}, host control {:#010x}, TA/3D control {:#010x}, CCB {:#010x}",
        uk.kernel.va, uk.slave.va, uk.host_ctl.va, uk.ta3d_ctl.va, uk.ccb.va
    );
    println!(
        "  {} KiB of GPU memory at {:#010x}, directory at {:#010x}, {} page table(s)",
        uk.used / 1024,
        GPU_MEMORY,
        mmu.directory_address(),
        mmu.tables_used()
    );
    sgx::set_directory(mmu.directory_address());

    let mct = Mct::new();
    let begin = mct.micros();
    sgx_uk::start(&uk);
    println!("kicked");
    let mut last = u32::MAX;
    loop {
        let status = uk.init_status();
        let elapsed = mct.micros() - begin;
        if status != last {
            println!("  {:7} us: InitStatus {:#010x}", elapsed, status);
            last = status;
        }
        if status & sgx_uk::INIT_COMPLETE != 0 {
            println!("microkernel initialised after {} us", elapsed);
            break;
        }
        if elapsed > 1_000_000 {
            println!("no InitStatus after 1 s");
            break;
        }
    }
    if last & sgx_uk::INIT_COMPLETE != 0 {
        println!("
GETMISCINFO through the kernel CCB:");
        let begin = mct.micros();
        match uk.misc_info(100_000) {
            Some(f) => {
                println!("  answered after {} us", mct.micros() - begin);
                println!("  core ID {:#010x}, revision {:#010x} (the hardware's registers)", f.core_id, f.core_rev);
                println!("  built for core {} revision {:#x}", f.core_id_sw, f.core_rev_sw);
                println!("  DDK version {:#010x}, build {}", f.ddk_version, f.ddk_build);
                println!("  build options {:#010x} (client's: 0x2036a418)", f.build_options);
            }
            None => println!("  no answer in 100 ms, misc flags {:#x}", uk.misc.read(0)),
        }
        let (write, read) = uk.ccb_offsets();
        println!("  CCB write/read offsets {}/{}", write, read);
    }
    report(&uk);
    done()
}

fn report(uk: &Microkernel) {
    println!("host control:");
    for (name, offset) in [
        ("InitStatus", 0x00),
        ("PowerStatus", 0x04),
        ("CleanupStatus", 0x08),
        ("uKernelDetectedLockups", 0x0C),
        ("HWRecoverySampleRate", 0x14),
        ("uKernelTimerClock", 0x18),
        ("InterruptFlags", 0x20),
        ("TimeWraps", 0x30),
        ("HostClock", 0x34),
        ("AssertFail", 0x38),
        ("InterruptCount", 0x88),
    ] {
        println!("  {:22} {:#010x}", name, uk.host_ctl.read(offset));
    }
    let (write, read) = uk.ccb_offsets();
    println!("  CCB write/read offsets {}/{}, kicker {:#x}", write, read, uk.kicker.read(0));
    println!("BIF faults:");
    for (name, core) in [("master", None), ("core 0", Some(0)), ("core 1", Some(1)), ("core 2", Some(2))] {
        if let Some(fault) = BifFault::read(core) {
            println!(
                "  {:7} INT_STAT {:#010x} (requestors {:#06x}, type {}), FAULT {:#010x}",
                name,
                fault.int_stat,
                fault.requestors(),
                fault.fault_type(),
                fault.fault
            );
        }
    }
    println!("debug registers (libsrv_init.so's debug script), master:");
    let master = [
        0x412C, 0x4C08, 0x4024, 0x4360, 0x4C74, 0x4118, 0x4144, 0x473C, 0x4800, 0x4670, 0x4280, 0x4288, 0x4334, 0x433C,
        0x4340, 0x4344, 0x4348, 0x4000,
    ];
    print_regs(&master);
    let per_core = [
        0x4E4, 0xA74, 0xAA4, 0xAA8, 0xB08, 0xB14, 0xB0C, 0xB18, 0xB10, 0xB1C, 0xE84, 0xE88, 0xC74, 0x000, 0x008, 0x23C,
        0xA68, 0xA6C, 0xA70, 0x12C, 0x118,
    ];
    for core in 0..sgx::CORES {
        println!("core {}:", core);
        let regs: [usize; 21] = core::array::from_fn(|i| sgx::core_reg(per_core[i], core));
        print_regs(&regs);
    }
}

fn print_regs(offsets: &[usize]) {
    for chunk in offsets.chunks(4) {
        let mut line = [(0usize, 0u32); 4];
        for (slot, &offset) in line.iter_mut().zip(chunk) {
            *slot = (offset, sgx::read(offset).unwrap_or(0));
        }
        match chunk.len() {
            1 => println!("  {:#07x} {:#010x}", line[0].0, line[0].1),
            2 => println!("  {:#07x} {:#010x}  {:#07x} {:#010x}", line[0].0, line[0].1, line[1].0, line[1].1),
            3 => println!(
                "  {:#07x} {:#010x}  {:#07x} {:#010x}  {:#07x} {:#010x}",
                line[0].0, line[0].1, line[1].0, line[1].1, line[2].0, line[2].1
            ),
            _ => println!(
                "  {:#07x} {:#010x}  {:#07x} {:#010x}  {:#07x} {:#010x}  {:#07x} {:#010x}",
                line[0].0, line[0].1, line[1].0, line[1].1, line[2].0, line[2].1, line[3].0, line[3].1
            ),
        }
    }
}

fn done() -> ! {
    println!("gpu_uk_test done. Keys: r restart, d download mode.");
    let uart = console::uart();
    loop {
        match uart.read_byte() {
            b'r' => pmu::restart(BootMode::Normal),
            b'd' => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
