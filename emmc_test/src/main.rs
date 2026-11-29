//! Reads the eMMC as SBOOT left it, writing nothing ([`Mmc`] has only reading commands).
//!
//! At start: channel 0's clock gate and registers, `CMD13` to the two likely card addresses,
//! `EXT_CSD`, block 0 (the MBR, protective for a GPT), the GPT and its partitions. Then, for
//! each partition, the CRC-32 (zlib's) of its first MiB, to compare with the dumps on the PC.
//!
//! Keys: `t` reads BOOT whole and prints its CRC and the rate, `p` the partitions again, `s` the
//! card's status, `r` restart, `d` download mode.

#![no_std]
#![no_main]

use exynos_5410_rs::crc32;
use exynos_5410_rs::drivers::mct::Mct;
use exynos_5410_rs::drivers::mmc::{self, BLOCK_SIZE, Mmc};
use exynos_5410_rs::drivers::pmu::{self, BootMode};
use exynos_5410_rs::gpt::{self, Entry};
use exynos_5410_rs::{BootArgs, console, mmu, println};

exynos_5410_rs::entry!(main);

/// The card addresses SBOOT may have given (`CMD3`), tried in this order.
const RCA_GUESSES: [u16; 2] = [1, 2];
/// Bytes read per command.
const CHUNK: usize = 64 * 1024;
/// How much of each partition goes into its checksum.
const SUMMED: u64 = 1024 * 1024;
const MAX_ENTRIES: usize = 40;

const EMPTY: Entry = Entry { type_guid: [0; 16], first: 0, last: 0, attributes: 0, name: [0; gpt::NAME_LEN] };

/// The CRC of `bytes` bytes from block `lba`, and the time it took in µs.
fn checksum(card: &Mmc, lba: u64, bytes: u64, buffer: &mut [u8; CHUNK]) -> Result<(u32, u64), mmc::Error> {
    let mct = Mct::new();
    let begin = mct.micros();
    let mut crc = crc32::START;
    let mut done = 0u64;
    while done < bytes {
        let len = (bytes - done).min(CHUNK as u64) as usize;
        let block = lba + done / BLOCK_SIZE as u64;
        card.read_blocks(block as u32, &mut buffer[..len])?;
        crc = crc32::update(crc, &buffer[..len]);
        done += len as u64;
    }
    Ok((crc32::finish(crc), mct.micros() - begin))
}

fn status(card: &Mmc) {
    for rca in RCA_GUESSES {
        match card.read_status(rca) {
            Ok(status) => println!("CMD13 to {}: {:#010x}, state {}", rca, status, mmc::card_state(status)),
            Err(error) => println!("CMD13 to {}: {:?}", rca, error),
        }
    }
}

fn partitions(card: &Mmc, entries: &mut [Entry; MAX_ENTRIES], buffer: &mut [u8; CHUNK]) -> usize {
    let count = match gpt::read(|lba, block| card.read_blocks(lba, block), entries) {
        Ok((header, count)) => {
            println!(
                "GPT: revision {:#x}, usable {}..{}, backup at {}, {} entries of {} bytes at {}, {} used",
                header.revision,
                header.first_usable,
                header.last_usable,
                header.alternate,
                header.entry_count,
                header.entry_size,
                header.entries_lba,
                count
            );
            count.min(MAX_ENTRIES)
        }
        Err(error) => {
            println!("GPT: {:?}", error);
            return 0;
        }
    };
    for (i, entry) in entries[..count].iter().enumerate() {
        let summed = (entry.blocks() * BLOCK_SIZE as u64).min(SUMMED);
        let sum = checksum(card, entry.first, summed, buffer);
        println!(
            "{:2} {:<12} first {:8} blocks {:8} ({} MiB), crc32 of first {} KiB {:08x?}",
            i + 1,
            entry.name(),
            entry.first,
            entry.blocks(),
            entry.blocks() * BLOCK_SIZE as u64 / (1024 * 1024),
            summed / 1024,
            sum.map(|(crc, _)| crc)
        );
    }
    count
}

fn main(_args: BootArgs) -> ! {
    let mct = Mct::new();
    mct.start();
    println!("\n=== emmc_test ===");
    mmu::enable();

    println!("controller as SBOOT left it: {:x?}", mmc::controller_state());
    let uart = console::uart();
    let card = match Mmc::new() {
        Ok(card) => card,
        Err(error) => {
            println!("Mmc::new: {:?}; r restart", error);
            loop {
                if uart.try_read_byte() == Some(b'r') {
                    pmu::restart(BootMode::Normal);
                }
            }
        }
    };
    println!("Mmc::new: FIFO {} bits", if card.fifo_is_64_bit() { 64 } else { 32 });
    status(&card);
    match card.read_ext_csd() {
        Ok(ext) => println!(
            "EXT_CSD: {} blocks ({} MiB), revision {}, PARTITION_CONFIG {:#04x} (user area {}), BUS_WIDTH {}, HS_TIMING {}, boot partitions {} KiB",
            ext.sectors,
            u64::from(ext.sectors) * BLOCK_SIZE as u64 / (1024 * 1024),
            ext.revision,
            ext.part_config,
            ext.reads_user_area(),
            ext.bus_width,
            ext.hs_timing,
            u32::from(ext.boot_mult) * 128
        ),
        Err(error) => println!("EXT_CSD: {:?}", error),
    }

    let mut buffer = [0u8; CHUNK];
    match card.read_blocks(0, &mut buffer[..BLOCK_SIZE]) {
        Ok(()) => println!(
            "block 0: signature {:02x}{:02x}, first entry type {:#04x}, start {}, crc32 {:08x}",
            buffer[510],
            buffer[511],
            buffer[0x1C2],
            u32::from_le_bytes([buffer[0x1C6], buffer[0x1C7], buffer[0x1C8], buffer[0x1C9]]),
            crc32::crc32(&buffer[..BLOCK_SIZE])
        ),
        Err(error) => println!("block 0: {:?}", error),
    }

    let mut entries = [EMPTY; MAX_ENTRIES];
    let mut count = partitions(&card, &mut entries, &mut buffer);

    println!("Keys: t BOOT whole, p partitions, s status, r restart, d download");
    loop {
        match uart.try_read_byte() {
            Some(b't') => match entries[..count].iter().find(|e| e.name() == "BOOT") {
                Some(boot) => {
                    let bytes = boot.blocks() * BLOCK_SIZE as u64;
                    match checksum(&card, boot.first, bytes, &mut buffer) {
                        Ok((crc, us)) => println!(
                            "BOOT, {} bytes: crc32 {:08x}, {} ms, {} KiB/s",
                            bytes,
                            crc,
                            us / 1000,
                            bytes * 1_000_000 / 1024 / us.max(1)
                        ),
                        Err(error) => println!("BOOT: {:?}", error),
                    }
                }
                None => println!("no BOOT partition"),
            },
            Some(b'p') => count = partitions(&card, &mut entries, &mut buffer),
            Some(b's') => status(&card),
            Some(b'r') => pmu::restart(BootMode::Normal),
            Some(b'd') => pmu::restart(BootMode::Download),
            _ => {}
        }
    }
}
