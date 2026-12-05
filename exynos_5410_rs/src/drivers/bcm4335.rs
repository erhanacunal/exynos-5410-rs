//! The Broadcom BCM4335 WiFi chip (802.11ac, Bluetooth in the same package), on DW MMC
//! channel 1 as an SDIO card: power, the card's start, its backplane, the chip's ID and cores.
//! Loading and running its firmware comes later.
//!
//! # Sources
//!
//! Broadcom publishes no description of this interface. The board's wiring and power sequence
//! are the vendor kernel's `mach-exynos/board-universal5410-wlan.c` (`brcm_wlan_power`,
//! `wlan_sdio_on_table`) and `gpio-exynos5410-3g-rev00.h`; the kernel's driver is
//! `drivers/net/wireless/bcmdhd/` (`CONFIG_BCM4335`). The backplane access and the core scan are
//! the Exynos 4412 sibling crate's BCM4334 driver, itself from Linux's `brcmfmac` (ISC
//! license), whose `chip.c` and `sdio.c` are the reference for the register names here.
//!
//! # Power
//!
//! `GPIO_WLAN_EN` (GPJ2(2)) is the chip's only switch: its supplies come from the battery,
//! always on. For a B0 chip the kernel first raises `GPIO_BT_EN` (GPJ2(5)) for 100 ms if it is
//! low ("Xtal start up workaround", `ENABLE_4335BT_WAR`) and drops it again after; the kernel
//! assumes B0 until it knows (`is4335_revb0 = true`), and so does [`power_on`].
//!
//! One core at a time, like [`Sdio`].

use core::cell::UnsafeCell;
use core::ops::{Deref, DerefMut};
use core::sync::atomic::{AtomicBool, Ordering};

use crate::drivers::dw_mmc::{self, DwMmc};
use crate::drivers::gpio::{self, Drive, Pin, Pull};
use crate::drivers::mct::Mct;
use crate::drivers::sdio::{self, Sdio};
use crate::wpa::{self, Supplicant};

/// `GPIO_WLAN_EN`, GPJ2(2): high runs the chip.
pub const WLAN_ENABLE: Pin = gpio::GPJ2.pin(2);
/// `GPIO_BT_EN`, GPJ2(5).
pub const BT_ENABLE: Pin = gpio::GPJ2.pin(5);
/// `GPIO_WLAN_HOST_WAKE`, GPX2(0): the chip's line to the host, pulled down.
pub const HOST_WAKE: Pin = gpio::GPX2.pin(0);
/// The SDIO pins: clock, command, data 0-3 (`GPIO_WLAN_SDIO_*`), function 2.
pub const SDIO_PINS: [Pin; 6] = [
    gpio::GPC1.pin(0),
    gpio::GPC1.pin(1),
    gpio::GPC1.pin(3),
    gpio::GPC1.pin(4),
    gpio::GPC1.pin(5),
    gpio::GPC1.pin(6),
];
const SDIO_FUNCTION: u32 = 2;
/// The channel's other pins, which the kernel's `exynos_dwmci1_cfg_gpio(4)` also puts on
/// function 2, pulled up (`board-universal5410-mmc.c:253-286`): GPC1(2), GPD1(1), and the 8-bit
/// lane's D4-D7 on GPD1(4-7). SBOOT leaves them inputs, and then a 4-bit read starts four clocks
/// early: the bytes arrive two late after `ff f0`, with a CRC error, though the bus itself is
/// clean (`wifi_test`, which traced it through GPC1's `DAT` register). The controller looks at
/// D4-D7 even with a 4-bit `CTYPE`, it seems.
pub const OTHER_PINS: [Pin; 6] =
    [gpio::GPC1.pin(2), gpio::GPD1.pin(1), gpio::GPD1.pin(4), gpio::GPD1.pin(5), gpio::GPD1.pin(6), gpio::GPD1.pin(7)];

/// `brcm_wlan_power`'s wait with `BT_EN` raised, ms.
const BT_WORKAROUND_MS: u64 = 100;
/// After `WLAN_EN` goes high, before the card is asked for (`brcm_wlan_set_carddetect` waits 10
/// ms and Linux's card detection 200 ms more), ms.
const POWER_UP_MS: u64 = 210;

/// Identification rate.
pub const IDENTIFY_HZ: u32 = 400_000;
/// Default speed's limit; above it needs high speed, up to 50 MHz.
pub const DEFAULT_SPEED_MAX_HZ: u32 = 25_000_000;

/// SDIO's CCCR interrupt enables (function 0) and Broadcom's separate interrupt line
/// (`brcmfmac/sdio.h`: `SDIO_CCCR_IENx`, `SDIO_CCCR_BRCM_SEPINT`).
const CCCR_INT_ENABLE: u32 = 0x04;
const INT_ENABLE_MASTER: u8 = 1 << 0;
const INT_ENABLE_FUNCTION1: u8 = 1 << 1;
const INT_ENABLE_FUNCTION2: u8 = 1 << 2;
const CCCR_BRCM_SEPINT: u32 = 0xF2;
const SEPINT_MASK: u8 = 1 << 0;
const SEPINT_OUTPUT_ENABLE: u8 = 1 << 1;
const SEPINT_ACTIVE_HIGH: u8 = 1 << 2;
const FUNCTION1: u8 = 1;
const FUNCTION2: u8 = 2;
const FUNCTION1_BLOCK_SIZE: u16 = 64;
const FUNCTION2_BLOCK_SIZE: u16 = 512;
const FUNCTION1_READY_MS: u64 = 1000;

/// Function 1 registers (`brcmfmac/sdio.h` `SBSDIO_*`).
const REG_WINDOW_LOW: u32 = 0x1000A;
const REG_CHIP_CLOCK: u32 = 0x1000E;
const REG_PULL_UPS: u32 = 0x1000F;
/// `SBSDIO_ALP_AVAIL_REQ | SBSDIO_FORCE_HW_CLKREQ_OFF`.
const CLOCK_REQUEST_ALP: u8 = 0x08 | 0x20;
const CLOCK_ALP_AVAILABLE: u8 = 0x40;
const CLOCK_AVAILABLE_BITS: u8 = 0xC0;
/// `SBSDIO_FORCE_ALP | SBSDIO_FORCE_HW_CLKREQ_OFF`.
const CLOCK_FORCE_ALP: u8 = 0x01 | 0x20;
const CLOCK_TIMEOUT_MS: u64 = 1000;
const CLOCK_FORCE_SETTLE_US: u64 = 65;

/// The backplane window: 32 KiB, the high bits set through `REG_WINDOW_*`.
const WINDOW_OFFSET_MASK: u32 = 0x7FFF;
const WINDOW_SIZE: u32 = 0x8000;
const WINDOW_ACCESS_32BIT: u32 = 0x8000;
const WINDOW_MASK: u32 = 0xFFFF_8000;

/// The chip common core, where the ID register is (`SI_ENUM_BASE`).
const ENUM_BASE: u32 = 0x1800_0000;
/// `BRCM_CC_4335_CHIP_ID`.
pub const CHIP_ID_4335: u16 = 0x4335;
const CC_EROM_POINTER: u32 = 0xFC;

const DESC_TYPE_MASK: u32 = 0xF;
const DESC_VALID: u32 = 0x1;
const DESC_COMPONENT: u32 = 0x1;
const DESC_MASTER_PORT: u32 = 0x3;
const DESC_ADDRESS: u32 = 0x5;
const DESC_SIZE_GT32: u32 = 0x8;
const DESC_END: u32 = 0xF;
const COMP_PART_SHIFT: u32 = 8;
const COMP_PART_MASK: u32 = 0xFFF;
const COMP_REVISION_SHIFT: u32 = 24;
const COMP_SWRAP_SHIFT: u32 = 19;
const COMP_MWRAP_SHIFT: u32 = 14;
const COMP_WRAP_MASK: u32 = 0x1F;
const SLAVE_BASE_MASK: u32 = 0xFFFF_F000;
const SLAVE_TYPE_SHIFT: u32 = 6;
const SLAVE_TYPE_MASK: u32 = 0x3;
const SLAVE_TYPE_SLAVE: u32 = 0;
const SLAVE_TYPE_SWRAP: u32 = 2;
const SLAVE_TYPE_MWRAP: u32 = 3;
const SLAVE_SIZE_SHIFT: u32 = 4;
const SLAVE_SIZE_MASK: u32 = 0x3;
const SLAVE_SIZE_8K: u32 = 1;
const SLAVE_SIZE_DESC: u32 = 3;
const EROM_MAX_ENTRIES: u32 = 1024;

/// Core kinds (`include/brcm_hw_ids.h` `BCMA_CORE_*`).
pub mod core_id {
    /// Chip common.
    pub const COMMON: u16 = 0x800;
    /// Internal memory (not on chips with an ARM CR4, whose RAM is its own).
    pub const INTERNAL_MEMORY: u16 = 0x80E;
    /// The 802.11 MAC and PHY.
    pub const IEEE80211: u16 = 0x812;
    /// The power management unit.
    pub const PMU: u16 = 0x827;
    /// The SDIO device core.
    pub const SDIO: u16 = 0x829;
    /// ARM Cortex-M3 (BCM4334 and older).
    pub const ARM_CM3: u16 = 0x82A;
    /// ARM Cortex-R4 (BCM4335): runs the firmware from its own RAM.
    pub const ARM_CR4: u16 = 0x83E;
    /// The global coexistence interface.
    pub const GCI: u16 = 0x840;
}

/// The 4335's RAM as the backplane sees it (`CR4_4335_RAM_BASE`, `bcmdhd/include/sbchipc.h`;
/// Linux's `brcmf_chip_tcm_rambase` has the same). The Cortex-R4 sees it at 0.
pub const RAM_BASE: u32 = 0x18_0000;

/// Cortex-R4 core registers (`bcmdhd/include/siutils.h`, Linux `brcmfmac/chip.c`): its
/// capabilities, with the numbers of A and B TCM banks, and a bank index and the selected bank's
/// size in 8 KiB units.
const ARMCR4_CAP: u32 = 0x04;
const ARMCR4_BANK_INDEX: u32 = 0x40;
const ARMCR4_BANK_INFO: u32 = 0x44;
const ARMCR4_TCBANB_MASK: u32 = 0xF;
const ARMCR4_TCBBNB_SHIFT: u32 = 4;
const ARMCR4_BSZ_MASK: u32 = 0x3F;
const ARMCR4_BSZ_MULT: u32 = 8192;
/// The Cortex-R4's wrapper control bit that holds the processor while out of reset
/// (`SICF_CPUHALT`).
const CPU_HALT: u32 = 0x0020;

/// Wrapper registers (`BCMA_IOCTL`, `BCMA_RESET_CTL`) and their bits.
const WRAP_IOCTL: u32 = 0x0408;
const IOCTL_CLOCK: u32 = 0x0001;
const IOCTL_FORCE_GATED: u32 = 0x0002;
const WRAP_RESET: u32 = 0x0800;
const RESET_ASSERT: u32 = 0x0001;
const RESET_RELEASE_TRIES: u32 = 50;
const RESET_RELEASE_WAIT_US: u64 = 60;
const RESET_ASSERT_WAIT_US: u64 = 300;
/// The 802.11 core's PHY bits in its wrapper control.
const D11_PHY_CLOCK: u32 = 0x0004;
const D11_PHY_RESET: u32 = 0x0008;

/// Chip common registers: capabilities, extended capabilities, PMU control and capabilities.
const CC_CAPABILITIES: u32 = 0x04;
const CC_CAPABILITIES_EXT: u32 = 0xAC;
const CC_PMU_CONTROL: u32 = 0x600;
const CC_PMU_CAPABILITIES: u32 = 0x604;
const CC_CAP_PMU: u32 = 0x1000_0000;
const CC_CAP_EXT_AOB: u32 = 0x40;
const CC_REV_SEPARATE_PMU: u8 = 35;
const PMU_CAP_REV_MASK: u32 = 0xFF;
/// `PCTL_ResReload`: a backplane reset reloads the PMU's resource state.
const PMU_CONTROL_RESOURCE_RELOAD: u32 = 0x2 << 13;

/// Function 1: the sleep control register and its keep-on bit, for SDIO cores of revision 12
/// and later (`SBSDIO_FUNC1_SLEEPCSR`, `SBSDIO_FUNC1_SLEEPCSR_KSO_MASK`).
const REG_SLEEP: u32 = 0x1001F;
const SLEEP_KEEP_ON: u8 = 1;
const SDIO_CORE_REV_KEEP_ON: u8 = 12;
/// The frame FIFO's watermark (`SBSDIO_WATERMARK`) and the value Linux gives it.
const REG_WATERMARK: u32 = 0x10008;
const DEFAULT_WATERMARK: u8 = 0x8;
/// `SBSDIO_HT_AVAIL_REQ`, `SBSDIO_FORCE_HT`, `SBSDIO_HT_AVAIL`, `SBSDIO_ALP_AVAIL_REQ`.
const CLOCK_REQUEST_HT: u8 = 0x10;
const CLOCK_FORCE_HT: u8 = 0x02;
const CLOCK_HT_AVAILABLE: u8 = 0x80;
const CLOCK_ALP_ONLY: u8 = 0x08;
/// Broadcom's card control register in the CCCR, and its bit that makes an SDIO reset reset
/// the backplane too.
const CCCR_BRCM_CARD_CONTROL: u32 = 0xF1;
const CARD_CONTROL_WLAN_RESET: u8 = 1 << 1;

/// SDIO core registers: interrupt status and mask, the mailbox data to the chip and to the host.
const SDIO_INT_STATUS: u32 = 0x20;
const SDIO_HOST_INT_MASK: u32 = 0x24;
const SDIO_TO_CHIP_MAILBOX_DATA: u32 = 0x48;
const SDIO_TO_HOST_MAILBOX_DATA: u32 = 0x4C;
/// The mailbox interrupts and "chip active".
const HOST_INT_MASK: u32 = 0xF0 | (1 << 29);
/// `SDPCM_PROT_VERSION` 4 in the mailbox data's version field.
const MAILBOX_PROTOCOL_VERSION: u32 = 4 << 16;
/// How long the firmware gets to make function 2 ready, ms.
const FUNCTION2_READY_MS: u64 = 3000;

const SDIO_TO_CHIP_MAILBOX: u32 = 0x40;
/// `SMB_NAK`: the frame being read is thrown away, send it again; `HMB_DATA_NAKHANDLED`: done.
const MAILBOX_NAK: u32 = 1 << 0;
const MAILBOX_NAK_HANDLED: u32 = 1 << 0;
/// Function 1's frame control (`SBSDIO_FUNC1_FRAMECTRL`, `SFC_RF_TERM`: ends the frame being
/// read) and the bytes of it still to read (`SBSDIO_FUNC1_RFRAMEBCLO`, `_HI`).
const REG_FRAME_CONTROL: u32 = 0x1000D;
const FRAME_TERMINATE: u8 = 1 << 0;
const REG_FRAME_BYTES_LOW: u32 = 0x1001B;
const REG_FRAME_BYTES_HIGH: u32 = 0x1001C;
/// Frame headers kept, for when the stream goes wrong.
pub const FRAME_HISTORY: usize = 8;
/// Interrupt status bits: a frame waits, a mailbox message waits.
const INT_FRAME: u32 = 1 << 6;
const INT_MAILBOX: u32 = 1 << 7;
/// `SMB_INT_ACK` and `HMB_DATA_FWHALT`.
const MAILBOX_ACK: u32 = 1 << 1;
const MAILBOX_FIRMWARE_HALTED: u32 = 0x10;

/// SDPCM frames over function 2 (`brcmfmac/sdio.c`): a first read of 64 bytes, a 12-byte
/// header (length and its complement; sequence, channel, data offset; flow control window), the
/// channels, the first sequence number.
const FIRST_READ: usize = 64;
const HEADER_LENGTH: usize = 12;
const CHANNEL_SHIFT: u32 = 8;
const CHANNEL_MASK: u32 = 0xF;
const CHANNEL_CONTROL: u8 = 0;
const CHANNEL_EVENT: u8 = 1;
const CHANNEL_DATA: u8 = 2;
/// `SDPCM_GLOM_CHANNEL`: superframes, several frames in one, each announced by a descriptor on
/// the same channel with `SDPCM_GLOMDESC_FLAG` (bit 7 of the channel byte) that lists their
/// lengths. The firmware sends them under load whatever `bus:txglom` says (measured: 3 and 4
/// TCP frames of 1540 bytes in superframes of 4704 and 6272).
const CHANNEL_GLOM: u8 = 3;
const GLOM_DESCRIPTOR_FLAG: u32 = 1 << 15;
/// Frames one superframe may hold: 64 KiB of 1 KiB frames, about.
const MAX_GLOM: usize = 64;
const DATA_OFFSET_SHIFT: u32 = 24;
const WINDOW_SEQUENCE_SHIFT: u32 = 8;
const FIRST_TX_SEQUENCE: u8 = 255;
/// The largest frame handled, a superframe included: its length is 16 bits (measured: 29472
/// bytes after a few hundred ms unread).
const FRAME_SIZE: usize = 64 * 1024;

/// The frame buffer, one for the one chip: in `.bss`, so that [`Bcm4335`] stays small enough to
/// move by value.
struct FrameBuffer(UnsafeCell<[u8; FRAME_SIZE]>);

// SAFETY: only the holder of `FRAME_TAKEN` reaches the cell, through the `Frame` it was given.
unsafe impl Sync for FrameBuffer {}

static FRAME_BUFFER: FrameBuffer = FrameBuffer(UnsafeCell::new([0; FRAME_SIZE]));
static FRAME_TAKEN: AtomicBool = AtomicBool::new(false);

/// The frame buffer while a [`Bcm4335`] holds it; given back when that is dropped.
struct Frame(&'static mut [u8; FRAME_SIZE]);

impl Frame {
    fn take() -> Option<Self> {
        if FRAME_TAKEN.swap(true, Ordering::Acquire) {
            return None;
        }
        // SAFETY: the flag was clear, so no other `Frame` exists; it stays set until this one
        // is dropped.
        Some(Self(unsafe { &mut *FRAME_BUFFER.0.get() }))
    }
}

impl Drop for Frame {
    fn drop(&mut self) {
        FRAME_TAKEN.store(false, Ordering::Release);
    }
}

impl Deref for Frame {
    type Target = [u8; FRAME_SIZE];
    fn deref(&self) -> &Self::Target {
        self.0
    }
}

impl DerefMut for Frame {
    fn deref_mut(&mut self) -> &mut Self::Target {
        self.0
    }
}

impl core::fmt::Debug for Frame {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Frame({} bytes)", FRAME_SIZE)
    }
}

/// BCDC commands (`brcmfmac/bcdc.c`): the header, its flags, what one message may hold.
const BCDC_LENGTH: usize = 16;
const BCDC_ERROR: u32 = 0x01;
const BCDC_SET: u32 = 0x02;
const BCDC_ID_SHIFT: u32 = 16;
const CONTROL_MESSAGE_MAX: usize = 1518;
/// The BCDC header of event and data frames: 4 bytes, version 2 in the first's high nibble.
const BCDC_DATA_HEADER: usize = 4;
const BCDC_DATA_VERSION: u8 = 2;
const BCDC_DATA_VERSION_SHIFT: u32 = 4;
/// `WLC_GET_VERSION`, `WLC_GET_VAR`, `WLC_SET_VAR`.
const IOCTL_GET_VERSION: u32 = 1;
const IOCTL_GET_VARIABLE: u32 = 262;
const IOCTL_SET_VARIABLE: u32 = 263;
/// How long the firmware may take to answer. Not measured.
const CONTROL_TIMEOUT_MS: u64 = 2000;

/// Events (`brcmfmac/fweh.h`): `struct brcmf_event`, packed and big-endian, after the BCDC
/// header: the Ethernet type, Broadcom's OUI and subtype, then the message's flags, code,
/// status, reason and data length.
const ETHERTYPE_LINK_CONTROL: u16 = 0x886C;
const EVENT_PROTOCOL: usize = 12;
const EVENT_OUI: usize = 19;
const EVENT_SUBTYPE: usize = 22;
const EVENT_MESSAGE: usize = 24;
const MESSAGE_FLAGS: usize = 2;
const MESSAGE_CODE: usize = 4;
const MESSAGE_STATUS: usize = 8;
const MESSAGE_REASON: usize = 12;
const MESSAGE_LENGTH: usize = 20;
const MESSAGE_SIZE: usize = 48;
const BROADCOM_OUI: [u8; 3] = [0x00, 0x10, 0x18];
const SUBTYPE_EVENT: u16 = 1;
/// Events kept while waiting for an answer.
const MAX_QUEUED_EVENTS: usize = 8;

/// Event codes (`BRCMF_E_*`).
pub mod event_code {
    #[allow(missing_docs)]
    pub const SET_SSID: u32 = 0;
    #[allow(missing_docs)]
    pub const AUTH: u32 = 3;
    #[allow(missing_docs)]
    pub const DEAUTH: u32 = 5;
    #[allow(missing_docs)]
    pub const DEAUTH_IND: u32 = 6;
    #[allow(missing_docs)]
    pub const ASSOC: u32 = 7;
    #[allow(missing_docs)]
    pub const DISASSOC: u32 = 11;
    #[allow(missing_docs)]
    pub const DISASSOC_IND: u32 = 12;
    #[allow(missing_docs)]
    pub const LINK: u32 = 16;
    #[allow(missing_docs)]
    pub const ESCAN_RESULT: u32 = 69;
}

/// `WLC_UP`, `WLC_SET_INFRA`, `WLC_SET_PM`, and the scan times `brcmf_config_dongle` sets
/// (`WLC_SET_SCAN_CHANNEL_TIME`, `_UNASSOC_TIME`, `_PASSIVE_TIME`), ms.
const IOCTL_UP: u32 = 2;
const IOCTL_SET_INFRA: u32 = 20;
const IOCTL_SET_PM: u32 = 86;
/// `WLC_SET_PM`'s values: `PM_OFF`, `PM_FAST` (`brcmf_cfg80211_set_power_mgmt`).
const PM_OFF: u32 = 0;
const PM_FAST: u32 = 2;
const IOCTL_SCAN_TIMES: [(u32, u32); 3] = [(185, 40), (187, 40), (258, 120)];
/// Events asked of the firmware for scanning and joining.
const EVENTS: [u32; 9] = [
    event_code::SET_SSID,
    event_code::AUTH,
    event_code::DEAUTH,
    event_code::DEAUTH_IND,
    event_code::ASSOC,
    event_code::DISASSOC,
    event_code::DISASSOC_IND,
    event_code::LINK,
    event_code::ESCAN_RESULT,
];
/// The event mask's bytes (`WL_EVENTING_MASK_LEN`).
const EVENT_MASK_BYTES: usize = 18;
/// `BRCMF_E_STATUS_PARTIAL`: more scan results follow.
const STATUS_PARTIAL: u32 = 8;

/// `struct brcmf_escan_params_le` with its `brcmf_scan_params_le` (`fwil_types.h`): version,
/// action, sync ID, then the scan parameters: the SSID, the BSSID at 44, the BSS type at 50, the
/// probe count and three times at 52-67 (-1 each for the firmware's defaults), no channels.
const SCAN_PARAMS_BYTES: usize = 72;
const SCAN_BSSID: usize = 44;
const SCAN_BSS_TYPE: usize = 50;
const SCAN_DEFAULTS: core::ops::Range<usize> = 52..68;
const SCAN_REQUEST_VERSION: u32 = 1;
const SCAN_ACTION_START: u16 = 1;
const SCAN_SYNC_ID: u16 = 0x1234;
const BSS_TYPE_ANY: u8 = 2;
/// `struct brcmf_escan_result_le` before its first entry, and offsets in
/// `struct brcmf_bss_info_le` (the 4412 crate's, checked by compiling the struct).
const RESULT_HEADER: usize = 12;
const BSS_LENGTH: usize = 4;
const BSS_BSSID: usize = 8;
const BSS_CAPABILITY: usize = 16;
const BSS_SSID_LENGTH: usize = 18;
const BSS_SSID: usize = 19;
const BSS_CHANSPEC: usize = 72;
const BSS_RSSI: usize = 78;
const BSS_N_CAPABLE: usize = 81;
const BSS_CONTROL_CHANNEL: usize = 88;
const BSS_IE_OFFSET: usize = 116;
const BSS_IE_LENGTH: usize = 120;
const BSS_FIXED_SIZE: usize = 128;
/// The privacy capability bit, and the RSN and vendor element IDs; WPA's vendor prefix.
const CAPABILITY_PRIVACY: u16 = 1 << 4;
const IE_RSN: u8 = 48;
const IE_VENDOR: u8 = 221;
const WPA_VENDOR_PREFIX: [u8; 4] = [0x00, 0x50, 0xF2, 0x01];

/// What a network asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Security {
    /// Nothing.
    Open,
    /// The privacy bit without WPA elements.
    Wep,
    /// A WPA vendor element.
    Wpa,
    /// An RSN element.
    Wpa2,
}

/// A network seen in a scan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bss {
    /// The access point's address.
    pub bssid: [u8; 6],
    /// The network's name, its first [`ssid_length`](Self::ssid_length) bytes.
    pub ssid: [u8; 32],
    /// Bytes of the name; 0 for a hidden network.
    pub ssid_length: u8,
    /// Signal strength, dBm.
    pub rssi: i16,
    /// The control channel.
    pub channel: u8,
    #[allow(missing_docs)]
    pub security: Security,
}

/// Reads one entry of a scan's results, and finds its RSN element, with its header.
fn parse_bss(bss: &[u8]) -> Option<(Bss, &[u8])> {
    let le16 = |at: usize| u16::from_le_bytes([bss[at], bss[at + 1]]);
    let le32 = |at: usize| u32::from_le_bytes([bss[at], bss[at + 1], bss[at + 2], bss[at + 3]]);
    if bss.len() < BSS_FIXED_SIZE {
        return None;
    }
    let ssid_length = bss[BSS_SSID_LENGTH].min(32);
    let mut ssid = [0; 32];
    ssid[..usize::from(ssid_length)].copy_from_slice(&bss[BSS_SSID..BSS_SSID + usize::from(ssid_length)]);
    let mut bssid = [0; 6];
    bssid.copy_from_slice(&bss[BSS_BSSID..BSS_BSSID + 6]);
    // The chanspec's low byte is the centre of a wide channel; 802.11n gives the control one.
    let channel = if bss[BSS_N_CAPABLE] != 0 { bss[BSS_CONTROL_CHANNEL] } else { le16(BSS_CHANSPEC) as u8 };
    let mut security = if le16(BSS_CAPABILITY) & CAPABILITY_PRIVACY != 0 { Security::Wep } else { Security::Open };
    let start = usize::from(le16(BSS_IE_OFFSET));
    let elements = bss.get(start..start.checked_add(le32(BSS_IE_LENGTH) as usize)?)?;
    let mut rest = elements;
    let mut rsn: &[u8] = &[];
    while let [id, length, tail @ ..] = rest {
        let Some(body) = tail.get(..usize::from(*length)) else { break };
        if *id == IE_RSN {
            security = Security::Wpa2;
            rsn = &rest[..2 + body.len()];
        } else if *id == IE_VENDOR && body.starts_with(&WPA_VENDOR_PREFIX) && security != Security::Wpa2 {
            security = Security::Wpa;
        }
        rest = &tail[usize::from(*length)..];
    }
    Some((Bss { bssid, ssid, ssid_length, rssi: le16(BSS_RSSI) as i16, channel, security }, rsn))
}

/// `BRCMF_E_STATUS_SUCCESS`, and the link-up bit of an event's flags.
const STATUS_SUCCESS: u32 = 0;
const EVENT_FLAG_LINK: u16 = 1;

/// `WLC_SET_SSID` (the older join), `WLC_DISASSOC` with reason 3 (the station leaves), and the
/// `brcmf_scb_val_le` it takes.
const IOCTL_SET_SSID: u32 = 26;
const IOCTL_DISASSOC: u32 = 52;
const REASON_LEAVING: u32 = 3;
const SCB_VAL_BYTES: usize = 12;

/// EAPOL's Ethernet type, the Ethernet header, the longest EAPOL frame taken, and how long
/// message 4 gets to leave the chip before its key goes in (or the chip would encrypt it; a
/// choice, not measured).
pub const ETHERTYPE_EAPOL: u16 = 0x888E;
const ETHERNET_HEADER: usize = 14;
const EAPOL_MAX: usize = 512;
const MESSAGE_4_SETTLE_MS: u64 = 20;

/// `WPA2_AUTH_PSK`, `AES_ENABLED`, open authentication.
const WPA2_AUTH_PSK: u32 = 0x80;
const AES_ENABLED: u32 = 4;
const AUTH_OPEN: u32 = 0;
/// `struct brcmf_ext_join_params_le` without channels: the SSID, the scan type at 36, four
/// defaults at 40-55 (-1 each), the BSSID at 56. The older `struct brcmf_join_params`: the
/// SSID, the BSSID at 36.
const JOIN_PARAMS_BYTES: usize = 68;
const JOIN_SCAN_TYPE: usize = 36;
const JOIN_SCAN_DEFAULTS: core::ops::Range<usize> = 40..56;
const JOIN_BSSID: usize = 56;
const OLD_JOIN_BYTES: usize = 52;
const OLD_JOIN_BSSID: usize = 36;

/// `struct brcmf_wsec_key_le` and its offsets (the 4412 crate's, checked by compiling it).
const KEY_BYTES: usize = 164;
const KEY_INDEX: usize = 0;
const KEY_LENGTH: usize = 4;
const KEY_DATA: usize = 8;
const KEY_ALGORITHM: usize = 112;
const KEY_FLAGS: usize = 116;
const KEY_IV_INITIALIZED: usize = 132;
const KEY_RX_IV_HIGH: usize = 140;
const KEY_RX_IV_LOW: usize = 144;
const KEY_PEER: usize = 156;
const KEY_ALGORITHM_AES: u32 = 4;
const KEY_FLAG_PRIMARY: u32 = 1 << 1;

/// What [`Bcm4335::receive`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Incoming<'a> {
    /// Nothing waits.
    Nothing,
    /// An event.
    Event(Event),
    /// An Ethernet frame, valid until the next call.
    Ethernet(&'a [u8]),
}

/// What happened while serving a connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activity {
    /// The firmware told of something.
    Event(Event),
    /// A handshake message came and was answered.
    Handshake(wpa::Message),
    /// A handshake message was ignored.
    Ignored(wpa::Error),
}

/// What `cisdump` reads (`CIS_BUF_SIZE` for chips other than the 4330 and 4334).
pub const CIS_BYTES: usize = 512;
/// The CIS tuple tags `dhd_check_module_cid` looks for.
const CIS_TUPLE_START: u8 = 0x80;
const CIS_TUPLE_VENDOR: u8 = 0x81;

/// An event from the firmware.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    /// What happened ([`event_code`]).
    pub code: u32,
    /// How it went (`BRCMF_E_STATUS_*`, 0 success).
    pub status: u32,
    /// Why.
    pub reason: u32,
    /// Flags; bit 0 is "link up" for a link event.
    pub flags: u16,
}

/// Firmware bytes checked per read-back.
const VERIFY_CHUNK: usize = 2048;
/// Room for the packed NVRAM.
pub const NVRAM_MAX: usize = 4096;
/// `sdpcm_shared`'s version (the low byte of its flags) that this reads at most.
const SHARED_VERSION_MAX: u32 = 3;
/// Console bytes [`Bcm4335::console`] reads at most.
pub const CONSOLE_MAX: usize = 2048;

/// Most cores a scan keeps.
pub const MAX_CORES: usize = 16;

/// Why a chip operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// The host failed.
    Host(dw_mmc::Error),
    /// The card protocol failed.
    Sdio(sdio::Error),
    /// The chip's clock control did not take the request: asked, read.
    ClockControl(u8, u8),
    /// The slow clock (ALP) did not come up: the register's last value.
    AlpTimeout(u8),
    /// The fast clock (HT) did not come up after the firmware started: the register's last
    /// value.
    HtTimeout(u8),
    /// The ID register is not a 4335's on an AXI backplane.
    WrongChip(u32),
    /// A core the chip should have is not in its table.
    CoreMissing(u16),
    /// The RAM size read from the Cortex-R4 is 0 or implausible.
    BadRamSize(u32),
    /// The firmware or NVRAM is empty or does not fit in RAM, or the NVRAM text has no entries.
    BadImage,
    /// What was written to the chip's RAM read back differently: the address, the byte read.
    VerifyFailed(u32, u8),
    /// [`attach`](Bcm4335::attach) or [`load_firmware`](Bcm4335::load_firmware) has not run.
    NotAttached,
    /// Another [`Bcm4335`] holds the frame buffer: there is one chip.
    InUse,
    /// A frame's header is not valid: its first word.
    BadFrame(u32),
    /// A frame or message that does not fit.
    BadLength,
    /// The firmware did not answer in time.
    NoAnswer,
    /// The firmware says it has stopped: the mailbox data.
    FirmwareHalted(u32),
    /// The firmware refused a command, with its error code (`BCME_*`, negative).
    Firmware(i32),
    /// A scan did not finish in the time given.
    ScanTimeout,
    /// Joining did not finish in the time given.
    JoinTimeout,
    /// The firmware could not join: its status and reason.
    JoinFailed {
        /// `BRCMF_E_STATUS_*`.
        status: u32,
        /// `BRCMF_E_REASON_*`.
        reason: u32,
    },
    /// The network ended the connection, or the link went down.
    Disconnected {
        /// The event that told.
        event: u32,
        /// The IEEE 802.11 reason; 15, a handshake that timed out, is how a wrong passphrase
        /// looks from here.
        reason: u32,
    },
    /// The handshake cannot go on.
    Wpa(wpa::Error),
    /// The core table is not one this code reads.
    BadCoreTable,
}

impl From<dw_mmc::Error> for Error {
    fn from(error: dw_mmc::Error) -> Self {
        Self::Host(error)
    }
}

impl From<sdio::Error> for Error {
    fn from(error: sdio::Error) -> Self {
        Self::Sdio(error)
    }
}

/// The chip's ID register (chip common, offset 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChipId(pub u32);

impl ChipId {
    /// The chip's number, 0x4335.
    pub const fn chip(&self) -> u16 {
        self.0 as u16
    }

    /// Its revision: 0 is A0, 1 is B0 (the kernel's `_a0` firmware is for 0).
    pub const fn revision(&self) -> u8 {
        ((self.0 >> 16) & 0xF) as u8
    }

    /// The package option, bits 20-23.
    pub const fn package(&self) -> u8 {
        ((self.0 >> 20) & 0xF) as u8
    }

    /// The backplane type: 1 is AXI (`SOCI_AI`).
    pub const fn backplane_type(&self) -> u8 {
        ((self.0 >> 28) & 0xF) as u8
    }
}

/// One core on the chip's backplane.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Core {
    /// Its kind ([`core_id`]).
    pub id: u16,
    /// Its revision.
    pub revision: u8,
    /// Its registers.
    pub base: u32,
    /// Its wrapper, which resets it and gates its clock.
    pub wrapper: u32,
}

/// The pins and lines, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinState {
    /// `WLAN_EN`: function, level.
    pub wlan_enable: (u32, bool),
    /// `BT_EN`: function, level.
    pub bt_enable: (u32, bool),
    /// `HOST_WAKE`: function, pull bits, level.
    pub host_wake: (u32, u32, bool),
    /// The SDIO pins' functions.
    pub sdio: [u32; 6],
}

/// The pins as they are.
pub fn pin_state() -> PinState {
    PinState {
        wlan_enable: (WLAN_ENABLE.function(), WLAN_ENABLE.read()),
        bt_enable: (BT_ENABLE.function(), BT_ENABLE.read()),
        host_wake: (
            HOST_WAKE.function(),
            HOST_WAKE.pull_bits(),
            HOST_WAKE.read(),
        ),
        sdio: SDIO_PINS.map(|pin| pin.function()),
    }
}

/// Holds the chip in reset (`WLAN_EN` low) and puts the SDIO pins back to inputs, as the
/// kernel's off tables do.
pub fn power_off() {
    WLAN_ENABLE.set_output(false);
    for pin in SDIO_PINS {
        pin.set_input(Pull::None);
    }
}

/// Powers the chip up as `brcm_wlan_power(1, true)` and `brcm_wlan_set_carddetect(1)` do, and
/// waits for it to start. Returns whether the B0 workaround raised `BT_EN`.
pub fn power_on() -> bool {
    let mct = Mct::new();
    WLAN_ENABLE.set_output(false);
    HOST_WAKE.set_input(Pull::Down);
    let workaround = !BT_ENABLE.read() || BT_ENABLE.function() != 1;
    if workaround {
        BT_ENABLE.set_output(true);
        mct.delay_ms(BT_WORKAROUND_MS);
    }
    mct.delay_us(200);
    WLAN_ENABLE.set_output(true);
    if workaround {
        BT_ENABLE.set_output(false);
    }
    for pin in SDIO_PINS {
        pin.set_function(SDIO_FUNCTION, Pull::None);
        pin.set_drive(Drive::X4);
    }
    for pin in OTHER_PINS {
        pin.set_function(SDIO_FUNCTION, Pull::Up);
        pin.set_drive(Drive::X4);
    }
    mct.delay_ms(POWER_UP_MS);
    workaround
}

/// The chip, its card started.
#[derive(Debug)]
pub struct Bcm4335 {
    card: Sdio,
    window: u32,
    cores: [Core; MAX_CORES],
    core_count: usize,
    ram_size: u32,
    pmu_revision: u8,
    reset_vector: u32,
    nvram_token: u32,
    frame: Frame,
    frames_pending: bool,
    frames_read: u32,
    /// After a NAK, frames are not read until the chip says it has handled it.
    rx_skip: bool,
    /// The lengths the last glom descriptor gave, for the superframe that follows it.
    glom_lengths: [u16; MAX_GLOM],
    glom_count: usize,
    /// The frames of the superframe in `frame` still to hand out: channel, start, end.
    glom_frames: [(u8, usize, usize); MAX_GLOM],
    glom_next: usize,
    glom_frames_count: usize,
    superframes: u32,
    bad_frames: u32,
    /// The last frames' first two words and the bytes read of each, oldest first.
    history: [(u32, u32, usize); FRAME_HISTORY],
    /// The first bytes of the last bad frame.
    last_bad: [u8; FIRST_READ],
    tx_sequence: u8,
    tx_limit: u8,
    request_id: u16,
    queued_events: [Option<Event>; MAX_QUEUED_EVENTS],
    associated: bool,
}

/// What [`Bcm4335::load_firmware`] wrote.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoadInfo {
    /// Firmware bytes, at [`RAM_BASE`].
    pub code_bytes: usize,
    /// The first word of the firmware: the reset instruction, which goes to address 0.
    pub reset_vector: u32,
    /// Bytes of NVRAM after packing, and where they went.
    pub nvram_bytes: usize,
    #[allow(missing_docs)]
    pub nvram_address: u32,
    /// Time for the writes and for the read-back, µs.
    pub write_us: u64,
    #[allow(missing_docs)]
    pub verify_us: u64,
}

/// The firmware's `sdpcm_shared` structure, whose address it leaves in the last word of RAM
/// once it runs (`brcmf_sdio_readshared`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shared {
    /// Where it is.
    pub address: u32,
    /// Its version (low byte) and flags (`SDPCM_SHARED_*`: 0x100 assert built, 0x200 assert
    /// seen, 0x400 trap seen).
    pub flags: u32,
    /// Where a trap left its registers, and an assertion its expression, file and line.
    pub trap_address: u32,
    #[allow(missing_docs)]
    pub assert_expression: u32,
    #[allow(missing_docs)]
    pub assert_file: u32,
    #[allow(missing_docs)]
    pub assert_line: u32,
    /// The firmware's console (`hnd_cons_t`).
    pub console_address: u32,
}

impl Bcm4335 {
    /// Starts the card on a chip just powered by [`power_on`]: the host from reset, 1 bit at
    /// 400 kHz, then 4 bits if `four_bits` at the highest rate not above `data_hz` (switching
    /// the card to high speed first above [`DEFAULT_SPEED_MAX_HZ`]), block sizes, function 1 on.
    /// Returns the rate too.
    pub fn start(host: DwMmc, data_hz: u32, four_bits: bool) -> Result<(Self, u32), Error> {
        host.init()?;
        host.set_clock(IDENTIFY_HZ)?;
        let card = Sdio::start(host)?;
        if four_bits {
            card.set_bus_4bit()?;
        }
        if data_hz > DEFAULT_SPEED_MAX_HZ {
            card.enable_high_speed()?;
        }
        let rate = host.set_clock(data_hz)?;
        card.set_block_size(FUNCTION1, FUNCTION1_BLOCK_SIZE)?;
        card.set_block_size(FUNCTION2, FUNCTION2_BLOCK_SIZE)?;
        card.enable_function(FUNCTION1, FUNCTION1_READY_MS)?;
        let chip = Self {
            card,
            window: u32::MAX,
            cores: [Core::default(); MAX_CORES],
            core_count: 0,
            ram_size: 0,
            pmu_revision: 0,
            reset_vector: 0,
            nvram_token: 0,
            frame: Frame::take().ok_or(Error::InUse)?,
            frames_pending: false,
            frames_read: 0,
            rx_skip: false,
            glom_lengths: [0; MAX_GLOM],
            glom_count: 0,
            glom_frames: [(0, 0, 0); MAX_GLOM],
            glom_next: 0,
            glom_frames_count: 0,
            superframes: 0,
            bad_frames: 0,
            history: [(0, 0, 0); FRAME_HISTORY],
            last_bad: [0; FIRST_READ],
            tx_sequence: FIRST_TX_SEQUENCE,
            tx_limit: 0,
            request_id: 0,
            queued_events: [None; MAX_QUEUED_EVENTS],
            associated: false,
        };
        Ok((chip, rate))
    }

    /// The card under the chip.
    pub const fn card(&self) -> Sdio {
        self.card
    }

    fn set_window(&mut self, address: u32) -> Result<(), Error> {
        let window = address & WINDOW_MASK;
        if window != self.window {
            for (i, byte) in window.to_le_bytes()[1..].iter().enumerate() {
                self.card
                    .write_byte(FUNCTION1, REG_WINDOW_LOW + i as u32, *byte)?;
            }
            self.window = window;
        }
        Ok(())
    }

    /// Reads a 32-bit register of the backplane.
    pub fn read_register(&mut self, address: u32) -> Result<u32, Error> {
        self.set_window(address)?;
        let offset = (address & WINDOW_OFFSET_MASK) | WINDOW_ACCESS_32BIT;
        let mut bytes = [0; 4];
        self.card.read(
            FUNCTION1,
            offset,
            true,
            usize::from(FUNCTION1_BLOCK_SIZE),
            &mut bytes,
        )?;
        Ok(u32::from_le_bytes(bytes))
    }

    /// Writes a 32-bit register of the backplane.
    pub fn write_register(&mut self, address: u32, value: u32) -> Result<(), Error> {
        self.set_window(address)?;
        let offset = (address & WINDOW_OFFSET_MASK) | WINDOW_ACCESS_32BIT;
        self.card.write(
            FUNCTION1,
            offset,
            true,
            usize::from(FUNCTION1_BLOCK_SIZE),
            &value.to_le_bytes(),
        )?;
        Ok(())
    }

    /// Starts the chip's slow clock (ALP) and forces it on, as `brcmf_sdio_probe_attach` does.
    /// Returns the clock control register.
    pub fn start_slow_clock(&self) -> Result<u8, Error> {
        let mct = Mct::new();
        self.card
            .write_byte(FUNCTION1, REG_CHIP_CLOCK, CLOCK_REQUEST_ALP)?;
        let mut value = self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?;
        if value & !CLOCK_AVAILABLE_BITS != CLOCK_REQUEST_ALP {
            return Err(Error::ClockControl(CLOCK_REQUEST_ALP, value));
        }
        let begin = mct.micros();
        while value & CLOCK_ALP_AVAILABLE == 0 {
            if mct.micros() - begin > CLOCK_TIMEOUT_MS * 1000 {
                return Err(Error::AlpTimeout(value));
            }
            value = self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?;
        }
        self.card
            .write_byte(FUNCTION1, REG_CHIP_CLOCK, CLOCK_FORCE_ALP)?;
        mct.delay_us(CLOCK_FORCE_SETTLE_US);
        self.card.write_byte(FUNCTION1, REG_PULL_UPS, 0)?;
        Ok(self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?)
    }

    /// Reads the chip's ID register. Needs the slow clock.
    pub fn chip_id(&mut self) -> Result<ChipId, Error> {
        Ok(ChipId(self.read_register(ENUM_BASE)?))
    }

    /// The cores found by [`scan_cores`](Self::scan_cores).
    pub fn cores(&self) -> &[Core] {
        &self.cores[..self.core_count]
    }

    fn next_descriptor(&mut self, at: &mut u32) -> Result<(u32, u32), Error> {
        let value = self.read_register(*at)?;
        *at += 4;
        let mut kind = value & DESC_TYPE_MASK;
        if kind & !DESC_SIZE_GT32 == DESC_ADDRESS {
            kind = DESC_ADDRESS;
        }
        Ok((value, kind))
    }

    /// The registers and wrapper of the component just read; `None` if it has neither.
    fn core_addresses(&mut self, at: &mut u32) -> Result<Option<(u32, u32)>, Error> {
        let (_, first) = self.next_descriptor(at)?;
        let wrapper_type = match first {
            DESC_MASTER_PORT => SLAVE_TYPE_MWRAP,
            DESC_ADDRESS => {
                *at -= 4;
                SLAVE_TYPE_SWRAP
            }
            _ => {
                *at -= 4;
                return Ok(None);
            }
        };
        let (mut base, mut wrapper) = (0, 0);
        for _ in 0..EROM_MAX_ENTRIES {
            let (value, kind) = self.next_descriptor(at)?;
            match kind {
                DESC_END => {
                    *at -= 4;
                    return Ok(None);
                }
                DESC_COMPONENT => {
                    *at -= 4;
                    return Ok(Some((base, wrapper)));
                }
                DESC_ADDRESS => {}
                _ => continue,
            }
            if value & DESC_SIZE_GT32 != 0 {
                self.next_descriptor(at)?;
            }
            let size = (value >> SLAVE_SIZE_SHIFT) & SLAVE_SIZE_MASK;
            if size == SLAVE_SIZE_DESC {
                let (size_entry, _) = self.next_descriptor(at)?;
                if size_entry & DESC_SIZE_GT32 != 0 {
                    self.next_descriptor(at)?;
                }
            }
            if size <= SLAVE_SIZE_8K {
                let slave = (value >> SLAVE_TYPE_SHIFT) & SLAVE_TYPE_MASK;
                if base == 0 && slave == SLAVE_TYPE_SLAVE {
                    base = value & SLAVE_BASE_MASK;
                }
                if wrapper == 0 && slave == wrapper_type {
                    wrapper = value & SLAVE_BASE_MASK;
                }
            }
            if base != 0 && wrapper != 0 {
                return Ok(Some((base, wrapper)));
            }
        }
        Err(Error::BadCoreTable)
    }

    /// Reads the chip's core table (its enumeration ROM, `brcmf_chip_dmp_erom_scan`).
    pub fn scan_cores(&mut self) -> Result<&[Core], Error> {
        let mut at = self.read_register(ENUM_BASE + CC_EROM_POINTER)?;
        self.core_count = 0;
        for _ in 0..EROM_MAX_ENTRIES {
            let (value, kind) = self.next_descriptor(&mut at)?;
            if kind == DESC_END {
                return Ok(self.cores());
            }
            if value & DESC_VALID == 0 || kind != DESC_COMPONENT {
                continue;
            }
            let id = ((value >> COMP_PART_SHIFT) & COMP_PART_MASK) as u16;
            let (second, second_kind) = self.next_descriptor(&mut at)?;
            if second_kind != DESC_COMPONENT {
                return Err(Error::BadCoreTable);
            }
            let wrappers = ((second >> COMP_MWRAP_SHIFT) & COMP_WRAP_MASK)
                + ((second >> COMP_SWRAP_SHIFT) & COMP_WRAP_MASK);
            if wrappers == 0 && id != core_id::PMU && id != core_id::GCI {
                continue;
            }
            let Some((base, wrapper)) = self.core_addresses(&mut at)? else {
                continue;
            };
            let revision = (second >> COMP_REVISION_SHIFT) as u8;
            *self
                .cores
                .get_mut(self.core_count)
                .ok_or(Error::BadCoreTable)? = Core {
                id,
                revision,
                base,
                wrapper,
            };
            self.core_count += 1;
        }
        Err(Error::BadCoreTable)
    }

    /// The core of kind `id`, from [`scan_cores`](Self::scan_cores).
    pub fn core(&self, id: u16) -> Result<Core, Error> {
        self.cores().iter().find(|core| core.id == id).copied().ok_or(Error::CoreMissing(id))
    }

    /// Bytes of RAM, from [`attach`](Self::attach).
    pub const fn ram_size(&self) -> u32 {
        self.ram_size
    }

    /// The PMU's revision, from [`attach`](Self::attach).
    pub const fn pmu_revision(&self) -> u8 {
        self.pmu_revision
    }

    fn core_disable(&mut self, core: Core, pre_reset: u32, in_reset: u32) -> Result<(), Error> {
        let wrapper = core.wrapper;
        if self.read_register(wrapper + WRAP_RESET)? & RESET_ASSERT == 0 {
            self.write_register(wrapper + WRAP_IOCTL, pre_reset | IOCTL_FORCE_GATED | IOCTL_CLOCK)?;
            self.read_register(wrapper + WRAP_IOCTL)?;
            self.write_register(wrapper + WRAP_RESET, RESET_ASSERT)?;
            Mct::new().delay_us(RESET_ASSERT_WAIT_US);
        }
        self.write_register(wrapper + WRAP_IOCTL, in_reset | IOCTL_FORCE_GATED | IOCTL_CLOCK)?;
        self.read_register(wrapper + WRAP_IOCTL)?;
        Ok(())
    }

    /// Resets a core as `brcmf_chip_ai_resetcore` does: wrapper control `pre_reset` before the
    /// reset, `in_reset` during it, `after` once out of it.
    fn core_reset(&mut self, core: Core, pre_reset: u32, in_reset: u32, after: u32) -> Result<(), Error> {
        self.core_disable(core, pre_reset, in_reset)?;
        for _ in 0..RESET_RELEASE_TRIES {
            if self.read_register(core.wrapper + WRAP_RESET)? & RESET_ASSERT == 0 {
                break;
            }
            self.write_register(core.wrapper + WRAP_RESET, 0)?;
            Mct::new().delay_us(RESET_RELEASE_WAIT_US);
        }
        self.write_register(core.wrapper + WRAP_IOCTL, after | IOCTL_CLOCK)?;
        self.read_register(core.wrapper + WRAP_IOCTL)?;
        Ok(())
    }

    /// The Cortex-R4's RAM, from its TCM banks (`brcmf_chip_tcm_ramsize`, `si_tcm_size`).
    fn read_ram_size(&mut self, arm: Core) -> Result<u32, Error> {
        let capabilities = self.read_register(arm.base + ARMCR4_CAP)?;
        let banks =
            (capabilities & ARMCR4_TCBANB_MASK) + ((capabilities >> ARMCR4_TCBBNB_SHIFT) & ARMCR4_TCBANB_MASK);
        let mut size = 0;
        for bank in 0..banks {
            self.write_register(arm.base + ARMCR4_BANK_INDEX, bank)?;
            let info = self.read_register(arm.base + ARMCR4_BANK_INFO)?;
            size += ((info & ARMCR4_BSZ_MASK) + 1) * ARMCR4_BSZ_MULT;
        }
        if size == 0 || size > 4 * 1024 * 1024 {
            return Err(Error::BadRamSize(size));
        }
        Ok(size)
    }

    /// Gets the chip ready for [`load_firmware`](Self::load_firmware), as `brcmf_sdio_probe_attach`
    /// and `brcmf_chip_cr4_set_passive` (bcmdhd's `dhdsdio_download_state(TRUE)`) do: the slow
    /// clock, the ID checked, the cores, the Cortex-R4 halted out of reset, the 802.11 core reset,
    /// the RAM size, the SDIO core kept awake, an SDIO reset made to reset the backplane, a
    /// backplane reset made to reload the PMU. Returns the ID register.
    pub fn attach(&mut self) -> Result<ChipId, Error> {
        self.start_slow_clock()?;
        let id = self.chip_id()?;
        if id.chip() != CHIP_ID_4335 || id.backplane_type() != 1 {
            return Err(Error::WrongChip(id.0));
        }
        self.scan_cores()?;

        let common = self.core(core_id::COMMON)?;
        let capabilities = self.read_register(common.base + CC_CAPABILITIES)?;
        let capabilities_ext = self.read_register(common.base + CC_CAPABILITIES_EXT)?;
        let separate = common.revision >= CC_REV_SEPARATE_PMU && capabilities_ext & CC_CAP_EXT_AOB != 0;
        let pmu = if separate { self.core(core_id::PMU).unwrap_or(common) } else { common };
        if capabilities & CC_CAP_PMU != 0 {
            self.pmu_revision = (self.read_register(pmu.base + CC_PMU_CAPABILITIES)? & PMU_CAP_REV_MASK) as u8;
        }

        let arm = self.core(core_id::ARM_CR4)?;
        let control = self.read_register(arm.wrapper + WRAP_IOCTL)?;
        self.core_reset(arm, control & CPU_HALT, CPU_HALT, CPU_HALT)?;
        let radio = self.core(core_id::IEEE80211)?;
        self.core_reset(radio, D11_PHY_RESET | D11_PHY_CLOCK, D11_PHY_CLOCK, D11_PHY_CLOCK)?;
        self.ram_size = self.read_ram_size(arm)?;

        let sdio = self.core(core_id::SDIO)?;
        if sdio.revision >= SDIO_CORE_REV_KEEP_ON {
            let sleep = self.card.read_byte(FUNCTION1, REG_SLEEP)?;
            if sleep & SLEEP_KEEP_ON == 0 {
                self.card.write_byte(FUNCTION1, REG_SLEEP, sleep | SLEEP_KEEP_ON)?;
            }
        }
        let card_control = self.card.read_byte(0, CCCR_BRCM_CARD_CONTROL)?;
        self.card.write_byte(0, CCCR_BRCM_CARD_CONTROL, card_control | CARD_CONTROL_WLAN_RESET)?;
        let value = self.read_register(pmu.base + CC_PMU_CONTROL)?;
        self.write_register(pmu.base + CC_PMU_CONTROL, value | PMU_CONTROL_RESOURCE_RELOAD)?;
        Ok(id)
    }

    fn window_chunk(&mut self, address: u32, length: usize) -> Result<(usize, u32), Error> {
        self.set_window(address)?;
        let offset = address & WINDOW_OFFSET_MASK;
        let chunk = length.min((WINDOW_SIZE - offset) as usize);
        Ok((chunk, offset | WINDOW_ACCESS_32BIT))
    }

    /// Writes `data`, a whole number of words, to the chip's memory.
    pub fn write_memory(&mut self, mut address: u32, mut data: &[u8]) -> Result<(), Error> {
        while !data.is_empty() {
            let (chunk, offset) = self.window_chunk(address, data.len())?;
            self.card.write(FUNCTION1, offset, true, usize::from(FUNCTION1_BLOCK_SIZE), &data[..chunk])?;
            data = &data[chunk..];
            address += chunk as u32;
        }
        Ok(())
    }

    /// Reads `data`, a whole number of words, from the chip's memory.
    pub fn read_memory(&mut self, mut address: u32, mut data: &mut [u8]) -> Result<(), Error> {
        while !data.is_empty() {
            let (chunk, offset) = self.window_chunk(address, data.len())?;
            let (now, rest) = data.split_at_mut(chunk);
            self.card.read(FUNCTION1, offset, true, usize::from(FUNCTION1_BLOCK_SIZE), now)?;
            data = rest;
            address += chunk as u32;
        }
        Ok(())
    }

    /// Writes `data` of any length, zero-padded to a word; returns the time it took in µs.
    fn write_padded(&mut self, address: u32, data: &[u8]) -> Result<u64, Error> {
        let mct = Mct::new();
        let begin = mct.micros();
        let whole = data.len() & !3;
        self.write_memory(address, &data[..whole])?;
        if whole != data.len() {
            let mut tail = [0; 4];
            tail[..data.len() - whole].copy_from_slice(&data[whole..]);
            self.write_memory(address + whole as u32, &tail)?;
        }
        Ok(mct.micros() - begin)
    }

    /// Reads back what [`write_padded`](Self::write_padded) wrote and compares; returns µs.
    fn verify(&mut self, address: u32, data: &[u8]) -> Result<u64, Error> {
        let mct = Mct::new();
        let begin = mct.micros();
        let mut read = [0u8; VERIFY_CHUNK];
        let mut at = 0;
        while at < data.len() {
            let now = (data.len() - at).min(VERIFY_CHUNK);
            self.read_memory(address + at as u32, &mut read[..now.next_multiple_of(4)])?;
            if let Some(i) = (0..now).find(|&i| read[i] != data[at + i]) {
                return Err(Error::VerifyFailed(address + (at + i) as u32, read[i]));
            }
            at += now;
        }
        Ok(mct.micros() - begin)
    }

    /// Writes the firmware to RAM and the NVRAM (`nvram_text`, the file's text, packed here) to
    /// its top, and reads both back, as `dhdsdio_download_code_file` and `dhdsdio_write_vars`
    /// do, with only the slow clock meanwhile. Call [`attach`](Self::attach) first.
    pub fn load_firmware(&mut self, code: &[u8], nvram_text: &[u8]) -> Result<LoadInfo, Error> {
        if self.ram_size == 0 {
            return Err(Error::NotAttached);
        }
        let mut packed = [0u8; NVRAM_MAX];
        let nvram_bytes = crate::nvram::pack(nvram_text, &mut packed).ok_or(Error::BadImage)?;
        if code.len() < 4 || code.len().next_multiple_of(4) + nvram_bytes > self.ram_size as usize {
            return Err(Error::BadImage);
        }
        self.card.write_byte(FUNCTION1, REG_CHIP_CLOCK, CLOCK_ALP_ONLY)?;
        self.wait_clock(CLOCK_ALP_AVAILABLE).map_err(Error::AlpTimeout)?;

        let mut write_us = self.write_padded(RAM_BASE, code)?;
        let nvram_address = RAM_BASE + self.ram_size - nvram_bytes as u32;
        write_us += self.write_padded(nvram_address, &packed[..nvram_bytes])?;
        let verify_us = self.verify(RAM_BASE, code)? + self.verify(nvram_address, &packed[..nvram_bytes])?;

        self.reset_vector = u32::from_le_bytes([code[0], code[1], code[2], code[3]]);
        let token = &packed[nvram_bytes - 4..nvram_bytes];
        self.nvram_token = u32::from_le_bytes([token[0], token[1], token[2], token[3]]);
        Ok(LoadInfo {
            code_bytes: code.len(),
            reset_vector: self.reset_vector,
            nvram_bytes,
            nvram_address,
            write_us,
            verify_us,
        })
    }

    fn wait_clock(&self, available: u8) -> Result<u8, u8> {
        let mct = Mct::new();
        let begin = mct.micros();
        let mut value = 0;
        while mct.micros() - begin < CLOCK_TIMEOUT_MS * 1000 {
            value = self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK).map_err(|_| value)?;
            if value & available != 0 {
                return Ok(value);
            }
        }
        Err(value)
    }

    /// Runs what [`load_firmware`](Self::load_firmware) loaded, as `brcmf_chip_cr4_set_active`
    /// and bcmdhd's `dhdsdio_download_state(FALSE)` do (the SDIO core's interrupts cleared, the
    /// reset instruction at address 0, the Cortex-R4 out of halt), then opens the frame channel
    /// as `brcmf_sdio_bus_preinit` and `dhdsdio_init` do: the fast clock forced on, the protocol
    /// version in the mailbox, function 2 enabled once the firmware makes it ready, the host
    /// interrupt mask, the watermark. Returns the clock control register and the ms function 2
    /// took to be ready.
    pub fn start_firmware(&mut self) -> Result<(u8, u64), Error> {
        if self.reset_vector == 0 {
            return Err(Error::NotAttached);
        }
        let sdio = self.core(core_id::SDIO)?;
        self.write_register(sdio.base + SDIO_INT_STATUS, u32::MAX)?;
        self.write_memory(0, &self.reset_vector.to_le_bytes())?;
        let arm = self.core(core_id::ARM_CR4)?;
        self.core_reset(arm, CPU_HALT, 0, 0)?;

        self.card.write_byte(FUNCTION1, REG_CHIP_CLOCK, 0)?;
        self.card.write_byte(FUNCTION1, REG_CHIP_CLOCK, CLOCK_REQUEST_HT)?;
        let clock = self.wait_clock(CLOCK_HT_AVAILABLE).map_err(Error::HtTimeout)?;
        self.card.write_byte(FUNCTION1, REG_CHIP_CLOCK, clock | CLOCK_FORCE_HT)?;

        self.write_register(sdio.base + SDIO_TO_CHIP_MAILBOX_DATA, MAILBOX_PROTOCOL_VERSION)?;
        let mct = Mct::new();
        let begin = mct.micros();
        self.card.enable_function(FUNCTION2, FUNCTION2_READY_MS)?;
        let ready_ms = (mct.micros() - begin) / 1000;
        self.write_register(sdio.base + SDIO_HOST_INT_MASK, HOST_INT_MASK)?;
        self.card.write_byte(FUNCTION1, REG_WATERMARK, DEFAULT_WATERMARK)?;
        Ok((self.card.read_byte(FUNCTION1, REG_CHIP_CLOCK)?, ready_ms))
    }

    /// Has the chip drive [`HOST_WAKE`] high while its SDIO core has something for the host
    /// (`brcmf_sdio_bus_preinit`'s separate interrupt, `bcmsdh.c:143-154`: the 4412 crate's
    /// BCM4334 measured it), and makes the pin an input without a pull. Call it after
    /// [`start_firmware`](Self::start_firmware), which sets what the core reports. Nothing here
    /// takes the line's interrupt: see `embassy::wifi`, which looks at its pending bit.
    pub fn enable_host_wake(&mut self) -> Result<(), Error> {
        // (given to its wake-up interrupt already, `embassy::wifi`: kept so, the pull off)
        const FUNCTION_EINT: u32 = 0xF;
        if HOST_WAKE.function() == FUNCTION_EINT {
            HOST_WAKE.set_function(FUNCTION_EINT, Pull::None);
        } else {
            HOST_WAKE.set_input(Pull::None);
        }
        let enables = self.card.read_byte(0, CCCR_INT_ENABLE)?;
        let enables = enables | INT_ENABLE_MASTER | INT_ENABLE_FUNCTION1 | INT_ENABLE_FUNCTION2;
        self.card.write_byte(0, CCCR_INT_ENABLE, enables)?;
        self.card.write_byte(0, CCCR_BRCM_SEPINT, SEPINT_MASK | SEPINT_OUTPUT_ENABLE | SEPINT_ACTIVE_HIGH)?;
        Ok(())
    }

    /// Whether something already known waits to be read: frames the chip announced and not
    /// all read (a glom's included), or an event kept while waiting for something else.
    /// Neither raises [`HOST_WAKE`] again.
    pub fn has_pending(&self) -> bool {
        self.frames_pending || self.glom_next < self.glom_frames_count || self.queued_events[0].is_some()
    }

    /// The last word of RAM, and the NVRAM length token written there: the same until the
    /// firmware runs, then the address of its [`Shared`] structure.
    pub fn last_ram_word(&mut self) -> Result<(u32, u32), Error> {
        Ok((self.read_register(RAM_BASE + self.ram_size - 4)?, self.nvram_token))
    }

    /// The SDIO core's interrupt status and the mailbox data from the firmware.
    pub fn mailbox(&mut self) -> Result<(u32, u32), Error> {
        let sdio = self.core(core_id::SDIO)?;
        let status = self.read_register(sdio.base + SDIO_INT_STATUS)?;
        Ok((status, self.read_register(sdio.base + SDIO_TO_HOST_MAILBOX_DATA)?))
    }

    fn in_ram(&self, address: u32) -> bool {
        (RAM_BASE..RAM_BASE + self.ram_size).contains(&address)
    }

    /// The firmware's [`Shared`] structure; `None` while the last word of RAM does not point
    /// into RAM (the firmware has not got that far) or its version is not one this reads.
    pub fn shared(&mut self) -> Result<Option<Shared>, Error> {
        let (address, token) = self.last_ram_word()?;
        if address == token || !self.in_ram(address) {
            return Ok(None);
        }
        let mut bytes = [0u8; 24];
        self.read_memory(address, &mut bytes)?;
        let word = |i: usize| u32::from_le_bytes([bytes[4 * i], bytes[4 * i + 1], bytes[4 * i + 2], bytes[4 * i + 3]]);
        let shared = Shared {
            address,
            flags: word(0),
            trap_address: word(1),
            assert_expression: word(2),
            assert_file: word(3),
            assert_line: word(4),
            console_address: word(5),
        };
        if shared.flags & 0xFF > SHARED_VERSION_MAX {
            return Ok(None);
        }
        Ok(Some(shared))
    }

    /// Reads the newest part of the firmware's console log that fits in `output`, oldest byte
    /// first. The console (`hnd_cons_t` at [`Shared::console_address`]) starts with two words
    /// of a virtual UART, then the log ring's address, size and write index. Returns the bytes
    /// kept and the write index.
    pub fn console(&mut self, shared: &Shared, output: &mut [u8; CONSOLE_MAX]) -> Result<(usize, u32), Error> {
        if !self.in_ram(shared.console_address) {
            return Ok((0, 0));
        }
        let mut header = [0u8; 20];
        self.read_memory(shared.console_address, &mut header)?;
        let word =
            |i: usize| u32::from_le_bytes([header[4 * i], header[4 * i + 1], header[4 * i + 2], header[4 * i + 3]]);
        let (buffer, size, index) = (word(2), word(3) as usize, word(4) as usize);
        if !self.in_ram(buffer) || size == 0 || size > 64 * 1024 || index >= size || size % 4 != 0 {
            return Ok((0, index as u32));
        }
        let keep = size.min(CONSOLE_MAX);
        let start = (index + size - keep) % size;
        // Whole words of the ring, from the word holding `start`.
        let mut done = 0;
        while done < keep {
            let at = (start + done) % size;
            let aligned = at & !3;
            let mut chunk = [0u8; 256];
            let span = (size - aligned).min(256);
            self.read_memory(buffer + aligned as u32, &mut chunk[..span])?;
            let usable = (span - (at - aligned)).min(keep - done);
            output[done..done + usable].copy_from_slice(&chunk[at - aligned..at - aligned + usable]);
            done += usable;
        }
        Ok((keep, index as u32))
    }

    /// The address function 2 frames go through: the enumeration base's window, as
    /// `brcmf_sdiod_recv_pkt` and `brcmf_sdiod_send_pkt` use it.
    fn frame_address(&mut self) -> Result<u32, Error> {
        self.set_window(ENUM_BASE)?;
        Ok((ENUM_BASE & WINDOW_OFFSET_MASK) | WINDOW_ACCESS_32BIT)
    }

    /// Looks for a frame from the firmware (`brcmf_sdio_readframes`): the SDIO core's interrupt
    /// status says whether one waits; the first 64 bytes give its length, the rest follows. The
    /// frame lands in `self.frame`; returns its channel, and where its contents start and end.
    fn receive_frame(&mut self) -> Result<Option<(u8, usize, usize)>, Error> {
        if self.glom_next < self.glom_frames_count {
            let next = self.glom_frames[self.glom_next];
            self.glom_next += 1;
            return Ok(Some(next));
        }
        if !self.frames_pending {
            let sdio = self.core(core_id::SDIO)?;
            let status = self.read_register(sdio.base + SDIO_INT_STATUS)? & HOST_INT_MASK;
            if status != 0 {
                self.write_register(sdio.base + SDIO_INT_STATUS, status)?;
            }
            if status & INT_MAILBOX != 0 {
                let data = self.read_register(sdio.base + SDIO_TO_HOST_MAILBOX_DATA)?;
                self.write_register(sdio.base + SDIO_TO_CHIP_MAILBOX, MAILBOX_ACK)?;
                if data & MAILBOX_FIRMWARE_HALTED != 0 {
                    return Err(Error::FirmwareHalted(data));
                }
                if data & MAILBOX_NAK_HANDLED != 0 {
                    self.rx_skip = false;
                }
            }
            if status & INT_FRAME == 0 || self.rx_skip {
                return Ok(None);
            }
            self.frames_pending = true;
        }

        let address = self.frame_address()?;
        let block = usize::from(FUNCTION2_BLOCK_SIZE);
        self.card.read(FUNCTION2, address, false, block, &mut self.frame[..FIRST_READ])?;
        let word = |bytes: &[u8]| u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        let hardware = word(&self.frame[0..]);
        let length = (hardware & 0xFFFF) as usize;
        let check = hardware >> 16;
        if length == 0 && check == 0 {
            self.frames_pending = false;
            return Ok(None);
        }
        let software = word(&self.frame[4..]);
        let channel = ((software >> CHANNEL_SHIFT) & CHANNEL_MASK) as u8;
        let offset = (software >> DATA_OFFSET_SHIFT) as usize;
        let read = if length > FIRST_READ { FIRST_READ + (length - FIRST_READ).next_multiple_of(4) } else { FIRST_READ };
        self.history.copy_within(1.., 0);
        self.history[FRAME_HISTORY - 1] = (hardware, software, read);
        if (length as u32 ^ check) != 0xFFFF
            || !(HEADER_LENGTH..=FRAME_SIZE).contains(&length)
            || !(HEADER_LENGTH..=length).contains(&offset)
        {
            self.last_bad.copy_from_slice(&self.frame[..FIRST_READ]);
            self.bad_frames = self.bad_frames.wrapping_add(1);
            self.frames_pending = false;
            self.recover_frame()?;
            // Not an error to the caller: the firmware sends the frame again.
            return Ok(None);
        }
        self.tx_limit = (word(&self.frame[8..]) >> WINDOW_SEQUENCE_SHIFT) as u8;
        if length > FIRST_READ {
            let end = FIRST_READ + (length - FIRST_READ).next_multiple_of(4);
            let body = self.frame.get_mut(FIRST_READ..end).ok_or(Error::BadLength)?;
            self.card.read(FUNCTION2, address, false, block, body)?;
        }
        self.frames_read = self.frames_read.wrapping_add(1);
        if channel == CHANNEL_GLOM {
            if software & GLOM_DESCRIPTOR_FLAG != 0 {
                self.take_glom_descriptor(offset, length);
                return Ok(None);
            }
            return Ok(self.split_superframe(offset, length));
        }
        Ok(Some((channel, offset, length)))
    }

    /// Keeps the lengths a glom descriptor lists (16-bit, after its header).
    fn take_glom_descriptor(&mut self, offset: usize, length: usize) {
        let mut count = 0;
        for pair in self.frame[offset..length].as_chunks::<2>().0.iter().take(MAX_GLOM) {
            self.glom_lengths[count] = u16::from_le_bytes(*pair);
            count += 1;
        }
        self.glom_count = count;
    }

    /// Splits the superframe in `frame` (its own header `offset` bytes long, `length` in all)
    /// into the frames its descriptor announced, as `brcmf_sdio_rxglom` does: frame `i` takes the
    /// descriptor's length `i`, the first after the superframe's header. Each frame's own header
    /// is checked; the first that fails ends the list. Returns the first frame.
    fn split_superframe(&mut self, offset: usize, length: usize) -> Option<(u8, usize, usize)> {
        let count = core::mem::take(&mut self.glom_count);
        self.glom_next = 0;
        self.glom_frames_count = 0;
        if count == 0 {
            return None;
        }
        self.superframes = self.superframes.wrapping_add(1);
        let word = |bytes: &[u8]| u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        let mut position = 0;
        for i in 0..count {
            let region = usize::from(self.glom_lengths[i]);
            let candidates = if i == 0 { [position + offset, position + offset] } else { [position, position + offset] };
            let mut found = None;
            for start in candidates {
                let Some(header) = self.frame[..length].get(start..start + HEADER_LENGTH) else { continue };
                let hardware = word(header);
                let sub_length = (hardware & 0xFFFF) as usize;
                let software = word(&header[4..]);
                let sub_offset = (software >> DATA_OFFSET_SHIFT) as usize;
                if (sub_length as u32 ^ (hardware >> 16)) == 0xFFFF
                    && (HEADER_LENGTH..=length - start).contains(&sub_length)
                    && (HEADER_LENGTH..=sub_length).contains(&sub_offset)
                {
                    let channel = ((software >> CHANNEL_SHIFT) & CHANNEL_MASK) as u8;
                    self.tx_limit = (word(&header[8..]) >> WINDOW_SEQUENCE_SHIFT) as u8;
                    found = Some((channel, start + sub_offset, start + sub_length));
                    break;
                }
            }
            let Some(frame) = found else { break };
            self.glom_frames[self.glom_frames_count] = frame;
            self.glom_frames_count += 1;
            position += region;
        }
        if self.glom_frames_count == 0 {
            return None;
        }
        self.glom_next = 1;
        Some(self.glom_frames[0])
    }

    /// Superframes split so far.
    pub const fn superframes(&self) -> u32 {
        self.superframes
    }

    /// What `brcmf_sdio_rxfail` does when a frame's header makes no sense: abort the read, end
    /// the frame in the chip (`SFC_RF_TERM`) and wait for its byte count to empty, then NAK it,
    /// so that the firmware sends it again; nothing more is read until it says it has.
    fn recover_frame(&mut self) -> Result<(), Error> {
        self.card.abort(FUNCTION2);
        self.card.write_byte(FUNCTION1, REG_FRAME_CONTROL, FRAME_TERMINATE)?;
        for _ in 0..0xFFFF {
            let high = self.card.read_byte(FUNCTION1, REG_FRAME_BYTES_HIGH)?;
            let low = self.card.read_byte(FUNCTION1, REG_FRAME_BYTES_LOW)?;
            if high == 0 && low == 0 {
                break;
            }
        }
        let sdio = self.core(core_id::SDIO)?;
        self.write_register(sdio.base + SDIO_TO_CHIP_MAILBOX, MAILBOX_NAK)?;
        self.rx_skip = true;
        Ok(())
    }

    /// Frames whose header made no sense, each recovered as [`recover_frame`] says.
    pub const fn bad_frames(&self) -> u32 {
        self.bad_frames
    }

    /// The last [`FRAME_HISTORY`] frames' first two words (length and its complement; sequence,
    /// channel, flags, data offset) and the bytes read of each, oldest first; and the first bytes
    /// of the last bad one.
    pub const fn frame_history(&self) -> ([(u32, u32, usize); FRAME_HISTORY], [u8; FIRST_READ]) {
        (self.history, self.last_bad)
    }

    /// Frames read from the firmware so far, of any channel.
    pub const fn frames_read(&self) -> u32 {
        self.frames_read
    }

    /// Whether the firmware takes another frame now (`data_ok`): its window, from the last
    /// frame it sent, against the sequence number of the next.
    pub fn can_send(&self) -> bool {
        let room = self.tx_limit.wrapping_sub(self.tx_sequence);
        room != 0 && room & 0x80 == 0
    }

    /// Waits for room to send, keeping the events that come meanwhile.
    fn wait_to_send(&mut self, begin: u64, timeout_us: u64) -> Result<(), Error> {
        let mct = Mct::new();
        while !self.can_send() {
            if let Some((channel, offset, length)) = self.receive_frame()? {
                self.keep_event(channel, offset, length);
            }
            if mct.micros() - begin > timeout_us {
                return Err(Error::NoAnswer);
            }
        }
        Ok(())
    }

    /// Keeps an event seen while waiting for something else; the oldest goes if too many come.
    /// Scan results are not kept: each is a large frame of little use alone.
    fn keep_event(&mut self, channel: u8, offset: usize, length: usize) {
        if channel != CHANNEL_EVENT {
            return;
        }
        let Some(event) = self.parse_event(offset, length) else {
            return;
        };
        if event.code == event_code::ESCAN_RESULT {
            return;
        }
        let slot = self.queued_events.iter().position(Option::is_none).unwrap_or_else(|| {
            self.queued_events.copy_within(1.., 0);
            MAX_QUEUED_EVENTS - 1
        });
        self.queued_events[slot] = Some(event);
    }

    /// Skips the BCDC header of a frame on the event or data channel, and the words it says
    /// follow it (`brcmf_proto_bcdc_hdrpull`).
    fn payload_start(&self, offset: usize, length: usize) -> Option<usize> {
        let header = self.frame[..length].get(offset..offset + BCDC_DATA_HEADER)?;
        if header[0] >> BCDC_DATA_VERSION_SHIFT != BCDC_DATA_VERSION {
            return None;
        }
        let start = offset + BCDC_DATA_HEADER + usize::from(header[3]) * 4;
        (start <= length).then_some(start)
    }

    /// Reads an event from a frame on the event channel: an Ethernet frame of type 0x886C with
    /// Broadcom's header and a `brcmf_event_msg`, big-endian (`brcmf_fweh_process_event`).
    fn parse_event(&self, offset: usize, length: usize) -> Option<Event> {
        self.parse_event_data(offset, length).map(|(event, _, _)| event)
    }

    /// [`parse_event`](Self::parse_event), with where the event's data starts and ends.
    fn parse_event_data(&self, offset: usize, length: usize) -> Option<(Event, usize, usize)> {
        let event = self.payload_start(offset, length)?;
        let packet = &self.frame[event..length];
        if packet.len() < EVENT_MESSAGE + MESSAGE_SIZE
            || u16::from_be_bytes([packet[EVENT_PROTOCOL], packet[EVENT_PROTOCOL + 1]]) != ETHERTYPE_LINK_CONTROL
            || packet[EVENT_OUI..EVENT_OUI + 3] != BROADCOM_OUI
            || u16::from_be_bytes([packet[EVENT_SUBTYPE], packet[EVENT_SUBTYPE + 1]]) != SUBTYPE_EVENT
        {
            return None;
        }
        let message = &packet[EVENT_MESSAGE..];
        let be32 = |at: usize| u32::from_be_bytes([message[at], message[at + 1], message[at + 2], message[at + 3]]);
        let start = event + EVENT_MESSAGE + MESSAGE_SIZE;
        let end = start.saturating_add(be32(MESSAGE_LENGTH) as usize).min(length);
        let found = Event {
            code: be32(MESSAGE_CODE),
            status: be32(MESSAGE_STATUS),
            reason: be32(MESSAGE_REASON),
            flags: u16::from_be_bytes([message[MESSAGE_FLAGS], message[MESSAGE_FLAGS + 1]]),
        };
        Some((found, start, end))
    }

    /// The next event: one kept while waiting first, then from the next frame. Frames on other
    /// channels are dropped.
    pub fn next_event(&mut self) -> Result<Option<Event>, Error> {
        if let Some(event) = self.queued_events[0].take() {
            self.queued_events.copy_within(1.., 0);
            self.queued_events[MAX_QUEUED_EVENTS - 1] = None;
            return Ok(Some(event));
        }
        match self.receive_frame()? {
            Some((CHANNEL_EVENT, offset, length)) => Ok(self.parse_event(offset, length)),
            _ => Ok(None),
        }
    }

    /// Sends a command to the firmware and waits for its answer (`brcmf_proto_bcdc_msg`,
    /// `brcmf_sdio_bus_txctl`). `buffer` holds the input and gets the output; returns the
    /// output's length in it. A frame longer than a block is padded to whole blocks, as one
    /// block-mode `CMD53`.
    pub fn ioctl(&mut self, command: u32, set: bool, buffer: &mut [u8]) -> Result<usize, Error> {
        let message = (BCDC_LENGTH + buffer.len()).min(CONTROL_MESSAGE_MAX);
        let contents = message - BCDC_LENGTH;
        let total = HEADER_LENGTH + message;
        let block = usize::from(FUNCTION2_BLOCK_SIZE);
        let padded = if total > block { total.next_multiple_of(block) } else { total.next_multiple_of(4) };
        if padded > FRAME_SIZE {
            return Err(Error::BadLength);
        }
        let mct = Mct::new();
        let timeout = CONTROL_TIMEOUT_MS * 1000;
        self.wait_to_send(mct.micros(), timeout)?;

        self.request_id = self.request_id.wrapping_add(1);
        let id = self.request_id;
        let flags = (u32::from(id) << BCDC_ID_SHIFT) | if set { BCDC_SET } else { 0 };
        let sequence = self.tx_sequence;
        let frame = &mut self.frame;
        frame[..padded].fill(0);
        frame[0..2].copy_from_slice(&(total as u16).to_le_bytes());
        frame[2..4].copy_from_slice(&(!(total as u16)).to_le_bytes());
        let software = u32::from(sequence) | ((HEADER_LENGTH as u32) << DATA_OFFSET_SHIFT);
        frame[4..8].copy_from_slice(&software.to_le_bytes());
        let bcdc = &mut frame[HEADER_LENGTH..];
        bcdc[0..4].copy_from_slice(&command.to_le_bytes());
        bcdc[4..8].copy_from_slice(&(buffer.len() as u32).to_le_bytes());
        bcdc[8..12].copy_from_slice(&flags.to_le_bytes());
        bcdc[BCDC_LENGTH..BCDC_LENGTH + contents].copy_from_slice(&buffer[..contents]);
        let address = self.frame_address()?;
        self.card.write(FUNCTION2, address, false, block, &self.frame[..padded])?;
        self.tx_sequence = sequence.wrapping_add(1);

        let begin = mct.micros();
        while mct.micros() - begin < timeout {
            let Some((channel, offset, length)) = self.receive_frame()? else {
                continue;
            };
            if channel != CHANNEL_CONTROL || length < offset + BCDC_LENGTH {
                self.keep_event(channel, offset, length);
                continue;
            }
            let bcdc = &self.frame[offset..length];
            let word = |at: usize| u32::from_le_bytes([bcdc[at], bcdc[at + 1], bcdc[at + 2], bcdc[at + 3]]);
            let flags = word(8);
            if flags >> BCDC_ID_SHIFT != u32::from(id) {
                continue;
            }
            if flags & BCDC_ERROR != 0 {
                return Err(Error::Firmware(word(12) as i32));
            }
            let output = &bcdc[BCDC_LENGTH..];
            let copied = output.len().min(buffer.len());
            buffer[..copied].copy_from_slice(&output[..copied]);
            return Ok(copied);
        }
        Err(Error::NoAnswer)
    }

    /// Reads one of the firmware's variables (an "iovar") into `output`, which must have room
    /// for the name too.
    pub fn get_variable(&mut self, name: &str, output: &mut [u8]) -> Result<usize, Error> {
        let bytes = name.as_bytes();
        if bytes.len() >= output.len() {
            return Err(Error::BadLength);
        }
        output[..bytes.len()].copy_from_slice(bytes);
        output[bytes.len()] = 0;
        self.ioctl(IOCTL_GET_VARIABLE, false, output)
    }

    /// Sets one of the firmware's variables to a 32-bit value.
    pub fn set_variable(&mut self, name: &str, value: u32) -> Result<(), Error> {
        self.set_variable_bytes(name, &value.to_le_bytes())
    }

    /// Sets one of the firmware's variables to some bytes.
    pub fn set_variable_bytes(&mut self, name: &str, value: &[u8]) -> Result<(), Error> {
        let mut buffer = [0; 256];
        let bytes = name.as_bytes();
        let end = bytes.len() + 1 + value.len();
        let data = buffer.get_mut(..end).ok_or(Error::BadLength)?;
        data[..bytes.len()].copy_from_slice(bytes);
        data[bytes.len() + 1..].copy_from_slice(value);
        self.ioctl(IOCTL_SET_VARIABLE, true, data)?;
        Ok(())
    }

    /// The version of the firmware's command interface (`WLC_GET_VERSION`).
    pub fn ioctl_version(&mut self) -> Result<u32, Error> {
        let mut value = [0; 4];
        self.ioctl(IOCTL_GET_VERSION, false, &mut value)?;
        Ok(u32::from_le_bytes(value))
    }

    /// The firmware's version text (`ver`, as `dhd_preinit_ioctls` prints it), zero-padded.
    pub fn version_text(&mut self) -> Result<[u8; 128], Error> {
        let mut text = [0; 128];
        self.get_variable("ver", &mut text)?;
        Ok(text)
    }

    /// The MAC address the firmware uses (`cur_etheraddr`): the chip's own, from its OTP,
    /// until one is set (the stock system sets the one in `/efs/wifi/.mac.info`).
    pub fn mac_address(&mut self) -> Result<[u8; 6], Error> {
        let mut value = [0; 16];
        self.get_variable("cur_etheraddr", &mut value)?;
        let mut mac = [0; 6];
        mac.copy_from_slice(&value[..6]);
        Ok(mac)
    }

    fn ioctl_set_int(&mut self, command: u32, value: u32) -> Result<(), Error> {
        let mut bytes = value.to_le_bytes();
        self.ioctl(command, true, &mut bytes)?;
        Ok(())
    }

    /// Brings the radio up (`WLC_UP`) and nothing else.
    pub fn up(&mut self) -> Result<(), Error> {
        self.ioctl_set_int(IOCTL_UP, 0)
    }

    /// Readies the radio for scanning, as a station without power saving, as
    /// `brcmf_config_dongle` and `brcmf_cfg80211_up` order it (`mpc` off as a scan turns it off,
    /// `WLC_UP`, the scan times, `PM` off, infrastructure), frames not merged (`bus:txglom` 0,
    /// which this does not take apart), and the events of scanning and joining asked for.
    pub fn prepare_radio(&mut self) -> Result<(), Error> {
        self.set_variable("bus:txglom", 0)?;
        self.set_variable("mpc", 0)?;
        self.up()?;
        for (command, value) in IOCTL_SCAN_TIMES {
            self.ioctl_set_int(command, value)?;
        }
        self.ioctl_set_int(IOCTL_SET_PM, 0)?;
        self.ioctl_set_int(IOCTL_SET_INFRA, 1)?;
        let mut mask = [0; EVENT_MASK_BYTES + 16];
        self.get_variable("event_msgs", &mut mask)?;
        let mut mask = {
            let mut bytes = [0; EVENT_MASK_BYTES];
            bytes.copy_from_slice(&mask[..EVENT_MASK_BYTES]);
            bytes
        };
        for event in EVENTS {
            mask[(event / 8) as usize] |= 1 << (event % 8);
        }
        self.set_variable_bytes("event_msgs", &mask)
    }

    /// Scans all channels (`escan`, as `brcmf_run_escan` asks for it, with the firmware's
    /// defaults) and hands each result to `found` with its RSN element; a network usually comes
    /// more than once. Returns the status the scan ended on, 0 when it finished normally. Call
    /// [`prepare_radio`](Self::prepare_radio) first.
    pub fn scan(&mut self, timeout_ms: u64, mut found: impl FnMut(&Bss, &[u8])) -> Result<u32, Error> {
        let mut params = [0; SCAN_PARAMS_BYTES];
        params[0..4].copy_from_slice(&SCAN_REQUEST_VERSION.to_le_bytes());
        params[4..6].copy_from_slice(&SCAN_ACTION_START.to_le_bytes());
        params[6..8].copy_from_slice(&SCAN_SYNC_ID.to_le_bytes());
        params[SCAN_BSSID..SCAN_BSSID + 6].fill(0xFF);
        params[SCAN_BSS_TYPE] = BSS_TYPE_ANY;
        params[SCAN_DEFAULTS].fill(0xFF);
        self.set_variable_bytes("escan", &params)?;

        let mct = Mct::new();
        let begin = mct.micros();
        while mct.micros() - begin < timeout_ms * 1000 {
            let Some((channel, offset, length)) = self.receive_frame()? else {
                continue;
            };
            if channel != CHANNEL_EVENT {
                continue;
            }
            let Some((event, start, end)) = self.parse_event_data(offset, length) else {
                continue;
            };
            if event.code != event_code::ESCAN_RESULT {
                self.keep_event(channel, offset, length);
                continue;
            }
            if event.status != STATUS_PARTIAL {
                return Ok(event.status);
            }
            let data = &self.frame[start..end];
            if let Some(entries) = data.get(RESULT_HEADER..) {
                let declared = entries
                    .get(BSS_LENGTH..BSS_LENGTH + 4)
                    .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
                if let Some((bss, rsn)) = declared.and_then(|length| entries.get(..length)).and_then(parse_bss) {
                    found(&bss, rsn);
                }
            }
        }
        Err(Error::ScanTimeout)
    }

    /// Reads whatever waits: events kept from before first, then the next frame.
    pub fn receive(&mut self) -> Result<Incoming<'_>, Error> {
        if let Some(event) = self.queued_events[0].take() {
            self.queued_events.copy_within(1.., 0);
            self.queued_events[MAX_QUEUED_EVENTS - 1] = None;
            return Ok(Incoming::Event(event));
        }
        let Some((channel, offset, length)) = self.receive_frame()? else {
            return Ok(Incoming::Nothing);
        };
        if channel == CHANNEL_EVENT {
            return Ok(self.parse_event(offset, length).map_or(Incoming::Nothing, Incoming::Event));
        }
        if channel != CHANNEL_DATA {
            return Ok(Incoming::Nothing);
        }
        Ok(match self.payload_start(offset, length) {
            Some(start) => Incoming::Ethernet(&self.frame[start..length]),
            None => Incoming::Nothing,
        })
    }

    /// Sends an Ethernet frame, with its header, on the data channel (`brcmf_proto_bcdc_hdrpush`:
    /// version 2, interface 0, priority 0). It leaves unencrypted unless the chip holds a key
    /// for its destination.
    pub fn send_ethernet(&mut self, ethernet: &[u8]) -> Result<(), Error> {
        let total = HEADER_LENGTH + BCDC_DATA_HEADER + ethernet.len();
        let block = usize::from(FUNCTION2_BLOCK_SIZE);
        let padded = if total > block { total.next_multiple_of(block) } else { total.next_multiple_of(4) };
        if ethernet.len() < ETHERNET_HEADER || padded > FRAME_SIZE {
            return Err(Error::BadLength);
        }
        let mct = Mct::new();
        self.wait_to_send(mct.micros(), CONTROL_TIMEOUT_MS * 1000)?;
        let sequence = self.tx_sequence;
        let frame = &mut self.frame;
        frame[..padded].fill(0);
        frame[0..2].copy_from_slice(&(total as u16).to_le_bytes());
        frame[2..4].copy_from_slice(&(!(total as u16)).to_le_bytes());
        let software = u32::from(sequence)
            | (u32::from(CHANNEL_DATA) << CHANNEL_SHIFT)
            | ((HEADER_LENGTH as u32) << DATA_OFFSET_SHIFT);
        frame[4..8].copy_from_slice(&software.to_le_bytes());
        frame[HEADER_LENGTH] = BCDC_DATA_VERSION << BCDC_DATA_VERSION_SHIFT;
        frame[HEADER_LENGTH + BCDC_DATA_HEADER..total].copy_from_slice(ethernet);
        let address = self.frame_address()?;
        self.card.write(FUNCTION2, address, false, block, &self.frame[..padded])?;
        self.tx_sequence = sequence.wrapping_add(1);
        Ok(())
    }

    /// Asks the firmware to join a WPA2-Personal network at one access point, in the order of
    /// `brcmf_cfg80211_connect`; [`connect`](Self::connect) follows it through. The security
    /// element is [`wpa::OWN_RSN`].
    fn join(&mut self, ssid: &[u8], bssid: [u8; 6]) -> Result<(), Error> {
        if ssid.len() > 32 {
            return Err(Error::BadLength);
        }
        // A firmware that refuses it writes its own element.
        match self.set_variable_bytes("wpaie", &wpa::OWN_RSN) {
            Ok(()) | Err(Error::Firmware(_)) => {}
            Err(error) => return Err(error),
        }
        self.set_variable("wpa_auth", WPA2_AUTH_PSK)?;
        self.set_variable("auth", AUTH_OPEN)?;
        self.set_variable("wsec", AES_ENABLED)?;
        let mut params = [0; JOIN_PARAMS_BYTES];
        params[..4].copy_from_slice(&(ssid.len() as u32).to_le_bytes());
        params[4..4 + ssid.len()].copy_from_slice(ssid);
        params[JOIN_SCAN_TYPE] = 0xFF;
        params[JOIN_SCAN_DEFAULTS].fill(0xFF);
        params[JOIN_BSSID..JOIN_BSSID + 6].copy_from_slice(&bssid);
        match self.set_variable_bytes("join", &params) {
            Err(Error::Firmware(_)) => {}
            other => return other,
        }
        // Firmware without `join`: `WLC_SET_SSID`, as the same function falls back.
        let mut old = [0; OLD_JOIN_BYTES];
        old[..36].copy_from_slice(&params[..36]);
        old[OLD_JOIN_BSSID..OLD_JOIN_BSSID + 6].copy_from_slice(&bssid);
        self.ioctl(IOCTL_SET_SSID, true, &mut old)?;
        Ok(())
    }

    /// Hands a key to the chip (`wsec_key`, as `brcmf_add_keyext`): with `peer` for traffic
    /// with the access point, without for broadcasts, as the primary key.
    fn install_key(&mut self, index: u8, key: &[u8; 16], peer: Option<[u8; 6]>, rsc: [u8; 6]) -> Result<(), Error> {
        let mut data = [0; KEY_BYTES];
        data[KEY_INDEX..KEY_INDEX + 4].copy_from_slice(&u32::from(index).to_le_bytes());
        data[KEY_LENGTH..KEY_LENGTH + 4].copy_from_slice(&(key.len() as u32).to_le_bytes());
        data[KEY_DATA..KEY_DATA + key.len()].copy_from_slice(key);
        data[KEY_ALGORITHM..KEY_ALGORITHM + 4].copy_from_slice(&KEY_ALGORITHM_AES.to_le_bytes());
        data[KEY_IV_INITIALIZED..KEY_IV_INITIALIZED + 4].copy_from_slice(&1u32.to_le_bytes());
        data[KEY_RX_IV_HIGH..KEY_RX_IV_HIGH + 4].copy_from_slice(&rsc[2..6]);
        data[KEY_RX_IV_LOW..KEY_RX_IV_LOW + 2].copy_from_slice(&rsc[..2]);
        match peer {
            Some(peer) => data[KEY_PEER..KEY_PEER + 6].copy_from_slice(&peer),
            None => data[KEY_FLAGS..KEY_FLAGS + 4].copy_from_slice(&KEY_FLAG_PRIMARY.to_le_bytes()),
        }
        self.set_variable_bytes("wsec_key", &data)
    }

    /// Joins a network and runs its handshake; returns once the traffic and broadcast keys are
    /// in, telling of each step. [`prepare_radio`](Self::prepare_radio) goes first.
    pub fn connect(
        &mut self,
        ssid: &[u8],
        supplicant: &mut Supplicant,
        timeout_ms: u64,
        mut report: impl FnMut(Activity),
    ) -> Result<(), Error> {
        self.associated = false;
        self.join(ssid, supplicant.access_point())?;
        let mct = Mct::new();
        let begin = mct.micros();
        let result = loop {
            if mct.micros() - begin >= timeout_ms * 1000 {
                break Err(Error::JoinTimeout);
            }
            match self.serve(supplicant, &mut [], &mut report) {
                Ok(_) if self.associated && supplicant.is_complete() => break Ok(()),
                Ok(_) => {}
                Err(error) => break Err(error),
            }
        };
        if result.is_err() {
            // Half joined, some access points time out the next try's handshake.
            let _ = self.disassociate();
        }
        result
    }

    /// The radio's power saving while joined (`brcmf_cfg80211_set_power_mgmt`): on, `PM_FAST`
    /// (PM2), the radio asleep between the access point's beacons and awake again a while after
    /// each frame (the firmware's `pm2_sleep_ret`, 200 ms), frames for it held by the access
    /// point meanwhile; off, `PM_OFF`, always awake, as [`prepare_radio`](Self::prepare_radio)
    /// leaves it. Android's default is PM2.
    pub fn set_power_save(&mut self, on: bool) -> Result<(), Error> {
        self.ioctl_set_int(IOCTL_SET_PM, if on { PM_FAST } else { PM_OFF })
    }

    /// Leaves the network joined or being joined (`brcmf_link_down`).
    pub fn disassociate(&mut self) -> Result<(), Error> {
        self.associated = false;
        let mut value = [0; SCB_VAL_BYTES];
        value[..4].copy_from_slice(&REASON_LEAVING.to_le_bytes());
        self.ioctl(IOCTL_DISASSOC, true, &mut value)?;
        Ok(())
    }

    /// Serves a connection once: takes one thing that waits and answers the handshake. A network
    /// frame other than the handshake's goes in `buffer` (dropped if too long), and its length is
    /// returned. An error if the connection ends.
    pub fn poll(
        &mut self,
        supplicant: &mut Supplicant,
        buffer: &mut [u8],
        mut report: impl FnMut(Activity),
    ) -> Result<Option<usize>, Error> {
        self.serve(supplicant, buffer, &mut report)
    }

    fn serve(
        &mut self,
        supplicant: &mut Supplicant,
        buffer: &mut [u8],
        report: &mut impl FnMut(Activity),
    ) -> Result<Option<usize>, Error> {
        let mut eapol = [0; EAPOL_MAX];
        let mut eapol_length = None;
        let mut received = None;
        match self.receive()? {
            Incoming::Nothing => {}
            Incoming::Event(event) => {
                report(Activity::Event(event));
                self.follow_event(event)?;
            }
            Incoming::Ethernet(frame) if frame.len() >= ETHERNET_HEADER => {
                let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
                if ethertype != ETHERTYPE_EAPOL {
                    if let Some(space) = buffer.get_mut(..frame.len()) {
                        space.copy_from_slice(frame);
                        received = Some(frame.len());
                    }
                } else if frame[6..12] == supplicant.access_point() {
                    let body = &frame[ETHERNET_HEADER..];
                    if let Some(space) = eapol.get_mut(..body.len()) {
                        space.copy_from_slice(body);
                        eapol_length = Some(body.len());
                    }
                }
            }
            Incoming::Ethernet(_) => {}
        }
        if let Some(length) = eapol_length {
            self.answer_handshake(supplicant, &eapol[..length], report)?;
        }
        Ok(received)
    }

    fn follow_event(&mut self, event: Event) -> Result<(), Error> {
        let link_up = event.flags & EVENT_FLAG_LINK != 0;
        match event.code {
            event_code::SET_SSID if event.status != STATUS_SUCCESS => {
                return Err(Error::JoinFailed { status: event.status, reason: event.reason });
            }
            event_code::SET_SSID => self.associated = true,
            event_code::LINK if link_up => self.associated = true,
            // Only an established connection can be lost; before that these may be the firmware
            // clearing the way.
            event_code::LINK
            | event_code::DEAUTH
            | event_code::DEAUTH_IND
            | event_code::DISASSOC
            | event_code::DISASSOC_IND
                if self.associated =>
            {
                return Err(Error::Disconnected { event: event.code, reason: event.reason });
            }
            _ => {}
        }
        Ok(())
    }

    fn answer_handshake(
        &mut self,
        supplicant: &mut Supplicant,
        eapol: &[u8],
        report: &mut impl FnMut(Activity),
    ) -> Result<(), Error> {
        let mut reply = [0; ETHERNET_HEADER + wpa::REPLY_MAX];
        let step = match supplicant.handle(eapol, &mut reply[ETHERNET_HEADER..]) {
            Ok(step) => step,
            Err(error) if error.is_fatal() => return Err(Error::Wpa(error)),
            Err(error) => {
                report(Activity::Ignored(error));
                return Ok(());
            }
        };
        report(Activity::Handshake(step.message));
        let access_point = supplicant.access_point();
        reply[..6].copy_from_slice(&access_point);
        reply[6..12].copy_from_slice(&supplicant.own());
        reply[12..14].copy_from_slice(&ETHERTYPE_EAPOL.to_be_bytes());
        self.send_ethernet(&reply[..ETHERNET_HEADER + step.reply_length])?;
        if step.pairwise.is_some() || step.group.is_some() {
            Mct::new().delay_ms(MESSAGE_4_SETTLE_MS);
        }
        if let Some(key) = step.pairwise {
            self.install_key(0, &key, Some(access_point), [0; 6])?;
        }
        if let Some(group) = step.group {
            self.install_key(group.index, &group.key, None, group.rsc)?;
        }
        Ok(())
    }

    /// One of the OTP dumps `dhd_custom_sec.c` reads: `cisdump` (the CIS) or `otpdump` (the raw
    /// OTP), each a `cis_rw_t` after the name (source 0, from byte 0, [`CIS_BYTES`]).
    pub fn otp(&mut self, name: &str) -> Result<[u8; CIS_BYTES], Error> {
        let mut buffer = [0u8; CIS_BYTES];
        let bytes = name.as_bytes();
        if bytes.len() > 7 {
            return Err(Error::BadLength);
        }
        buffer[..bytes.len()].copy_from_slice(bytes);
        buffer[16..20].copy_from_slice(&(CIS_BYTES as u32).to_le_bytes());
        self.ioctl(IOCTL_GET_VARIABLE, false, &mut buffer)?;
        Ok(buffer)
    }

    /// The module's CIS, from the chip's OTP (`cisdump`, as `dhd_check_module_cid` reads it:
    /// a `cis_rw_t` after the name, source 0, from byte 0).
    pub fn cis(&mut self) -> Result<[u8; CIS_BYTES], Error> {
        let mut buffer = [0u8; CIS_BYTES];
        buffer[..8].copy_from_slice(b"cisdump\0");
        buffer[16..20].copy_from_slice(&(CIS_BYTES as u32).to_le_bytes());
        self.ioctl(IOCTL_GET_VARIABLE, false, &mut buffer)?;
        Ok(buffer)
    }
}

/// The module's vendor ID in its CIS: the first tuple tagged 0x80 whose type is 0x81
/// (`dhd_check_module_cid`); its length byte and contents.
pub fn cis_vendor(cis: &[u8]) -> Option<(u8, &[u8])> {
    let mut i = 0;
    while i + 4 <= cis.len() {
        if cis[i] == CIS_TUPLE_START {
            let length = cis[i + 1];
            if cis[i + 2] == CIS_TUPLE_VENDOR {
                let start = i + 3;
                let end = (start + usize::from(length).saturating_sub(1)).min(cis.len());
                return Some((length, &cis[start..end]));
            }
            i += usize::from(length) + 1;
        }
        i += 1;
    }
    None
}

/// The module the vendor ID names, by `dhd_custom_sec.c`'s table for the 4335, and the NVRAM
/// file the stock system then loads (`nvram_net.txt` plus `_` and the name, the SEMCO module's
/// being the plain one). A length match and the first `length - 1` bytes, as the kernel compares;
/// `murata` (an A0 module) if none matches.
pub fn module_name(vendor: Option<(u8, &[u8])>) -> &'static str {
    const TABLE: [(u8, [u8; 2], &str); 6] = [
        (3, [0x33, 0x66], "semcosh"),
        (3, [0x33, 0x33], "semco"),
        (3, [0x33, 0x88], "semco3rd"),
        (3, [0x00, 0x11], "muratafem1"),
        (3, [0x00, 0x22], "muratafem2"),
        (3, [0x00, 0x33], "muratafem3"),
    ];
    if let Some((length, id)) = vendor {
        for (want, bytes, name) in TABLE {
            if length == want && id.len() >= 2 && id[..2] == bytes {
                return name;
            }
        }
    }
    "murata"
}
