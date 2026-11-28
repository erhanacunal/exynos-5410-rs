//! FIMD1, the display controller: reads the state the bootloader left, and draws into a window.
//!
//! SBOOT shows its logo before it starts the image, so FIMD1, the DSI master and the panel are
//! running when `main` is entered, scanning a framebuffer in DRAM out to the panel
//! (`s3cfb.bootloaderfb=0x67000000`). [`Window::framebuffer`] finds that buffer from the
//! registers, and drawing into it shows at once; no setup of our own yet.
//!
//! The block is FIMD v8 (`CONFIG_FB_EXYNOS_FIMD_V8`, `ip_version = EXYNOS5_813`), whose
//! `VIDCON1` and timing registers sit at +0x20000. Offsets and fields:
//! `plat-samsung/include/plat/regs-fb.h` and `regs-fb-v4.h`; the window layout:
//! `drivers/video/s3c-fb.c:5139` `s3c_fb_data_exynos5` (5 windows, OSD stride 16).

use crate::{mmio, mmu, soc};

/// Number of hardware windows (overlays).
pub const WINDOWS: usize = 5;

const VIDCON0: usize = 0x00;
const VIDOUT_CON: usize = 0x2_0000;
const VIDCON1: usize = 0x2_0004;
const VIDTCON0: usize = 0x2_0010;
const VIDTCON1: usize = 0x2_0014;
const VIDTCON2: usize = 0x2_0018;
const SHADOWCON: usize = 0x34;
const fn wincon(window: usize) -> usize {
    0x20 + window * 4
}
const fn vidosd(window: usize) -> usize {
    0x40 + window * 16
}
const fn buf_start(window: usize) -> usize {
    0xA0 + window * 8
}
const fn buf_end(window: usize) -> usize {
    0xD0 + window * 8
}
const fn buf_size(window: usize) -> usize {
    0x100 + window * 4
}

const VIDCON0_ENVID: u32 = 0b11;
const VIDCON0_DSI_EN: u32 = 1 << 30;
const WINCON_ENWIN: u32 = 1 << 0;

fn reg(offset: usize) -> u32 {
    mmio::read(soc::FIMD1_BASE + offset)
}

/// A 12-bit field split as in the FIMD's coordinate registers: 11 bits at `shift`, the 12th at
/// `extra`.
fn field12(value: u32, shift: u32, extra: u32) -> u32 {
    ((value >> shift) & 0x7FF) | (((value >> extra) & 1) << 11)
}

/// A 14-bit field of `VIDWxxADD2`: 13 bits at `shift`, the 14th at `extra`.
fn field14(value: u32, shift: u32, extra: u32) -> u32 {
    ((value >> shift) & 0x1FFF) | (((value >> extra) & 1) << 13)
}

/// Where the frame is in its scan-out, `VIDCON1.VSTATUS`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScanPhase {
    /// Vertical sync pulse.
    Vsync,
    /// Vertical back porch.
    BackPorch,
    /// Active lines.
    Active,
    /// Vertical front porch.
    FrontPorch,
}

/// The video timing programmed in `VIDTCON0`-`2`, in pixels and lines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Active pixels per line.
    pub width: u32,
    /// Active lines.
    pub height: u32,
    /// Horizontal back porch, front porch and sync width.
    pub hbp: u32,
    #[allow(missing_docs)]
    pub hfp: u32,
    #[allow(missing_docs)]
    pub hsw: u32,
    /// Vertical back porch, front porch and sync width.
    pub vbp: u32,
    #[allow(missing_docs)]
    pub vfp: u32,
    #[allow(missing_docs)]
    pub vsw: u32,
}

impl Timing {
    /// Pixel clocks per frame, blanking included.
    pub fn pixels_per_frame(&self) -> u32 {
        (self.width + self.hbp + self.hfp + self.hsw) * (self.height + self.vbp + self.vfp + self.vsw)
    }
}

/// `VIDCON0`: output path, clock divider, `ENVID`.
pub fn vidcon0() -> u32 {
    reg(VIDCON0)
}

/// `VIDCON1`: polarities and the current line and phase.
pub fn vidcon1() -> u32 {
    reg(VIDCON1)
}

/// `VIDOUT_CON`: RGB or i80 output.
pub fn vidout_con() -> u32 {
    reg(VIDOUT_CON)
}

/// `SHADOWCON`: per window, DMA channel enable and shadow-register protection.
pub fn shadowcon() -> u32 {
    reg(SHADOWCON)
}

/// `VIDTCON0`, `1`, `2` as read.
pub fn vidtcon() -> [u32; 3] {
    [reg(VIDTCON0), reg(VIDTCON1), reg(VIDTCON2)]
}

/// Whether the controller is scanning out (`ENVID` and `ENVID_F`).
pub fn is_enabled() -> bool {
    vidcon0() & VIDCON0_ENVID == VIDCON0_ENVID
}

/// Whether the output goes to the DSI master (`VIDCON0.DSI_EN`, set for i80 command mode).
pub fn dsi_enabled() -> bool {
    vidcon0() & VIDCON0_DSI_EN != 0
}

/// Stops the scan-out at the end of the current frame (clears `ENVID_F`), and waits two
/// frames for it to finish.
pub fn stop() {
    crate::mmio::modify(soc::FIMD1_BASE + VIDCON0, 1, 0);
    crate::drivers::mct::Mct::new().delay_ms(40);
}

/// Starts the scan-out (`ENVID` and `ENVID_F`) with the registers as they are.
pub fn start() {
    crate::mmio::modify(soc::FIMD1_BASE + VIDCON0, 0, VIDCON0_ENVID);
}

/// The timing the controller runs with. The registers hold each value minus one.
pub fn timing() -> Timing {
    let [t0, t1, t2] = vidtcon();
    let byte = |v: u32, shift: u32| ((v >> shift) & 0xFF) + 1;
    Timing {
        width: field12(t2, 0, 22) + 1,
        height: field12(t2, 11, 23) + 1,
        hbp: byte(t1, 16),
        hfp: byte(t1, 8),
        hsw: byte(t1, 0),
        vbp: byte(t0, 16),
        vfp: byte(t0, 8),
        vsw: byte(t0, 0),
    }
}

/// The line being scanned out (`VIDCON1.LINECNT`).
pub fn line() -> u32 {
    (vidcon1() >> 16) & 0x7FF
}

/// The phase of the frame being scanned out.
pub fn phase() -> ScanPhase {
    match (vidcon1() >> 13) & 0b11 {
        0 => ScanPhase::Vsync,
        1 => ScanPhase::BackPorch,
        2 => ScanPhase::Active,
        _ => ScanPhase::FrontPorch,
    }
}

/// Waits for the start of the next vertical sync, polling, at most `max_polls` reads. Returns
/// whether it came: a controller that is stopped, or in command mode, never gets there.
pub fn wait_vsync(max_polls: u32) -> bool {
    let mut polls = 0;
    while phase() == ScanPhase::Vsync {
        polls += 1;
        if polls > max_polls {
            return false;
        }
    }
    while phase() != ScanPhase::Vsync {
        polls += 1;
        if polls > max_polls {
            return false;
        }
    }
    true
}

/// One of the [`WINDOWS`] windows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window(usize);

impl Window {
    /// Window `index`.
    ///
    /// # Panics
    ///
    /// If `index` is not below [`WINDOWS`].
    pub const fn new(index: usize) -> Self {
        assert!(index < WINDOWS);
        Self(index)
    }

    /// The windows, 0 to 4.
    pub fn all() -> impl Iterator<Item = Self> {
        (0..WINDOWS).map(Self)
    }

    /// The window's index.
    pub const fn index(&self) -> usize {
        self.0
    }

    /// `WINCONx`: enable, pixel format, byte swapping, burst length.
    pub fn wincon(&self) -> u32 {
        reg(wincon(self.0))
    }

    /// `VIDOSDxA` and `VIDOSDxB`: top-left and bottom-right corners on the screen.
    pub fn osd(&self) -> (u32, u32) {
        (reg(vidosd(self.0)), reg(vidosd(self.0) + 4))
    }

    /// `VIDWxxADD0B0`, `VIDWxxADD1B0`, `VIDWxxADD2`: buffer start, end, and line size.
    pub fn buffer_registers(&self) -> (u32, u32, u32) {
        (reg(buf_start(self.0)), reg(buf_end(self.0)), reg(buf_size(self.0)))
    }

    /// Whether the window is on: `WINCONx.ENWIN`, and its DMA channel in `SHADOWCON`.
    pub fn is_enabled(&self) -> bool {
        self.wincon() & WINCON_ENWIN != 0 && shadowcon() & (1 << self.0) != 0
    }

    /// `WINCONx.BPPMODE_F`: 0xB is 24-bit 888 (one 32-bit word per pixel, the top byte
    /// ignored), 0xD 32-bit A888.
    pub fn bpp_mode(&self) -> u32 {
        (self.wincon() >> 2) & 0xF
    }

    /// Bytes per pixel of the window's format, if this module knows it.
    pub fn bytes_per_pixel(&self) -> Option<u32> {
        match self.bpp_mode() {
            0x5..=0x7 => Some(2),
            0x8..=0xE => Some(4),
            _ => None,
        }
    }

    /// Position and size of the window on the screen: (x, y, width, height).
    pub fn rect(&self) -> (u32, u32, u32, u32) {
        let (a, b) = self.osd();
        let (x0, y0) = (field12(a, 11, 23), field12(a, 0, 22));
        let (x1, y1) = (field12(b, 11, 23), field12(b, 0, 22));
        (x0, y0, x1.saturating_sub(x0) + 1, y1.saturating_sub(y0) + 1)
    }

    /// The buffer this window scans out, if it is on and in a 32-bit format.
    pub fn framebuffer(&self) -> Option<Framebuffer> {
        if !self.is_enabled() || self.bytes_per_pixel() != Some(4) {
            return None;
        }
        let (start, _end, size) = self.buffer_registers();
        let (_, _, width, height) = self.rect();
        let page_width = field14(size, 0, 26);
        let offset = field14(size, 13, 27);
        Some(Framebuffer {
            base: start as usize,
            width,
            height,
            stride: (page_width + offset) as usize,
        })
    }
}

/// A 32-bit-per-pixel buffer in DRAM that a window scans out: `0x00RRGGBB` per pixel
/// (checked on the phone with `display_test`'s colour bars).
///
/// Writes go through the caches when the MMU is on: [`flush`](Self::flush) writes them out to
/// DRAM, where the controller reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Framebuffer {
    /// Address of the top-left pixel.
    pub base: usize,
    /// Pixels per line.
    pub width: u32,
    /// Lines.
    pub height: u32,
    /// Bytes from one line to the next.
    pub stride: usize,
}

impl Framebuffer {
    /// Bytes from the first pixel to past the last.
    pub fn len(&self) -> usize {
        self.stride * self.height as usize
    }

    /// Whether the buffer has no pixels.
    pub fn is_empty(&self) -> bool {
        self.width == 0 || self.height == 0
    }

    fn in_dram(&self) -> bool {
        self.base >= soc::DRAM_BASE && self.base + self.len() <= soc::DRAM_NS_END
    }

    /// Fills a rectangle, clipped to the buffer.
    ///
    /// # Panics
    ///
    /// If the buffer is not in the Non-secure DRAM: its registers are wrong.
    pub fn fill_rect(&self, x: u32, y: u32, width: u32, height: u32, color: u32) {
        assert!(self.in_dram(), "framebuffer {:#x}+{:#x} is not in DRAM", self.base, self.len());
        let x1 = x.saturating_add(width).min(self.width);
        let y1 = y.saturating_add(height).min(self.height);
        for row in y.min(y1)..y1 {
            let line = (self.base + row as usize * self.stride) as *mut u32;
            for column in x.min(x1)..x1 {
                // SAFETY: inside the buffer (clipped above), which is DRAM the controller
                // reads and no Rust object occupies (checked by `in_dram`; the address comes
                // from the bootloader, outside every image's `memory.x`).
                unsafe { line.add(column as usize).write_volatile(color) };
            }
        }
    }

    /// Fills the whole buffer.
    pub fn clear(&self, color: u32) {
        self.fill_rect(0, 0, self.width, self.height, color);
    }

    /// Makes what was drawn visible to the controller: cleans the buffer out of the caches if
    /// the MMU is on.
    pub fn flush(&self) {
        self.flush_rows(0, self.height);
    }

    /// [`flush`](Self::flush) for lines `y` to `y + height` only.
    pub fn flush_rows(&self, y: u32, height: u32) {
        let y0 = y.min(self.height);
        let y1 = y.saturating_add(height).min(self.height);
        if mmu::is_enabled() && y1 > y0 {
            mmu::clean_dcache_range(self.base + y0 as usize * self.stride, (y1 - y0) as usize * self.stride);
        }
    }
}

/// `CLKGATE_IP_DISP1` (CMU + 0x10928, `regs-clock.h:473`): the DISP1 block's clock gates,
/// FIMD1 and DSIM1 among them. Reading FIMD1 with its gate closed would not answer.
pub fn clock_gate() -> u32 {
    mmio::read(soc::CMU_BASE + 0x1_0928)
}

/// Pulses `DISP1BLK_CFG.FIFORST_DISP1` (bit 23) low and high again: resets the FIFO between
/// FIMD1 (through mDNIe) and the DSI master, which the vendor kernel sets when it sets up the
/// path (`exynos_fimd_gpio_setup_24bpp`).
pub fn reset_path_fifo() {
    crate::mmio::modify(soc::DISP1BLK_CFG, 1 << 23, 0);
    crate::drivers::mct::Mct::new().delay_us(10);
    crate::mmio::modify(soc::DISP1BLK_CFG, 0, 1 << 23);
}

/// `DISP1BLK_CFG`, and whether FIMD1 goes straight to the DSI master (bit 15, `FIMDBYPASS`)
/// rather than through mDNIe (bit 14).
pub fn path() -> (u32, bool) {
    let cfg = mmio::read(soc::DISP1BLK_CFG);
    (cfg, cfg & (1 << 15) != 0)
}
