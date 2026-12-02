//! FIMD1, the display controller: reads the state the bootloader left, and draws into a window.
//!
//! SBOOT shows its logo before it starts the image, so FIMD1, the DSI master and the panel are
//! running when `main` is entered, scanning a framebuffer in DRAM out to the panel
//! (`s3cfb.bootloaderfb=0x67000000`). [`Window::framebuffer`] finds that buffer from the
//! registers, and drawing into it shows at once. [`init`] sets it up again with a buffer of our
//! own.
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

const VIDINTCON0: usize = 0x130;
const VIDINTCON1: usize = 0x134;
/// `VIDINTCON0_INT_ENABLE`, `_INT_FRAME`, and `_FRAMESEL0` (2 bits at 15: 1 the vertical
/// sync) with `_FRAMESEL1` none (2 bits at 13).
const VIDINTCON0_INT_ENABLE: u32 = 1 << 0;
const VIDINTCON0_INT_FRAME: u32 = 1 << 12;
const VIDINTCON0_FRAMESEL_MASK: u32 = 0xF << 13;
const VIDINTCON0_FRAMESEL0_VSYNC: u32 = 1 << 15;
/// `VIDINTCON1_INT_FRAME`: the frame interrupt pending, written 1 to clear.
const VIDINTCON1_INT_FRAME: u32 = 1 << 1;
/// `SHD_VIDW_BUF_START`: the start address a window scans out now, the shadow copy that
/// `VIDWxxADD0B0` is taken into at the vertical sync.
const fn shadow_buf_start(window: usize) -> usize {
    0x40A0 + window * 8
}

/// The combiner group and source of FIMD1's frame interrupt (`irqs.h`
/// `EXYNOS5_IRQ_FIMD1_VSYNC`, `COMBINER_IRQ(18, 5)`).
const VSYNC_COMBINER: (u8, u8) = (18, 5);
/// The GIC interrupt ID FIMD1's frame interrupt arrives on: combiner group 18, which other
/// sources share (FIMD1's FIFO and system interrupts among them, not enabled here).
pub const VSYNC_IRQ: u16 = crate::drivers::combiner::gic_irq(VSYNC_COMBINER.0);

/// Turns on the frame interrupt at the start of each vertical sync, as `s3c_fb_enable_irq`
/// (without the FIFO one): `VIDINTCON0` and the combiner. Its handler must call
/// [`acknowledge_vsync`]. Only a controller in video mode scans frames and raises it.
pub fn enable_vsync_interrupt() {
    acknowledge_vsync();
    let v = reg(VIDINTCON0) & !VIDINTCON0_FRAMESEL_MASK;
    write(VIDINTCON0, v | VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME | VIDINTCON0_FRAMESEL0_VSYNC);
    crate::drivers::combiner::enable(VSYNC_COMBINER.0, VSYNC_COMBINER.1);
}

/// Turns the frame interrupt off again (`s3c_fb_disable_irq`).
pub fn disable_vsync_interrupt() {
    crate::drivers::combiner::disable(VSYNC_COMBINER.0, VSYNC_COMBINER.1);
    write(VIDINTCON0, reg(VIDINTCON0) & !(VIDINTCON0_INT_ENABLE | VIDINTCON0_INT_FRAME));
    acknowledge_vsync();
}

/// Clears a pending frame interrupt; returns whether one was pending.
pub fn acknowledge_vsync() -> bool {
    let pending = reg(VIDINTCON1) & VIDINTCON1_INT_FRAME != 0;
    if pending {
        write(VIDINTCON1, VIDINTCON1_INT_FRAME);
    }
    pending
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

    /// Points the window at the buffer at `base`, of the size and line layout it has now, as
    /// `s3c_fb_pan_display` does: the start and end written while the window's shadow
    /// registers are protected, so that the controller takes both together at the start of
    /// the next vertical sync, never in the middle of a frame. Until then it scans out the
    /// buffer before ([`scanning`](Self::scanning)), which must not be drawn into before.
    pub fn set_buffer(&self, base: u32) {
        let w = self.0;
        let (start, end, _) = self.buffer_registers();
        write(SHADOWCON, reg(SHADOWCON) | (SHADOWCON_PROTECT << w));
        write(buf_start(w), base);
        write(buf_end(w), base + (end - start));
        write(SHADOWCON, reg(SHADOWCON) & !(SHADOWCON_PROTECT << w));
    }

    /// The start address of the buffer the window scans out now (`SHD_VIDW_BUF_START`): what
    /// [`set_buffer`](Self::set_buffer) asked for once a vertical sync has taken it.
    pub fn scanning(&self) -> u32 {
        reg(shadow_buf_start(self.0))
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

// ---------------------------------------------------------------------------------------------
// Bring-up

const fn keycon0(window: usize) -> usize {
    0x140 + (window - 1) * 8
}
const fn winmap(window: usize) -> usize {
    0x180 + window * 4
}
const fn win_rgb_order(window: usize) -> usize {
    0x2020 + window * 4
}
const fn alpha0(window: usize) -> usize {
    0x21C + window * 8
}
const fn alpha1(window: usize) -> usize {
    0x220 + window * 8
}
const CLKGATE_MODE: usize = 0x1B0;
const BLENDCON: usize = 0x260;
const DP_MIE_CLKCON: usize = 0x27C;

const VIDCON0_CLKVALUP: u32 = 1 << 16;
const VIDCON0_VCLK_FREE: u32 = 1 << 5;
const VIDCON1_INV_VCLK: u32 = 1 << 7;
const VIDCON1_VCLK_RUN: u32 = 1 << 9;
/// `WINCONx`: 24-bit 888 (`BPPMODE` 0xB), word swap, 16-word bursts, alpha from `ALPHA1`.
const WINCON_24BPP: u32 = (1 << 15) | (0xB << 2) | (1 << 1);
const SHADOWCON_PROTECT: u32 = 1 << 10;
const DP_MIE_CLKCON_MDNIE: u32 = 3;

/// `CLKSRC_DISP1_0`, `CLKSRC_MASK_DISP1_0`, `CLKDIV_DISP1_0`: `sclk_fimd1` in bits 3:0, `sclk_mdnie1`
/// in bits 7:4 (`mach-exynos/clock-exynos5410.c:2850`, `regs-clock.h:392`).
const CLKSRC_DISP1_0: usize = soc::CMU_BASE + 0x1_022C;
const CLKSRC_MASK_DISP1_0: usize = soc::CMU_BASE + 0x1_032C;
const CLKDIV_DISP1_0: usize = soc::CMU_BASE + 0x1_052C;
const CLKGATE_IP_DISP1: usize = soc::CMU_BASE + 0x1_0928;
/// Source 6 of the clock group: `mout_mpll_bpll` (`exynos5_clkset_group_list`).
const SCLK_SOURCE_MPLL_BPLL: u32 = 6;
/// MPLL 532 MHz / 4 = 133 MHz, the board file's 134 MHz `sclk_fimd` and `sclk_mdnie` (measured:
/// 59.94 Hz with SBOOT's setup, 133 MHz pixel clock).
const SCLK_DIVIDER: u32 = 4;
/// `CLKGATE_IP_DISP1` bits of FIMD1 (`exynos5_clk_fimd1.ctrlbit`).
const GATE_FIMD1: u32 = (0x7 << 10) | 1;

/// The GT-I9500's video timing as FIMD sees it, from the board file
/// (`board-universal5410-display.c:149`; measured: what SBOOT programs).
pub const GT_I9500_TIMING: Timing =
    Timing { width: 1080, height: 1920, hbp: 16, hfp: 40, hsw: 10, vbp: 3, vfp: 12, vsw: 1 };

/// Where FIMD1's output goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// Through mDNIe and IELCD, as SBOOT and the vendor kernel (`CONFIG_FB_S5P_MDNIE`) set it.
    /// mDNIe and IELCD are left as they are.
    Mdnie,
    /// Straight to the DSI master (`DISP1BLK_CFG.FIMDBYPASS`), as the vendor kernel without
    /// `CONFIG_FB_S5P_MDNIE`.
    Direct,
}

/// One register of the bring-up: name, address, value.
pub type PlannedRegister = (&'static str, usize, u32);

fn vidtcon_values(t: &Timing) -> [u32; 3] {
    let e = |v: u32, bit: u32| ((v >> 11) & 1) << bit;
    [
        ((t.vbp - 1) << 16) | ((t.vfp - 1) << 8) | (t.vsw - 1),
        ((t.hbp - 1) << 16) | ((t.hfp - 1) << 8) | (t.hsw - 1),
        (((t.height - 1) & 0x7FF) << 11) | ((t.width - 1) & 0x7FF) | e(t.height - 1, 23) | e(t.width - 1, 22),
    ]
}

fn vidcon0_value(path: Path) -> u32 {
    // RGB output, CLKVAL 0 (the pixel clock is sclk_fimd itself), as SBOOT leaves it
    // (measured 0x00010023 running). VCLK_FREE: IELCD's setup (`s3c_ielcd_setup`).
    VIDCON0_CLKVALUP | if path == Path::Mdnie { VIDCON0_VCLK_FREE } else { 0 }
}

fn coordinates(x: u32, y: u32) -> u32 {
    ((x & 0x7FF) << 11) | (y & 0x7FF) | (((x >> 11) & 1) << 23) | (((y >> 11) & 1) << 22)
}

fn buffer_size_value(fb: &Framebuffer) -> u32 {
    let page = fb.width * 4;
    let offset = fb.stride as u32 - page;
    ((offset & 0x1FFF) << 13) | (page & 0x1FFF) | (((offset >> 13) & 1) << 27) | (((page >> 13) & 1) << 26)
}

/// The registers [`init`] writes for `window` scanning out `fb` with `timing`, with their
/// values, to compare with what the bootloader left. Offsets in FIMD1, except the clocks.
pub fn planned_registers(timing: &Timing, window: Window, fb: &Framebuffer, path: Path) -> [PlannedRegister; 15] {
    let w = window.index();
    let f = soc::FIMD1_BASE;
    let [t0, t1, t2] = vidtcon_values(timing);
    let (src, div) = (mmio::read(CLKSRC_DISP1_0), mmio::read(CLKDIV_DISP1_0));
    let d = SCLK_DIVIDER - 1;
    [
        ("CLKSRC_DISP1_0", CLKSRC_DISP1_0, (src & !0xFF) | SCLK_SOURCE_MPLL_BPLL | (SCLK_SOURCE_MPLL_BPLL << 4)),
        ("CLKDIV_DISP1_0", CLKDIV_DISP1_0, (div & !0xFF) | d | (d << 4)),
        ("VIDCON0", f + VIDCON0, vidcon0_value(path) | VIDCON0_ENVID),
        ("VIDCON1", f + VIDCON1, VIDCON1_INV_VCLK | VIDCON1_VCLK_RUN),
        ("VIDTCON0", f + VIDTCON0, t0),
        ("VIDTCON1", f + VIDTCON1, t1),
        ("VIDTCON2", f + VIDTCON2, t2),
        ("SHADOWCON", f + SHADOWCON, 1 << w),
        ("WINCON", f + wincon(w), WINCON_24BPP | WINCON_ENWIN),
        ("VIDOSD_A", f + vidosd(w), coordinates(0, 0)),
        ("VIDOSD_B", f + vidosd(w) + 4, coordinates(timing.width - 1, timing.height - 1)),
        ("BUF_START", f + buf_start(w), fb.base as u32),
        ("BUF_END", f + buf_end(w), (fb.base + fb.len()) as u32),
        ("BUF_SIZE", f + buf_size(w), buffer_size_value(fb)),
        ("DP_MIE_CLKCON", f + DP_MIE_CLKCON, if path == Path::Mdnie { DP_MIE_CLKCON_MDNIE } else { 0 }),
    ]
}

fn write(offset: usize, value: u32) {
    mmio::write(soc::FIMD1_BASE + offset, value);
}

fn clear_window(w: usize) {
    write(wincon(w), 0);
    write(vidosd(w), 0);
    write(vidosd(w) + 4, 0);
    write(vidosd(w) + 8, 0);
    write(SHADOWCON, reg(SHADOWCON) & !((1 << w) | (SHADOWCON_PROTECT << w)));
}

/// Sets FIMD1 up to scan `fb` out through `window` over the whole screen, and starts it: what
/// the vendor kernel's `s3c_fb_enable` and `s3c_fb_set_par` do (`drivers/video/s3c-fb.c`), with
/// the board's settings (`board-universal5410-display.c`: `universal5410_lcd1_pdata`, 24 bpp,
/// `VIDCON1_INV_VCLK`, `sclk_fimd` 134 MHz from `mout_mpll_bpll`).
///
/// The DSI master must be running in video mode, since FIMD feeds it ([`Dsim::init`]). With
/// [`Path::Mdnie`], mDNIe and IELCD are not set up here: they must be running as the bootloader
/// left them.
///
/// The other windows are turned off. `fb` holds `0x00RRGGBB` pixels, `fb.width` of them per
/// line: it must be `timing.width` by `timing.height`.
///
/// [`Dsim::init`]: crate::drivers::dsim::Dsim::init
pub fn init(timing: &Timing, window: Window, fb: &Framebuffer, path: Path) {
    let w = window.index();
    let mct = crate::drivers::mct::Mct::new();
    stop();

    // Clocks (exynos5_fimd1_setup_clock, keep_lcd_clk)
    mmio::modify(CLKGATE_IP_DISP1, 0, GATE_FIMD1);
    mmio::modify(CLKSRC_DISP1_0, 0xFF, SCLK_SOURCE_MPLL_BPLL | (SCLK_SOURCE_MPLL_BPLL << 4));
    mmio::modify(CLKDIV_DISP1_0, 0xFF, (SCLK_DIVIDER - 1) | ((SCLK_DIVIDER - 1) << 4));
    mmio::modify(CLKSRC_MASK_DISP1_0, 0, 1 | (1 << 4));
    mct.delay_us(10);

    // s3c_fb_enable
    write(VIDCON1, VIDCON1_INV_VCLK | VIDCON1_VCLK_RUN);
    write(CLKGATE_MODE, 1);
    for other in 0..WINDOWS {
        clear_window(other);
    }
    // s3c_fb_configure_lcd
    write(BLENDCON, reg(BLENDCON) | 1);
    let [t0, t1, t2] = vidtcon_values(timing);
    write(VIDTCON0, t0);
    write(VIDTCON1, t1);
    write(VIDTCON2, t2);

    // s3c_fb_set_par, with the window's shadow registers held until it is all written
    write(SHADOWCON, reg(SHADOWCON) | (SHADOWCON_PROTECT << w));
    write(buf_start(w), fb.base as u32);
    write(buf_end(w), (fb.base + fb.len()) as u32);
    write(buf_size(w), buffer_size_value(fb));
    write(vidosd(w), coordinates(0, 0));
    write(vidosd(w) + 4, coordinates(timing.width - 1, timing.height - 1));
    if w > 0 {
        // Plane alpha 1 fully opaque (vidosd_c(0, 0, 0, 0xff, 0xff, 0xff): the high nibbles here,
        // the low ones in VIDWxALPHA1), and the size in VIDOSDxD.
        write(vidosd(w) + 8, 0xFFF);
        write(vidosd(w) + 12, timing.width * timing.height);
        write(alpha0(w), 0);
        write(alpha1(w), 0x0F_0F0F);
        // Colour key off.
        write(keycon0(w), 0);
        write(keycon0(w) + 4, 0xFF_FFFF);
    } else {
        write(vidosd(w) + 8, timing.width * timing.height);
    }
    write(win_rgb_order(w), 0);
    write(winmap(w), 0);
    write(wincon(w), WINCON_24BPP | WINCON_ENWIN);
    write(SHADOWCON, (reg(SHADOWCON) | (1 << w)) & !(SHADOWCON_PROTECT << w));

    // The path (exynos_fimd_gpio_setup_24bpp; s3c_ielcd_setup for DP_MIE_CLKCON)
    match path {
        Path::Mdnie => write(DP_MIE_CLKCON, DP_MIE_CLKCON_MDNIE),
        Path::Direct => {
            write(DP_MIE_CLKCON, 0);
            mmio::modify(soc::DISP1BLK_CFG, (1 << 14) | 1, 1 << 15);
        }
    }
    reset_path_fifo();

    write(VIDCON0, vidcon0_value(path));
    write(VIDCON0, vidcon0_value(path) | VIDCON0_ENVID);
}

impl Framebuffer {
    /// A buffer of `width` by `height` pixels at `base`, lines packed (stride `width * 4`).
    pub const fn new(base: usize, width: u32, height: u32) -> Self {
        Self { base, width, height, stride: width as usize * 4 }
    }
}

// ---------------------------------------------------------------------------------------------
// Windows as layers

/// A window's picture and place on the screen: see [`set_window`].
///
/// The buffer holds premultiplied ARGB8888 pixels (`0xAARRGGBB` words, each colour already
/// multiplied by the alpha), `width` by `height` of them, lines `stride` bytes apart. Window 0,
/// the lowest, shows the colours as they are (its alpha is not blended with anything).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Overlay {
    /// Address of the top-left pixel, in DRAM, a multiple of 4.
    pub address: usize,
    /// Bytes from one line to the next, a multiple of 4, at least `width * 4`.
    pub stride: usize,
    /// Width of the picture in pixels.
    pub width: usize,
    /// Height of the picture in pixels.
    pub height: usize,
    /// Screen column of its left edge; what lies left of or past the screen is cut off.
    pub x: i32,
    /// Screen line of its top edge, as `x`.
    pub y: i32,
    /// Plane alpha, multiplied into every pixel's: 255 = as the pixels say, 0 = invisible.
    /// Not for window 0.
    pub alpha: u8,
}

/// Why [`set_window`] refused an overlay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OverlayError {
    /// Its address, stride or size is not one the controller takes.
    BadSize,
}

/// The largest side of a window (12-bit coordinates).
const MAX_SIDE: usize = 0x1000;
/// `WINCONx`: A888 (`BPPMODE` 0xD), the blend by the pixel's alpha (`BLD_PIX`), `ALPHA_SEL`,
/// `ALPHA_MUL` (the plane alpha times the pixel's), and the burst lengths
/// (`regs-fb.h:221-264`).
const WINCON_A888: u32 = 0xD << 2;
const WINCON_BLD_PIX: u32 = 1 << 6;
const WINCON_ALPHA_SEL: u32 = 1 << 1;
const WINCON_ALPHA_MUL: u32 = 1 << 7;
const WINCON_WSWP: u32 = 1 << 15;
const WINCON_BURST_4: u32 = 2 << 9;
/// Narrower windows take 4-word bursts (as the 4412's FIMD).
const MIN_WIDTH_FOR_BURST_16: usize = 128;
/// `BLENDEQ(window - 1)`: `A_FUNC` (bits 0-3) and `B_FUNC` (6-9) of a premultiplied blend,
/// `s3c-fb.c:956` `blendeq(S3C_FB_BLENDING_PREMULT)`: colour x 1 (or x the plane alpha) +
/// below x (1 - alpha).
const fn blendeq(window: usize) -> usize {
    0x240 + window * 4
}
const BLENDEQ_ONE: u32 = 0x1;
const BLENDEQ_ONE_MINUS_ALPHA_A: u32 = 0x3;
const BLENDEQ_ALPHA0: u32 = 0x6;
/// `BLENDCON_NEW_8BIT_ALPHA_VALUE`.
const BLENDCON_8BIT: u32 = 1;

/// Holds back what [`set_window`] writes for `windows` (bit n: window n): it applies together,
/// at the first vertical sync after [`release_updates`]. For changes to several windows that
/// must appear in the same frame.
pub fn hold_updates(windows: u32) {
    let mask = windows & ((1 << WINDOWS) - 1);
    write(SHADOWCON, reg(SHADOWCON) | (mask * SHADOWCON_PROTECT));
}

/// Ends a [`hold_updates`] of `windows`.
pub fn release_updates(windows: u32) {
    let mask = windows & ((1 << WINDOWS) - 1);
    write(SHADOWCON, reg(SHADOWCON) & !(mask * SHADOWCON_PROTECT));
}

/// Shows `overlay` in `window`, over the lower windows, from the next vertical sync; `None`
/// hides the window. The window's registers apply together: its shadow update is held while
/// they are written, as `s3c-fb.c`'s `s3c_fb_set_win_config` writes them (`:2190-2250`), unless
/// [`hold_updates`] holds it already. Returns at once; [`Window::scanning`] tells when it has
/// applied. The part outside the screen is cut off; an overlay wholly outside hides the
/// window. FIMD1 must be running ([`init`]). The buffer's cached lines are not cleaned here.
pub fn set_window(window: Window, overlay: Option<&Overlay>) -> Result<(), OverlayError> {
    if let Some(o) = overlay
        && (o.address % 4 != 0
            || o.stride % 4 != 0
            || o.width > MAX_SIDE
            || o.height > MAX_SIDE
            || o.stride < o.width * 4
            || o.stride - o.width * 4 > 0x3FFF
            || o.address < soc::DRAM_BASE
            || o.address + o.stride * o.height > soc::DRAM_NS_END)
    {
        return Err(OverlayError::BadSize);
    }
    let w = window.index();
    let t2 = reg(VIDTCON2);
    let screen_w = (field12(t2, 0, 22) + 1) as i32;
    let screen_h = (field12(t2, 11, 23) + 1) as i32;
    let shown = overlay.and_then(|o| {
        let (x0, y0) = (o.x.max(0), o.y.max(0));
        let x1 = (o.x + o.width as i32).min(screen_w);
        let y1 = (o.y + o.height as i32).min(screen_h);
        (x1 > x0 && y1 > y0).then(|| (o, x0, y0, (x1 - x0) as usize, (y1 - y0) as usize))
    });
    let protect = SHADOWCON_PROTECT << w;
    let channel = 1 << w;
    // held by `hold_updates`: applies at its `release_updates`
    let release = if reg(SHADOWCON) & protect != 0 { 0 } else { protect };
    write(SHADOWCON, reg(SHADOWCON) | protect);
    let Some((o, x, y, width, height)) = shown else {
        write(wincon(w), reg(wincon(w)) & !WINCON_ENWIN);
        write(SHADOWCON, reg(SHADOWCON) & !(channel | release));
        return Ok(());
    };
    let (skip_x, skip_y) = ((x - o.x) as usize, (y - o.y) as usize);
    let start = (o.address + skip_y * o.stride + skip_x * 4) as u32;
    let fb = Framebuffer { base: start as usize, width: width as u32, height: height as u32, stride: o.stride };
    write(buf_start(w), start);
    write(buf_end(w), start + (o.stride * height) as u32);
    write(buf_size(w), buffer_size_value(&fb));
    write(vidosd(w), coordinates(x as u32, y as u32));
    write(vidosd(w) + 4, coordinates((x as usize + width - 1) as u32, (y as usize + height - 1) as u32));
    let size = (width * height) as u32;
    let burst = if width < MIN_WIDTH_FOR_BURST_16 { WINCON_BURST_4 } else { 0 };
    if w == 0 {
        // the size in VIDOSD0C; no blending below the lowest window
        write(vidosd(w) + 8, size);
        write(wincon(w), WINCON_24BPP | burst | WINCON_ENWIN);
    } else {
        // alpha0 the plane alpha, alpha1 opaque (`s3c_fb_set_win_config`): the high nibbles
        // in VIDOSDxC, the low ones in VIDWxALPHA0/1 (`vidosd_c`, `vidw_alpha` with
        // `has_osd_alpha`)
        let plane = o.alpha < 255;
        let (a0, a1) = if plane { (u32::from(o.alpha), 0) } else { (0, 0xFF) };
        let high = |a: u32| (a & 0xF0) >> 4;
        let low = |a: u32| a & 0x0F;
        let c = (high(a0) << 20) | (high(a0) << 16) | (high(a0) << 12) | (high(a1) << 8) | (high(a1) << 4) | high(a1);
        write(vidosd(w) + 8, c);
        write(alpha0(w), (low(a0) << 16) | (low(a0) << 8) | low(a0));
        write(alpha1(w), (low(a1) << 16) | (low(a1) << 8) | low(a1));
        if w <= 2 {
            write(vidosd(w) + 12, size);
        }
        let a = if plane { BLENDEQ_ALPHA0 } else { BLENDEQ_ONE };
        write(blendeq(w - 1), a | (BLENDEQ_ONE_MINUS_ALPHA_A << 6));
        write(BLENDCON, reg(BLENDCON) | BLENDCON_8BIT);
        // no colour key
        write(keycon0(w), 0);
        write(keycon0(w) + 4, 0xFF_FFFF);
        let mul = if plane { WINCON_ALPHA_MUL } else { 0 };
        write(wincon(w), WINCON_A888 | WINCON_BLD_PIX | WINCON_ALPHA_SEL | mul | WINCON_WSWP | burst | WINCON_ENWIN);
    }
    write(win_rgb_order(w), 0);
    write(winmap(w), 0);
    write(SHADOWCON, (reg(SHADOWCON) | channel) & !release);
    Ok(())
}

/// Reads one of the addresses [`planned_registers`] returns.
///
/// # Panics
///
/// If `address` is not one of them.
pub fn planned_register(address: usize) -> u32 {
    let clocks = [CLKSRC_DISP1_0, CLKDIV_DISP1_0, CLKSRC_MASK_DISP1_0, CLKGATE_IP_DISP1];
    assert!(
        clocks.contains(&address) || (soc::FIMD1_BASE..soc::FIMD1_BASE + 0x2_1000).contains(&address),
        "{:#x} is not a FIMD1 or display clock register",
        address
    );
    mmio::read(address)
}

/// The display clocks: `CLKSRC_DISP1_0`, `CLKSRC_MASK_DISP1_0`, `CLKDIV_DISP1_0`,
/// `CLKGATE_IP_DISP1`.
pub fn clocks() -> [u32; 4] {
    [CLKSRC_DISP1_0, CLKSRC_MASK_DISP1_0, CLKDIV_DISP1_0, CLKGATE_IP_DISP1].map(mmio::read)
}

/// IELCD's registers (`regs-ielcd.h`): name and offset.
pub const IELCD_REGISTERS: [(&str, usize); 9] = [
    ("VIDCON0", 0x00),
    ("VIDCON1", 0x04),
    ("VIDTCON0", 0x10),
    ("VIDTCON1", 0x14),
    ("VIDTCON2", 0x18),
    ("WINCON0", 0x20),
    ("VIDOSD0C", 0x48),
    ("VIDW00ADD2", 0x100),
    ("AUXCON", 0x278),
];

/// Reads IELCD's register at `offset`, one of [`IELCD_REGISTERS`].
pub fn ielcd_register(offset: usize) -> u32 {
    assert!(IELCD_REGISTERS.iter().any(|&(_, o)| o == offset));
    mmio::read(soc::IELCD_BASE + offset)
}
