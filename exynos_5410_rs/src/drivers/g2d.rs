//! FIMG2D, the 2D engine (`0x10850000`): solid fills and blits, with colour format conversion,
//! Porter-Duff blending, global alpha, scaling (nearest or bilinear), rotation by quarter
//! turns and flips, and a clip window. Item 3 of `docs/PLAN.md`'s graphics plan.
//!
//! From the vendor kernel, `drivers/media/video/exynos/fimg2d/` (version 4.x, `IP_VER_G2D_5A`,
//! `hw_ver` 0x42 in `board-universal5410-media.c`):
//!
//! - registers and bits: `fimg2d4x_regs.h`;
//! - the programming of one blit: `fimg2d4x_blt.c` (`fimg2d4x_configure`, `_run`, `fast_op`)
//!   and `fimg2d4x_hw.c` (`fimg2d4x_init`, the blend coefficient table, rotation);
//! - clocks: `fimg2d_clk.c`. On this SoC the engine runs from `aclk_acp`, which is never
//!   switched off; only the gate `CLKGATE_IP_G2D` (`EXYNOS5_CLKGATE_IP_G2D`, CMU + 0x8800)
//!   bits 3 and 10 (`"fimg2d"` in `clock-exynos5410.c`) opens it. Its power domain `pd-g2d`
//!   has no register (`pm_domains.c`: `EXYNOS_GPD(exynos5_pd_g2d, NULL, ...)`).
//!
//! The engine reads and writes DRAM by physical address: the kernel turns its System MMU
//! (`0x10A60000`, gate bit 7) on only for user-space buffers. Its AXI port does not snoop the
//! caches (the kernel's `CCI_SNOOP` is not defined), so [`G2d::blit`] and [`G2d::fill`] clean
//! the source lines out of the caches and flush the destination's before the engine starts,
//! and flush the destination's again when it is done.
//!
//! [`Batch`] puts many fills and blits in DRAM as command lists the engine's DMA reads and
//! runs one after the other, started once and ended by one interrupt: the format of the
//! mainline kernel's `exynos_drm_g2d.c` (the vendor kernel's `fimg2d` does not use it). A list
//! is a word with its count of pairs, the pairs (a register's offset, its value), and right
//! after them a word with the next list's address (0 ends; measured: a link at the end of the
//! list's room is not seen, the run stops after the first list): 1 KiB each there (`G2D_CMDLIST_SIZE`), one blit a
//! list, the lists linked.
//!
//! The engine ends a blit with its interrupt (SPI 91, `EXYNOS5_IRQ_2D`; `INTC_PEND` bit 0), as
//! the kernel's `fimg2d4x_run` and `_stop`: the handler clears it and counts the blit, and the
//! caller waits asleep in `wfi`. The application initialises the interrupt controller
//! (`irq::init`) before [`G2d::new`] and enables IRQs; a periodic timer tick bounds a hung
//! engine's wait (without one, nothing wakes the core to see the timeout).

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::drivers::mct::Mct;
use crate::{irq, mmio, mmu};

/// Registers, from `EXYNOS5_PA_FIMG2D`.
pub const BASE: usize = 0x1085_0000;
/// `EXYNOS5_IRQ_2D`.
pub const IRQ: u16 = 32 + 91;
/// `EXYNOS5_PA_SYSMMU_2D`: the engine's System MMU.
pub const SYSMMU_BASE: usize = 0x10A6_0000;

/// `EXYNOS5_CLKGATE_IP_G2D`.
const CLKGATE_IP_G2D: usize = crate::soc::CMU_BASE + 0x8800;
/// `EXYNOS5410_CLKDIV_G2D`.
const CLKDIV_G2D: usize = crate::soc::CMU_BASE + 0x8500;
/// The `"fimg2d"` gate.
const GATE_G2D: u32 = (1 << 3) | (1 << 10);
/// The System MMU's gate.
const GATE_SYSMMU: u32 = 1 << 7;

// Registers, `fimg2d4x_regs.h`.
const DMA_SFR_BASE_ADDR: usize = 0x080;
const DMA_COMMAND: usize = 0x084;
const DMA_STATUS: usize = 0x08C;
const DMA_HOLD_CMD: usize = 0x090;
const SOFT_RESET: usize = 0x000;
const INTEN: usize = 0x004;
const INTC_PEND: usize = 0x00C;
const FIFO_STAT: usize = 0x010;
const BITBLT_START: usize = 0x100;
const BITBLT_COMMAND: usize = 0x104;
const BLEND_FUNCTION: usize = 0x108;
const ROUND_MODE: usize = 0x10C;
const ROTATE: usize = 0x200;
const DST_PAT_DIRECT: usize = 0x208;
const SRC_SELECT: usize = 0x300;
const SRC_BASE_ADDR: usize = 0x304;
const SRC_STRIDE: usize = 0x308;
const SRC_COLOR_MODE: usize = 0x30C;
const SRC_LEFT_TOP: usize = 0x310;
const SRC_RIGHT_BOTTOM: usize = 0x314;
const SRC_REPEAT_MODE: usize = 0x31C;
const SRC_A8_RGB_EXT: usize = 0x324;
const SRC_SCALE_CTRL: usize = 0x328;
const SRC_XSCALE: usize = 0x32C;
const SRC_YSCALE: usize = 0x330;
const DST_SELECT: usize = 0x400;
const DST_BASE_ADDR: usize = 0x404;
const DST_STRIDE: usize = 0x408;
const DST_COLOR_MODE: usize = 0x40C;
const DST_LEFT_TOP: usize = 0x410;
const DST_RIGHT_BOTTOM: usize = 0x414;
const DST_A8_RGB_EXT: usize = 0x41C;
const MSK_REPEAT_MODE: usize = 0x534;
const CW_LT: usize = 0x600;
const CW_RB: usize = 0x604;
const ALPHA: usize = 0x618;
const FG_COLOR: usize = 0x700;
const SF_COLOR: usize = 0x70C;

/// The register blocks `fimg2d4x_dump_regs` prints: (first, past the last).
pub const DUMP_RANGES: [(usize, usize); 8] = [
    (0x000, 0x030),
    (0x080, 0x0A0),
    (0x100, 0x110),
    (0x200, 0x210),
    (0x300, 0x340),
    (0x400, 0x420),
    (0x500, 0x550),
    (0x600, 0x710),
];

const SFR_CLEAR: u32 = 1 << 1;
const RESET: u32 = 1 << 0;
const BLIT_INT: u32 = 1 << 0;
/// `FIMG2D_ACF_INT_ENABLE`, `_ACMD_INT_FLAG`: every command list done.
const ALL_LISTS_INT: u32 = 1 << 3;
/// `G2D_DMA_START`.
const DMA_START: u32 = 1 << 0;
const START_BITBLT: u32 = 1 << 0;

const CMD_SOLID_FILL: u32 = 1 << 28;
/// `FIMG2D_PREMULT_ALL`: source, pattern and destination read premultiplied by their alpha,
/// the result divided by it again on the way out.
const CMD_PREMULT_ALL: u32 = 0xF << 24;
const CMD_ALPHA_BLEND: u32 = 1 << 20;
const CMD_ENABLE_CW: u32 = 1 << 8;
const CMD_DITHER: u32 = 1 << 3;

const BLEND_DARKEN: u32 = 1 << 21;
const BLEND_LIGHTEN: u32 = 1 << 20;
const BLEND_INV_DST: u32 = 1 << 18;
const BLEND_INV_SRC: u32 = 1 << 16;
/// `ALPHA_PERPIXEL` (0) or `ALPHA_PERPIXEL_MUL_GLOBAL` (2), in the four alpha mode fields.
const BLEND_ALPHA_SHIFTS: [u32; 4] = [4, 6, 12, 14];
const ALPHA_PERPIXEL_MUL_GLOBAL: u32 = 2;

const IMAGE_MEMORY: u32 = 0;
const IMAGE_FGCOLOR: u32 = 1;

const SRC_ROTATE_90: u32 = 1 << 0;
const MSK_ROTATE_90: u32 = 1 << 8;
const DST_X_NEGATIVE: u32 = 1 << 0;
const DST_Y_NEGATIVE: u32 = 1 << 1;

/// `FIMG2D_SRC_REPEAT_REFLECT`, which `fimg2d4x_init` sets for the source and the mask.
const REPEAT_REFLECT: u32 = 2;
/// `PREMULT_ROUND_1` (`((A + 1) * B) >> 8`) in bits 5:4 and `BLEND_ROUND_0` (the same) in
/// 1:0, as the kernel sets them.
const ROUND_KERNEL: u32 = 1 << 4;

/// The largest coordinate a rectangle register takes (`FIMG2D_COORD_MAX_WIDTH`).
pub const MAX_COORD: u32 = 8000;

/// How long a blit may take before [`Error::Timeout`]: a full-screen bilinear scale takes a
/// few milliseconds.
const TIMEOUT_US: u64 = 500_000;

/// Why a blit was not done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A rectangle is empty, past [`MAX_COORD`], or outside its surface.
    Rect,
    /// The engine did not finish: `FIFO_STAT` then (for a [`Batch`], `DMA_STATUS`: lists done
    /// in bits 24:17, blits in 16:1). It was reset.
    Timeout(u32),
    /// The [`Batch`] has no room left for it.
    Full,
}

/// Pixel formats (`FIMG2D_COLOR_FORMAT_*`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// 32 bits, the top byte ignored on reading, written 0xFF.
    Xrgb8888 = 0,
    /// 32 bits with alpha.
    Argb8888 = 1,
    /// 16 bits; widened by repeating the top bits (measured).
    Rgb565 = 2,
    /// 16 bits, 5 a channel, the top bit ignored.
    Xrgb1555 = 3,
    /// 16 bits, 5 a channel, 1 of alpha.
    Argb1555 = 4,
    /// 16 bits, 4 a channel, the top 4 ignored.
    Xrgb4444 = 5,
    /// 16 bits, 4 a channel with alpha.
    Argb4444 = 6,
    /// 24 bits.
    PackedRgb888 = 7,
    /// Alpha only, 8 bits.
    A8 = 11,
    /// Luminance, 8 bits.
    L8 = 12,
}

impl Format {
    /// Bytes a pixel.
    pub const fn bytes(self) -> u32 {
        match self {
            Format::Xrgb8888 | Format::Argb8888 => 4,
            Format::PackedRgb888 => 3,
            Format::A8 | Format::L8 => 1,
            _ => 2,
        }
    }

    /// Whether the format has an alpha channel of its own (else it reads as opaque).
    pub const fn has_alpha(self) -> bool {
        matches!(self, Format::Argb8888 | Format::Argb1555 | Format::Argb4444 | Format::A8)
    }
}

/// The order of the channels in a pixel (`FIMG2D_RGB_ORDER_*`), from the most significant
/// bits down: `AxRgb` is `0xAARRGGBB` for 8888, this crate's framebuffer format.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Order {
    /// Alpha (or unused) on top, then red, green, blue.
    AxRgb = 0,
    /// Red on top, alpha at the bottom.
    RgbAx = 1,
    /// Alpha on top, then blue, green, red.
    AxBgr = 2,
    /// Blue on top, alpha at the bottom.
    BgrAx = 3,
}

/// An image in DRAM the engine reads or writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Surface {
    /// Physical (here also the CPU's) address of the top-left pixel.
    pub base: usize,
    /// Pixels a line.
    pub width: u32,
    /// Lines.
    pub height: u32,
    /// Bytes from one line to the next.
    pub stride: u32,
    /// The pixels' format.
    pub format: Format,
    /// The order of their channels.
    pub order: Order,
}

impl Surface {
    /// A surface of `width × height` pixels of `format`, lines one after the other.
    pub const fn new(base: usize, width: u32, height: u32, format: Format) -> Self {
        Surface { base, width, height, stride: width * format.bytes(), format, order: Order::AxRgb }
    }

    /// The whole surface.
    pub const fn rect(&self) -> Rect {
        Rect::new(0, 0, self.width, self.height)
    }

    /// The bytes holding lines `y` to `y + height`.
    fn lines(&self, y: u32, height: u32) -> (usize, usize) {
        (self.base + y as usize * self.stride as usize, height as usize * self.stride as usize)
    }

    fn color_mode(&self) -> u32 {
        ((self.order as u32) << 4) | self.format as u32
    }
}

/// A rectangle in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rect {
    /// Left column.
    pub x: u32,
    /// Top line.
    pub y: u32,
    /// Columns.
    pub width: u32,
    /// Lines.
    pub height: u32,
}

impl Rect {
    /// A rectangle of `width × height` with its top left at `(x, y)`.
    pub const fn new(x: u32, y: u32, width: u32, height: u32) -> Self {
        Rect { x, y, width, height }
    }

    /// The `LEFT_TOP` and `RIGHT_BOTTOM` words: the right and bottom edges are exclusive
    /// (`rect_w` is `x2 - x1` in `fimg2d_helper.h`).
    fn corners(&self) -> (u32, u32) {
        (coord(self.x, self.y), coord(self.x + self.width, self.y + self.height))
    }

    fn fits(&self, surface: &Surface) -> bool {
        self.width > 0
            && self.height > 0
            && self.x.checked_add(self.width).is_some_and(|x| x <= surface.width.min(MAX_COORD))
            && self.y.checked_add(self.height).is_some_and(|y| y <= surface.height.min(MAX_COORD))
    }
}

/// `FIMG2D_OFFSET(x, y)`.
const fn coord(x: u32, y: u32) -> u32 {
    ((y & 0x1FFF) << 16) | (x & 0x1FFF)
}

/// The Porter-Duff and blend operations of `fimg2d4x_hw.c`'s coefficient table, on
/// premultiplied colours: `S` the source, `D` the destination, `a` alpha.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// `S`: a copy (with format conversion, scaling, rotation).
    Src,
    /// `S + (1 - Sa) D`.
    SrcOver,
    /// `(1 - Da) S + D`.
    DstOver,
    /// `Da S`.
    SrcIn,
    /// `Sa D`.
    DstIn,
    /// `(1 - Da) S`.
    SrcOut,
    /// `(1 - Sa) D`.
    DstOut,
    /// `Da S + (1 - Sa) D`.
    SrcAtop,
    /// `(1 - Da) S + Sa D`.
    DstAtop,
    /// `(1 - Da) S + (1 - Sa) D`.
    Xor,
    /// `S + D`, saturated.
    Add,
    /// `S D`.
    Multiply,
    /// `S + (1 - S) D`.
    Screen,
    /// The darker of `S + (1 - Sa) D` and `(1 - Da) S + D`.
    Darken,
    /// The lighter of the two.
    Lighten,
}

/// `enum fimg2d_coeff`.
#[derive(Clone, Copy)]
enum Coeff {
    One = 0,
    Zero = 1,
    Sa = 2,
    Sc = 3,
    Da = 4,
    Dc = 5,
    Ga = 6,
}

impl Op {
    /// `coeff_table` (`ga_coeff_table` with a global alpha: `One` becomes `Ga` for the source
    /// of `Src`, `SrcOver` and `Add`): (source inverted, source, destination inverted,
    /// destination). `None` for darken and lighten, which have bits of their own.
    fn coefficients(self, global: bool) -> Option<(bool, Coeff, bool, Coeff)> {
        use Coeff::*;
        let one = if global { Ga } else { One };
        Some(match self {
            Op::Src => (false, one, false, Zero),
            Op::SrcOver => (false, one, true, Sa),
            Op::DstOver => (true, Da, false, One),
            Op::SrcIn => (false, Da, false, Zero),
            Op::DstIn => (false, Zero, false, Sa),
            Op::SrcOut => (true, Da, false, Zero),
            Op::DstOut => (false, Zero, true, Sa),
            Op::SrcAtop => (false, Da, true, Sa),
            Op::DstAtop => (true, Da, false, Sa),
            Op::Xor => (true, Da, true, Sa),
            Op::Add => (false, one, false, One),
            Op::Multiply => (false, Dc, false, Zero),
            Op::Screen => (false, One, true, Sc),
            Op::Darken | Op::Lighten => return None,
        })
    }

    /// Whether the result depends on the destination (else the engine does not read it).
    fn reads_destination(self) -> bool {
        self != Op::Src
    }
}

/// Turns and flips of the source on its way to the destination (`enum rotation`), clockwise.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rotation {
    /// As it is.
    None,
    /// A quarter turn clockwise: the source's left column becomes the top line.
    Rot90,
    /// Half a turn.
    Rot180,
    /// Three quarters clockwise: the source's top line becomes the left column.
    Rot270,
    /// Mirrored left to right (the kernel's `YFLIP`, about the vertical axis).
    FlipX,
    /// Upside down (the kernel's `XFLIP`).
    FlipY,
}

impl Rotation {
    /// Whether width and height trade places.
    pub const fn swaps(self) -> bool {
        matches!(self, Rotation::Rot90 | Rotation::Rot270)
    }
}

/// How a scaled source is sampled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scaling {
    /// The source pixel under the destination pixel's centre (measured).
    Nearest,
    /// The four source pixels around it, weighted.
    Bilinear,
}

/// One blit: what is done to the source on its way to the destination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Blit {
    /// What is computed from the source and the destination.
    pub op: Op,
    /// Multiplies the source (colour and alpha); 255 for none.
    pub global_alpha: u8,
    /// Whether the surfaces hold straight (not premultiplied) colours: then the engine
    /// multiplies them by their alpha on reading and divides on writing.
    pub straight: bool,
    /// Used when the source and destination rectangles differ in size.
    pub scaling: Scaling,
    /// How the source is turned.
    pub rotation: Rotation,
    /// Only pixels of the destination inside this are written.
    pub clip: Option<Rect>,
    /// Dithers on writing to a format of fewer bits.
    pub dither: bool,
}

impl Blit {
    /// A plain copy.
    pub const COPY: Blit = Blit {
        op: Op::Src,
        global_alpha: 255,
        straight: false,
        scaling: Scaling::Nearest,
        rotation: Rotation::None,
        clip: None,
        dither: false,
    };

    /// `op` with the rest as [`COPY`](Self::COPY).
    pub const fn op(op: Op) -> Blit {
        Blit { op, ..Blit::COPY }
    }
}

/// `scale_factor_to_fixed16`: `n / d` in 16.16.
fn fixed16(n: u32, d: u32) -> u32 {
    (((n as u64) << 16) / d as u64) as u32
}

/// The clock gate, `CLKGATE_IP_G2D`.
pub fn clock_gate() -> u32 {
    mmio::read(CLKGATE_IP_G2D)
}

/// `CLK_DIV_G2D`.
pub fn clock_divider() -> u32 {
    mmio::read(CLKDIV_G2D)
}

/// Whether the engine's clock is on: its registers answer only then.
pub fn is_clocked() -> bool {
    clock_gate() & GATE_G2D == GATE_G2D
}

/// The System MMU's `MMU_CTRL`, `MMU_STATUS` and `MMU_VERSION`, if its gate is open (else
/// `None`: reading it would not answer).
pub fn sysmmu() -> Option<(u32, u32, u32)> {
    (clock_gate() & GATE_SYSMMU != 0)
        .then(|| (mmio::read(SYSMMU_BASE), mmio::read(SYSMMU_BASE + 8), mmio::read(SYSMMU_BASE + 0x34)))
}

/// Reads one of the engine's registers (an offset from [`BASE`]).
///
/// # Panics
///
/// If the clock is off ([`is_clocked`]).
pub fn read(offset: usize) -> u32 {
    assert!(is_clocked(), "G2D read with its clock gated");
    mmio::read(BASE + offset)
}

/// Blits the interrupt handler saw end.
static DONE: AtomicU32 = AtomicU32::new(0);

/// `fimg2d4x_stop`: if the blit is done, its interrupt off and cleared, the blit counted.
fn on_interrupt(_id: u16) {
    let pending = mmio::read(BASE + INTC_PEND);
    if pending & (BLIT_INT | ALL_LISTS_INT) != 0 {
        mmio::write(BASE + INTEN, 0);
        mmio::write(BASE + INTC_PEND, pending);
        DONE.fetch_add(1, Ordering::Release);
    }
}

/// Times the engine's interrupt was taken.
pub fn interrupts() -> u32 {
    irq::count(IRQ)
}

/// The engine, its clock on.
pub struct G2d {
    mct: Mct,
    engine_us: Cell<u64>,
    /// `ROUND_MODE` after an SFR clear, with the kernel's rounding set: a command list cannot
    /// read it to change its bits.
    round_mode: u32,
}

impl G2d {
    /// Opens the clock gate, resets the engine and registers its interrupt handler
    /// (`irq::init` first; IRQs enabled before the first blit).
    pub fn new() -> Self {
        mmio::modify(CLKGATE_IP_G2D, 0, GATE_G2D);
        mmio::write(BASE + SOFT_RESET, RESET);
        mmio::write(BASE + SOFT_RESET, SFR_CLEAR);
        let round_mode = (mmio::read(BASE + ROUND_MODE) & !0x33) | ROUND_KERNEL;
        let g2d = G2d { mct: Mct::new(), engine_us: Cell::new(0), round_mode };
        g2d.reset();
        irq::register(IRQ, on_interrupt);
        g2d
    }

    fn write(&self, offset: usize, value: u32) {
        mmio::write(BASE + offset, value);
    }

    fn read(&self, offset: usize) -> u32 {
        mmio::read(BASE + offset)
    }

    /// `fimg2d4x_reset`: the engine stopped, its registers to their reset values.
    pub fn reset(&self) {
        self.write(SOFT_RESET, RESET);
        self.write(INTEN, 0);
        self.write(INTC_PEND, BLIT_INT);
    }

    /// Fills `rect` of `dst` with `color`, in `dst`'s own format and order (`0xAARRGGBB` for
    /// 8888 `AxRgb`): the engine's solid fill command (`fimg2d4x_set_color_fill`).
    pub fn fill(&self, dst: &Surface, rect: Rect, color: u32) -> Result<(), Error> {
        let lines = configure_fill(&mut Direct, dst, rect, color)?;
        self.run(lines)
    }

    /// Blits `src_rect` of `src` to `dst_rect` of `dst`: scaled if their sizes differ (after
    /// the rotation), as `blit` says. `src` may be `None`: the source is then a solid `color`
    /// (`0xAARRGGBB`, premultiplied).
    pub fn blit(
        &self,
        src: Option<(&Surface, Rect)>,
        color: u32,
        dst: &Surface,
        dst_rect: Rect,
        blit: &Blit,
    ) -> Result<(), Error> {
        let lines = configure_blit(&mut Direct, self.round_mode, src, color, dst, dst_rect, blit)?;
        self.run(lines)
    }

    /// An empty batch of command lists in `words` 32-bit words of DRAM at `base` (64-byte
    /// aligned, used for nothing else while the batch lives); [`LIST_WORDS`] a fill or blit.
    ///
    /// # Panics
    ///
    /// If `base` is not 64-byte aligned or `words` holds no list.
    pub fn batch(&self, base: usize, words: usize) -> Batch {
        assert!(base.is_multiple_of(64) && words >= LIST_WORDS, "batch at {:#x}, {} words", base, words);
        Batch {
            base,
            lists: words / LIST_WORDS,
            len: 0,
            round_mode: self.round_mode,
            ranges: [Range::EMPTY; MAX_RANGES],
            used: 0,
            last_pairs: 0,
        }
    }

    /// Runs the batch's lists and empties it: a start and an interrupt every [`RUN_LISTS`]
    /// lists. Nothing is done for an empty batch.
    pub fn run_batch(&self, batch: &mut Batch) -> Result<(), Error> {
        if batch.len == 0 {
            return Ok(());
        }
        // The chain cut after every `RUN_LISTS` lists.
        for end in (RUN_LISTS..batch.len).step_by(RUN_LISTS) {
            batch.word(end - 1, 1 + 2 * batch.read_word(end - 1, 0) as usize, 0);
        }
        let caches = mmu::is_enabled();
        if caches {
            mmu::clean_dcache_range(batch.base, batch.len * LIST_WORDS * 4);
            batch.maintain(false);
        }
        let mut engine_us = 0;
        let mut result = Ok(());
        for first in (0..batch.len).step_by(RUN_LISTS) {
            let before = DONE.load(Ordering::Acquire);
            self.write(INTC_PEND, BLIT_INT | ALL_LISTS_INT);
            self.write(INTEN, ALL_LISTS_INT);
            self.write(DMA_HOLD_CMD, 0);
            self.write(DMA_SFR_BASE_ADDR, (batch.base + first * LIST_WORDS * 4) as u32);
            let begin = self.mct.micros();
            self.write(DMA_COMMAND, DMA_START);
            result = self.wait(before, DMA_STATUS);
            engine_us += self.mct.micros() - begin;
            if result.is_err() {
                break;
            }
        }
        self.engine_us.set(engine_us);
        if caches {
            batch.maintain(true);
        }
        batch.clear();
        result
    }

    /// `DMA_STATUS`: lists done in bits 24:17, blits in 16:1, bit 0 all done.
    pub fn dma_status(&self) -> u32 {
        self.read(DMA_STATUS)
    }

    /// Caches, `fimg2d4x_run`, the wait, caches again.
    fn run(&self, lines: Lines) -> Result<(), Error> {
        let destination = lines.destination;
        let caches = mmu::is_enabled();
        if caches {
            if let Some((start, len)) = lines.source {
                mmu::clean_dcache_range(start, len);
            }
            mmu::flush_dcache_range(destination.0, destination.1);
        }
        let before = DONE.load(Ordering::Acquire);
        self.write(INTC_PEND, BLIT_INT);
        self.write(INTEN, BLIT_INT);
        let begin = self.mct.micros();
        self.write(BITBLT_START, START_BITBLT);
        let result = self.wait(before, FIFO_STAT);
        self.engine_us.set(self.mct.micros() - begin);
        if caches {
            // Lines the CPU may have fetched (speculatively) while the engine wrote.
            mmu::flush_dcache_range(destination.0, destination.1);
        }
        result
    }

    /// Microseconds the engine took for the last fill, blit or batch, from its start to its end
    /// (without the cache maintenance around it).
    pub fn engine_us(&self) -> u64 {
        self.engine_us.get()
    }

    /// Asleep until the handler has counted a blit past `before`, or [`TIMEOUT_US`].
    fn wait(&self, before: u32, status: usize) -> Result<(), Error> {
        let begin = self.mct.micros();
        loop {
            // IRQs masked between the look and the `wfi`, so that the interrupt in between is
            // not taken before the sleep (it stays pending and ends the `wfi` at once).
            let done = irq::without(|| {
                if DONE.load(Ordering::Acquire) != before {
                    return true;
                }
                irq::wait();
                false
            });
            if done {
                return Ok(());
            }
            if self.mct.micros() - begin > TIMEOUT_US {
                let status = self.read(status);
                self.reset();
                return Err(Error::Timeout(status));
            }
        }
    }
}

impl Default for G2d {
    fn default() -> Self {
        Self::new()
    }
}

/// Where register values go: the engine's registers, or a command list.
trait Registers {
    fn set(&mut self, offset: usize, value: u32);
}

/// Straight to the registers.
struct Direct;

impl Registers for Direct {
    fn set(&mut self, offset: usize, value: u32) {
        mmio::write(BASE + offset, value);
    }
}

/// The lines of DRAM a blit reads and writes: (start, bytes).
#[derive(Clone, Copy)]
struct Lines {
    source: Option<(usize, usize)>,
    destination: (usize, usize),
}

/// `fimg2d4x_init`, before every blit: the registers cleared, blending's WinCE option off,
/// sources repeated by reflection outside their rectangle. The SFR clear is followed by a
/// harmless write, as `exynos_drm_g2d.c` does: in a command list the engine drops the command
/// after it.
fn init(r: &mut impl Registers) {
    r.set(SOFT_RESET, SFR_CLEAR);
    r.set(SRC_BASE_ADDR, 0);
    r.set(BLEND_FUNCTION, 0);
    r.set(SRC_REPEAT_MODE, REPEAT_REFLECT);
    r.set(MSK_REPEAT_MODE, REPEAT_REFLECT);
}

fn set_destination(r: &mut impl Registers, dst: &Surface, rect: &Rect) {
    r.set(DST_BASE_ADDR, dst.base as u32);
    r.set(DST_STRIDE, dst.stride & 0xFFFF);
    r.set(DST_COLOR_MODE, dst.color_mode());
    if dst.format == Format::A8 {
        r.set(DST_A8_RGB_EXT, 0);
    }
    let (lt, rb) = rect.corners();
    r.set(DST_LEFT_TOP, lt);
    r.set(DST_RIGHT_BOTTOM, rb);
}

fn configure_fill(r: &mut impl Registers, dst: &Surface, rect: Rect, color: u32) -> Result<Lines, Error> {
    if !rect.fits(dst) {
        return Err(Error::Rect);
    }
    init(r);
    r.set(BITBLT_COMMAND, CMD_SOLID_FILL);
    r.set(SF_COLOR, color);
    r.set(SRC_SELECT, IMAGE_FGCOLOR);
    r.set(DST_SELECT, IMAGE_FGCOLOR);
    set_destination(r, dst, &rect);
    Ok(Lines { source: None, destination: dst.lines(rect.y, rect.height) })
}

/// `fimg2d4x_configure`, the default case of its switch: every blit through the blender, the
/// coefficients from the table.
fn configure_blit(
    r: &mut impl Registers,
    round_mode: u32,
    src: Option<(&Surface, Rect)>,
    color: u32,
    dst: &Surface,
    dst_rect: Rect,
    blit: &Blit,
) -> Result<Lines, Error> {
    if !dst_rect.fits(dst) {
        return Err(Error::Rect);
    }
    if let Some((s, rect)) = src
        && !rect.fits(s)
    {
        return Err(Error::Rect);
    }
    if let Some(clip) = blit.clip
        && !clip.fits(dst)
    {
        return Err(Error::Rect);
    }

    init(r);
    let mut command = CMD_ALPHA_BLEND;
    r.set(ALPHA, blit.global_alpha as u32 * 0x0101_0101);
    let mut function = 0;
    match blit.op {
        Op::Darken => function |= BLEND_DARKEN,
        Op::Lighten => function |= BLEND_LIGHTEN,
        op => {
            let global = blit.global_alpha < 255;
            let (si, sc, di, dc) = op.coefficients(global).expect("darken and lighten above");
            function |= sc as u32 | (dc as u32) << 8;
            if si {
                function |= BLEND_INV_SRC;
            }
            if di {
                function |= BLEND_INV_DST;
            }
            if global {
                for shift in BLEND_ALPHA_SHIFTS {
                    function |= ALPHA_PERPIXEL_MUL_GLOBAL << shift;
                }
            }
        }
    }
    r.set(BLEND_FUNCTION, function);
    r.set(ROUND_MODE, round_mode);
    if blit.straight {
        command |= CMD_PREMULT_ALL;
    }
    if blit.dither {
        command |= CMD_DITHER;
    }
    if let Some(clip) = blit.clip {
        command |= CMD_ENABLE_CW;
        let (lt, rb) = clip.corners();
        r.set(CW_LT, lt);
        r.set(CW_RB, rb);
    }
    r.set(BITBLT_COMMAND, command);

    let mut source = None;
    match src {
        Some((s, rect)) => {
            r.set(SRC_SELECT, IMAGE_MEMORY);
            r.set(SRC_BASE_ADDR, s.base as u32);
            r.set(SRC_STRIDE, s.stride & 0xFFFF);
            r.set(SRC_COLOR_MODE, s.color_mode());
            if s.format == Format::A8 {
                r.set(SRC_A8_RGB_EXT, 0);
            }
            let (lt, rb) = rect.corners();
            r.set(SRC_LEFT_TOP, lt);
            r.set(SRC_RIGHT_BOTTOM, rb);
            let (w, h) = if blit.rotation.swaps() {
                (dst_rect.height, dst_rect.width)
            } else {
                (dst_rect.width, dst_rect.height)
            };
            let (x, y) = (fixed16(rect.width, w), fixed16(rect.height, h));
            if x != 0x1_0000 || y != 0x1_0000 {
                r.set(SRC_XSCALE, x);
                r.set(SRC_YSCALE, y);
                r.set(SRC_SCALE_CTRL, if blit.scaling == Scaling::Nearest { 1 } else { 2 });
            }
            source = Some(s.lines(rect.y, rect.height));
        }
        None => {
            r.set(SRC_SELECT, IMAGE_FGCOLOR);
            r.set(FG_COLOR, color);
        }
    }
    // `if (op == BLIT_OP_SRC) dstsel = IMG_FGCOLOR`: a copy does not read the destination.
    r.set(DST_SELECT, if blit.op.reads_destination() { IMAGE_MEMORY } else { IMAGE_FGCOLOR });
    set_destination(r, dst, &dst_rect);
    set_rotation(r, blit.rotation);
    Ok(Lines { source, destination: dst.lines(dst_rect.y, dst_rect.height) })
}

/// `fimg2d4x_set_rotation`.
fn set_rotation(r: &mut impl Registers, rotation: Rotation) {
    let (negative_x, negative_y, rot90) = match rotation {
        Rotation::None => (false, false, false),
        Rotation::Rot90 => (true, true, true),
        Rotation::Rot180 => (true, true, false),
        Rotation::Rot270 => (false, false, true),
        Rotation::FlipX => (true, false, false),
        Rotation::FlipY => (false, true, false),
    };
    let mut direct = 0;
    if negative_x {
        direct |= DST_X_NEGATIVE;
    }
    if negative_y {
        direct |= DST_Y_NEGATIVE;
    }
    if direct != 0 {
        r.set(DST_PAT_DIRECT, direct);
    }
    if rot90 {
        r.set(ROTATE, SRC_ROTATE_90 | MSK_ROTATE_90);
    }
}

/// Words of a command list's room: `G2D_CMDLIST_SIZE`, 1 KiB. The count, up to 127 pairs,
/// the link after them.
pub const LIST_WORDS: usize = 256;
/// Lists the engine runs from one start: its count of lists done is 8 bits, and measured, a
/// chain of 1000 stops after 256 (`DMA_STATUS` 0x201: 256 blits, 0 lists).
pub const RUN_LISTS: usize = 256;
/// Pairs a list holds.
const LIST_PAIRS: usize = (LIST_WORDS - 2) / 2;
/// Separate stretches of DRAM a batch keeps for its cache maintenance.
const MAX_RANGES: usize = 16;

/// Lines of one surface a batch reads or writes.
#[derive(Clone, Copy)]
struct Range {
    start: usize,
    end: usize,
    written: bool,
}

impl Range {
    const EMPTY: Range = Range { start: 0, end: 0, written: false };
}

/// Fills and blits recorded as command lists, run by [`G2d::run_batch`]; made by
/// [`G2d::batch`]. The engine runs them in order: a later blit may read what an earlier one
/// wrote.
pub struct Batch {
    base: usize,
    /// Lists the memory holds.
    lists: usize,
    /// Lists recorded.
    len: usize,
    round_mode: u32,
    /// The DRAM the recorded blits touch, merged where they overlap or meet.
    ranges: [Range; MAX_RANGES],
    used: usize,
    /// Pairs in the last list recorded: its link follows them.
    last_pairs: usize,
}

/// One list being written.
struct List<'a> {
    batch: &'a Batch,
    index: usize,
    pairs: usize,
    overflow: bool,
}

impl Registers for List<'_> {
    fn set(&mut self, offset: usize, value: u32) {
        if self.pairs == LIST_PAIRS {
            self.overflow = true;
            return;
        }
        self.batch.word(self.index, 1 + 2 * self.pairs, offset as u32);
        self.batch.word(self.index, 2 + 2 * self.pairs, value);
        self.pairs += 1;
    }
}

impl Batch {
    /// Fills and blits recorded.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether nothing is recorded.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// How many fills and blits it can hold.
    pub fn capacity(&self) -> usize {
        self.lists
    }

    /// Forgets what was recorded.
    pub fn clear(&mut self) {
        self.len = 0;
        self.used = 0;
    }

    fn read_word(&self, list: usize, index: usize) -> u32 {
        let address = self.base + (list * LIST_WORDS + index) * 4;
        // SAFETY: as in `word`.
        unsafe { (address as *const u32).read_volatile() }
    }

    fn word(&self, list: usize, index: usize, value: u32) {
        let address = self.base + (list * LIST_WORDS + index) * 4;
        // SAFETY: inside the memory given to `G2d::batch` (`list` is below `lists`), which the
        // caller keeps for the batch.
        unsafe { (address as *mut u32).write_volatile(value) };
    }

    /// Records [`G2d::fill`].
    pub fn fill(&mut self, dst: &Surface, rect: Rect, color: u32) -> Result<(), Error> {
        self.record(|r| configure_fill(r, dst, rect, color))
    }

    /// Records [`G2d::blit`].
    pub fn blit(
        &mut self,
        src: Option<(&Surface, Rect)>,
        color: u32,
        dst: &Surface,
        dst_rect: Rect,
        blit: &Blit,
    ) -> Result<(), Error> {
        let round_mode = self.round_mode;
        self.record(|r| configure_blit(r, round_mode, src, color, dst, dst_rect, blit))
    }

    fn record(&mut self, configure: impl FnOnce(&mut List) -> Result<Lines, Error>) -> Result<(), Error> {
        if self.len == self.lists {
            return Err(Error::Full);
        }
        let mut list = List { batch: self, index: self.len, pairs: 0, overflow: false };
        let lines = configure(&mut list)?;
        // `exynos_drm_g2d.c`: one interrupt when every list is done.
        list.set(INTEN, ALL_LISTS_INT);
        list.set(BITBLT_START, START_BITBLT);
        let (index, pairs, overflow) = (list.index, list.pairs, list.overflow);
        if overflow {
            return Err(Error::Full);
        }
        let saved = (self.ranges, self.used);
        let added = lines.source.is_none_or(|s| self.add_range(s, false)) && self.add_range(lines.destination, true);
        if !added {
            (self.ranges, self.used) = saved;
            return Err(Error::Full);
        }
        self.word(index, 0, pairs as u32);
        if index > 0 {
            // The list before links to this one.
            self.word(index - 1, 1 + 2 * self.last_pairs, (self.base + index * LIST_WORDS * 4) as u32);
        }
        // `cmdlist->data[cmdlist->last] = 0`: the end, until a list follows.
        self.word(index, 1 + 2 * pairs, 0);
        self.last_pairs = pairs;
        self.len += 1;
        Ok(())
    }

    fn add_range(&mut self, (start, len): (usize, usize), written: bool) -> bool {
        let end = start + len;
        for range in &mut self.ranges[..self.used] {
            if start <= range.end && end >= range.start {
                range.start = range.start.min(start);
                range.end = range.end.max(end);
                range.written |= written;
                return true;
            }
        }
        if self.used == MAX_RANGES {
            return false;
        }
        self.ranges[self.used] = Range { start, end, written };
        self.used += 1;
        true
    }

    /// Before the run (`after` false): what the engine reads cleaned out of the caches, what it
    /// writes flushed. After: what it wrote flushed again (lines the CPU fetched meanwhile).
    fn maintain(&self, after: bool) {
        for range in &self.ranges[..self.used] {
            let len = range.end - range.start;
            if range.written {
                mmu::flush_dcache_range(range.start, len);
            } else if !after {
                mmu::clean_dcache_range(range.start, len);
            }
        }
    }
}
