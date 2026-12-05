//! A joined [`Bcm4335`] as an `embassy-net` device, served by an async task that sleeps until the
//! chip's host wake line pulses: the 4412 crate's `embassy::wifi`, the line's edge latched in its
//! pending bit and its interrupt waking the task.
//!
//! [`new`] takes the chip, joined to its network ([`Bcm4335::connect`]) with its host wake line on
//! ([`Bcm4335::enable_host_wake`]), and the handshake state that joined it. It returns the
//! [`Device`] for `embassy_net::new` and the [`Runner`], whose [`run`](Runner::run) is the only
//! thing that touches the chip from then on. It moves frames between the chip and the stack's
//! channels, and answers the access point's key handshakes as they come.
//!
//! # When the chip is read
//!
//! Each read that finds nothing still costs a read of the chip's interrupt status over SDIO, so
//! the runner reads only when there may be something:
//!
//! - after a rising edge on [`HOST_WAKE`](bcm4335::HOST_WAKE), which the pin's wake-up interrupt
//!   latches in its pending bit: the firmware pulses the line, shorter than a look at its level
//!   can catch. While the runner waits the interrupt is unmasked; it comes on SPI 32, which
//!   EINT16-31 share (the keys, the touch screen's line), through a handler of its own beside
//!   theirs ([`irq::register_shared`]), which masks it and wakes the runner. Out of a wait it
//!   stays masked, the edge only latched;
//! - while frames the chip announced are not all read, or an event was kept;
//! - every [`BACKSTOP`] regardless: what such a read finds counts as missed by the line;
//! - every [`ROOM_POLL`] while the stack has a frame to send and the firmware no room for it: the
//!   room grows only as frames are read.
//!
//! Between those it awaits the edge, a frame from the stack, room in the stack's receive queue,
//! or the next deadline, and the core sleeps.
//!
//! # Sharing the core
//!
//! Reads and writes of the chip are polled. So that the other tasks on the core wait no longer
//! than about [`SLICE`], the runner returns to the executor once a slice has passed, and goes on
//! where it stopped when it is polled again.
//!
//! # Changing networks
//!
//! [`port`] makes the device without a joined chip: its link stays down until
//! [`Port::serve`] serves a chip joined to some network, and goes down again when that returns,
//! when the connection fails or when the caller stops it (to scan, or to leave for another
//! network). The stack, its sockets and its address configuration outlive the networks.
//!
//! # Cores
//!
//! The channels between the runner and the stack are not shared across cores: run the runner and
//! `embassy_net`'s runner on the same executor, on any core. The edge's interrupt goes where SPI
//! 32 is routed (the core that enabled it first, as a rule core 0), and the wake-up reaches the
//! runner's core by `sev`.

use core::cell::Cell;
use core::future::{pending, poll_fn};
use core::task::Poll;

use embassy_futures::select::{Either, select, select4};
use embassy_net_driver_channel as ch;
use embassy_net_driver_channel::driver::{HardwareAddress, LinkState};
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration, Instant, Timer};

use crate::drivers::bcm4335::{self, Activity, Bcm4335, Error};
use crate::drivers::eint::{Eint, Trigger};
use crate::drivers::gpio::Pull;
use crate::irq;
use crate::wpa::Supplicant;

/// Bytes of the longest Ethernet frame on a network with the usual packet size, 1500 bytes.
pub const MTU: usize = 1514;
/// The longest the chip goes unread: see [When the chip is read](self#when-the-chip-is-read).
pub const BACKSTOP: Duration = Duration::from_millis(50);
/// How often the chip is read while a frame waits for room in the firmware.
pub const ROOM_POLL: Duration = Duration::from_micros(200);

/// How long the runner reads and writes before it lets the other tasks run: see
/// [Sharing the core](self#sharing-the-core). A frame takes about 170 us to read, 115 us to write.
pub const SLICE: Duration = Duration::from_micros(500);

/// The channels' storage: `RX` frames from the chip to the stack, `TX` the other way.
pub type State<const RX: usize, const TX: usize> = ch::State<MTU, RX, TX>;
/// The device `embassy_net::new` takes.
pub type Device<'d> = ch::Device<'d, MTU>;

/// What the runner has done since it started. Times are in microseconds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    /// Frames passed to the stack.
    pub frames_in: u32,
    /// Frames sent for the stack.
    pub frames_out: u32,
    /// Frames of the chip's own: events and the handshake.
    pub chip_frames: u32,
    /// Reads that found nothing: one ends each run of frames.
    pub empty_reads: u32,
    /// Edges on the host wake line taken.
    pub edges: u32,
    /// Reads after [`BACKSTOP`] without an edge.
    pub backstops: u32,
    /// Of those, the ones that found something: what the line missed.
    pub missed: u32,
    /// Reads while a frame waited for room in the firmware.
    pub room_polls: u32,
    /// Times the stack's receive queue was full before the chip was read empty.
    pub rx_full: u32,
    /// Time in reads of the chip.
    pub read_us: u64,
    /// Time in writes to it.
    pub write_us: u64,
}

impl Stats {
    const ZERO: Self = Self {
        frames_in: 0,
        frames_out: 0,
        chip_frames: 0,
        empty_reads: 0,
        edges: 0,
        backstops: 0,
        missed: 0,
        room_polls: 0,
        rx_full: 0,
        read_us: 0,
        write_us: 0,
    };
}

static STATS: CriticalSectionMutex<Cell<Stats>> = CriticalSectionMutex::new(Cell::new(Stats::ZERO));

/// What the runner has done so far, from any task or core.
pub fn stats() -> Stats {
    STATS.lock(Cell::get)
}

/// Serves the chip for the stack: see the [module documentation](self).
pub struct Runner<'d> {
    chip: Bcm4335,
    supplicant: Supplicant,
    report: fn(Activity),
    wake: Wake,
    channel: ch::Runner<'d, MTU>,
}

/// The host wake line's interrupt.
const HOST_WAKE: Eint = Eint::of(bcm4335::HOST_WAKE);
/// The runner waiting for an edge.
static WAKER: AtomicWaker = AtomicWaker::new();
/// Interrupts taken for the line.
static INTERRUPTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// The host wake line's interrupts taken so far.
pub fn interrupts() -> u32 {
    INTERRUPTS.load(core::sync::atomic::Ordering::Relaxed)
}

/// SPI 32's handler for the host wake line: an edge while the runner waits (the line unmasked)
/// masks it, so that it stops interrupting, and wakes the runner. The other lines on the SPI
/// are their handlers'.
fn on_interrupt(_id: u16) {
    if HOST_WAKE.is_masked() || !HOST_WAKE.is_pending() {
        return;
    }
    HOST_WAKE.mask();
    INTERRUPTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    WAKER.wake();
}

/// The host wake line's rising edges, latched in its wake-up interrupt's pending bit; the
/// interrupt unmasked only while the runner waits.
struct Wake(Eint);

impl Wake {
    fn new() -> Self {
        let wake = Wake(HOST_WAKE);
        wake.arm();
        irq::register_shared(HOST_WAKE.gic_irq(), on_interrupt);
        wake
    }

    /// The pin given to its wake-up interrupt, a rising edge, masked, nothing pending.
    fn arm(&self) {
        self.0.configure(Trigger::RisingEdge, Pull::None);
        self.0.clear();
    }

    /// No more interrupts (an edge still latched).
    fn quiet(&self) {
        self.0.mask();
    }

    /// Whether an edge came since the last look; clears it.
    fn take(&self) -> bool {
        let edge = self.0.is_pending();
        if edge {
            self.0.clear();
        }
        edge
    }

    /// Until an edge has come (left pending for [`take`](Self::take)), at once if one has.
    async fn wait_latched(&self) {
        let eint = self.0;
        poll_fn(|cx| {
            // Masked here: by the handler, by an earlier poll, or by `arm`.
            eint.mask();
            if eint.is_pending() {
                return Poll::Ready(());
            }
            // Registered before the unmask, so that the interrupt finds it; an edge latched
            // between the look and the unmask reaches the GIC on the unmask.
            WAKER.register(cx.waker());
            eint.unmask();
            Poll::Pending
        })
        .await;
        // (left unmasked if the runner went on for another reason: the next edge then wakes it
        // once, needlessly, and is masked)
    }
}

/// Makes the chip a device of `embassy-net`, its link up. The chip must be joined and its host
/// wake line on, with the MMU on.
/// `report` hears of what happens to the connection.
pub fn new<'d, const RX: usize, const TX: usize>(
    state: &'d mut State<RX, TX>,
    chip: Bcm4335,
    supplicant: Supplicant,
    report: fn(Activity),
) -> (Device<'d>, Runner<'d>) {
    let wake = Wake::new();
    let (mut channel, device) = ch::new(state, HardwareAddress::Ethernet(supplicant.own()));
    channel.set_link_state(LinkState::Up);
    (device, Runner { chip, supplicant, report, wake, channel })
}

/// Serves a chip for the stack while it is joined to a network, one network after another: see
/// [Changing networks](self#changing-networks).
pub struct Port<'d> {
    wake: Wake,
    channel: ch::Runner<'d, MTU>,
}

/// Why [`Port::serve`] returned.
#[derive(Debug)]
pub enum Served {
    /// The connection failed: the chip is still up, with its radio prepared, and can scan and join
    /// again.
    Lost(Error),
    /// The future it was given finished: the chip is still joined.
    Stopped,
}

/// The device for `embassy_net::new` with the WiFi chip's address `own`, its link down, and the
/// [`Port`] that serves a chip for it, with the MMU on.
pub fn port<'d, const RX: usize, const TX: usize>(state: &'d mut State<RX, TX>, own: [u8; 6]) -> (Device<'d>, Port<'d>) {
    let wake = Wake::new();
    let (mut channel, device) = ch::new(state, HardwareAddress::Ethernet(own));
    channel.set_link_state(LinkState::Down);
    (device, Port { wake, channel })
}

impl Port<'_> {
    /// Serves `chip`, joined to a network by `supplicant`'s handshake ([`Bcm4335::connect`],
    /// its host wake line on), with the link up, until the connection fails or `stop` finishes;
    /// the link is down again when this returns. `report` hears of what happens to the
    /// connection.
    pub async fn serve(
        &mut self,
        chip: &mut Bcm4335,
        supplicant: &mut Supplicant,
        report: fn(Activity),
        stop: impl core::future::Future<Output = ()>,
    ) -> Served {
        let Port { wake, channel } = self;
        // (`bcm4335::power_on` makes the pin a plain input: its interrupt again)
        wake.arm();
        let (state, mut rx, mut tx) = channel.borrow_split();
        state.set_link_state(LinkState::Up);
        let mut link = Link { chip, supplicant, report, stats: STATS.lock(Cell::get) };
        // (`serve` awaits only between whole reads and writes of the chip: stopping it there
        // leaves the chip as it is between two)
        let served = match select(link.serve(wake, &mut rx, &mut tx), stop).await {
            Either::First(error) => Served::Lost(error),
            Either::Second(()) => Served::Stopped,
        };
        wake.quiet();
        state.set_link_state(LinkState::Down);
        served
    }
}

impl Runner<'_> {
    /// Serves the chip until the connection fails, then sets the link down and returns why.
    pub async fn run(self) -> Error {
        self.run_keeping_chip().await.0
    }

    /// As [`run`](Self::run), and gives the chip back: after a lost connection
    /// ([`Error::Disconnected`]) it is still up, with its radio prepared, and can scan and join
    /// again without loading its firmware anew.
    pub async fn run_keeping_chip(self) -> (Error, Bcm4335) {
        let Runner { mut chip, mut supplicant, report, wake, channel } = self;
        let (state, mut rx, mut tx) = channel.split();
        let mut link = Link { chip: &mut chip, supplicant: &mut supplicant, report, stats: Stats::ZERO };
        let error = link.serve(&wake, &mut rx, &mut tx).await;
        wake.quiet();
        state.set_link_state(LinkState::Down);
        (error, chip)
    }
}

/// What [`Runner::run`] works with.
struct Link<'a> {
    chip: &'a mut Bcm4335,
    supplicant: &'a mut Supplicant,
    report: fn(Activity),
    stats: Stats,
}

impl Link<'_> {
    async fn serve(&mut self, wake: &Wake, rx: &mut ch::RxRunner<'_, MTU>, tx: &mut ch::TxRunner<'_, MTU>) -> Error {
        let mut last_read = Instant::now();
        // The last read stopped before the chip had nothing more: for the slice, or for room.
        let mut unfinished = false;
        loop {
            let until = Instant::now() + SLICE;
            if let Err(error) = self.send(tx, until) {
                return error;
            }

            let edge = wake.take();
            self.stats.edges += u32::from(edge);
            let known = self.chip.has_pending() || unfinished;
            let starved = tx.try_tx_buf().is_some() && !self.chip.can_send();
            let backstop = !edge && !known && !starved && last_read.elapsed() >= BACKSTOP;
            if edge || known || starved || backstop {
                if backstop {
                    self.stats.backstops += 1;
                } else if starved && !edge && !known {
                    self.stats.room_polls += 1;
                }
                last_read = Instant::now();
                match self.read(rx, tx, until) {
                    Ok((found, stop)) => {
                        self.stats.missed += u32::from(backstop && found);
                        unfinished = !matches!(stop, Stop::Empty);
                    }
                    Err(error) => return error,
                }
            }
            STATS.lock(|cell| cell.set(self.stats));

            // What can end the wait.
            let can_send = self.chip.can_send();
            let to_send = tx.try_tx_buf().is_some();
            let starved = to_send && !can_send;
            let waiting_in_chip = self.chip.has_pending() || unfinished;
            let deadline = if starved { Instant::now() + ROOM_POLL } else { last_read + BACKSTOP };
            if (waiting_in_chip && rx.try_rx_buf().is_some()) || (to_send && can_send) {
                // Work left, and room for it: let the other tasks run, then go on.
                embassy_futures::yield_now().await;
                continue;
            }
            select4(
                async {
                    if waiting_in_chip {
                        pending::<()>().await;
                    }
                    wake.wait_latched().await;
                },
                async {
                    if !can_send {
                        pending::<()>().await;
                    }
                    tx.tx_buf().await;
                },
                async {
                    if !waiting_in_chip {
                        pending::<()>().await;
                    }
                    rx.rx_buf().await;
                },
                Timer::at(deadline),
            )
            .await;
        }
    }

    /// Sends what the stack has while the firmware has room, until `until`.
    fn send(&mut self, tx: &mut ch::TxRunner<'_, MTU>, until: Instant) -> Result<(), Error> {
        while self.chip.can_send() && Instant::now() < until {
            let Some(frame) = tx.try_tx_buf() else {
                break;
            };
            let begin = Instant::now();
            let sent = self.chip.send_ethernet(frame);
            self.stats.write_us += begin.elapsed().as_micros();
            sent?;
            tx.tx_done();
            self.stats.frames_out += 1;
        }
        Ok(())
    }

    /// Reads until the chip has nothing more, the stack no room for it, or `until` has passed,
    /// sending between frames. Returns whether it found anything, and why it stopped.
    fn read(&mut self, rx: &mut ch::RxRunner<'_, MTU>, tx: &mut ch::TxRunner<'_, MTU>, until: Instant) -> Result<(bool, Stop), Error> {
        let mut found = false;
        loop {
            if found && Instant::now() >= until {
                return Ok((found, Stop::Slice));
            }
            let Some(buffer) = rx.try_rx_buf() else {
                self.stats.rx_full += 1;
                return Ok((found, Stop::Full));
            };
            let before = self.chip.frames_read();
            let begin = Instant::now();
            let polled = self.chip.poll(self.supplicant, buffer, self.report);
            self.stats.read_us += begin.elapsed().as_micros();
            match polled? {
                Some(length) => {
                    rx.rx_done(length);
                    self.stats.frames_in += 1;
                }
                None if self.chip.frames_read() != before => self.stats.chip_frames += 1,
                None => {
                    self.stats.empty_reads += 1;
                    return Ok((found, Stop::Empty));
                }
            }
            found = true;
            self.send(tx, until)?;
        }
    }
}

/// Why [`Link::read`] stopped.
enum Stop {
    /// The chip had nothing more.
    Empty,
    /// The stack's receive queue was full.
    Full,
    /// The slice was over.
    Slice,
}
