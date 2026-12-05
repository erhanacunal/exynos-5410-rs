//! The phone's input as one stream of events, driven by interrupts: the touch screen, the
//! touch keys, the four keys, and bytes typed on the console.
//!
//! ```ignore
//! irq::init();
//! let mut input = Input::start(Config::default());   // powers and sets everything up
//! irq::enable();
//! loop {
//!     let event = input.wait();                        // sleeps in `wfi` until there is one
//!     match event.kind {
//!         EventKind::Touch { slot, phase, x, y } => { /* ... */ }
//!         EventKind::Button { button, pressed } => { /* ... */ }
//!         EventKind::Console(byte) => { /* ... */ }
//!     }
//! }
//! ```
//!
//! The interrupt handlers only clear their source and set a flag; the I2C reads happen in
//! [`Input::poll`] (and so in [`Input::wait`]), in the caller's context. The sources, as
//! measured with `irq_test`:
//!
//! - touch screen: attention, EINT14, level low; masked by the handler, unmasked after the
//!   fingers are read ([`synaptics`]);
//! - touch keys: GPH1(3), grouped interrupt, falling edge ([`touchkey`]);
//! - keys: GPX wake-up interrupts on both edges, the level read when the event is made;
//! - console: UART2's receive interrupt.
//!
//! A caller that sleeps some other way than [`Input::wait`] (an async task) hears that a handler
//! flagged something by [`set_notify`].
//!
//! One [`Input`] at a time: the handlers share module state.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicUsize, Ordering};

use crate::drivers::eint::{Eint, Trigger};
use crate::drivers::gpio::{Pull, keys};
use crate::drivers::mct::Mct;
use crate::drivers::synaptics::{self, F12, Finger, Function, MAX_FINGERS, MAX_FUNCTIONS, Touch};
use crate::drivers::touchkey::{self, TouchKey};
use crate::{console, irq};

/// A key of the phone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    /// Power, on the right side.
    Power,
    /// Volume up, on the left side.
    VolumeUp,
    /// Volume down.
    VolumeDown,
    /// Home, under the screen.
    Home,
    /// Menu touch key, left of home.
    Menu,
    /// Back touch key, right of home.
    Back,
}

/// What a finger did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Touched.
    Down,
    /// Moved while down.
    Move,
    /// Lifted, at its last position.
    Up,
}

/// What happened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventKind {
    /// A finger in touch slot `slot` (0 to [`MAX_FINGERS`] - 1), at pixel `x`, `y`.
    Touch {
        #[allow(missing_docs)]
        slot: u8,
        #[allow(missing_docs)]
        phase: Phase,
        #[allow(missing_docs)]
        x: u16,
        #[allow(missing_docs)]
        y: u16,
    },
    /// A key or touch key pressed or released.
    Button {
        #[allow(missing_docs)]
        button: Button,
        #[allow(missing_docs)]
        pressed: bool,
    },
    /// A byte typed on the console.
    Console(u8),
}

/// An event and when it was read, in microseconds of [`Mct::micros`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    #[allow(missing_docs)]
    pub time_us: u64,
    #[allow(missing_docs)]
    pub kind: EventKind,
}

/// What [`Input::start`] sets up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// The touch screen: powered and scanned.
    pub touch: bool,
    /// The touch keys: powered, LEDs on.
    pub touch_keys: bool,
    /// The four keys.
    pub buttons: bool,
    /// The console's receive interrupt.
    pub console: bool,
}

impl Default for Config {
    /// Everything.
    fn default() -> Self {
        Self { touch: true, touch_keys: true, buttons: true, console: true }
    }
}

/// How a source came up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SourceState {
    /// Not asked for.
    Off,
    /// Running.
    On,
    /// Asked for, but it failed to start: the step that failed.
    Failed(&'static str),
}

/// The state of each source after [`Input::start`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Started {
    #[allow(missing_docs)]
    pub touch: SourceState,
    #[allow(missing_docs)]
    pub touch_keys: SourceState,
    #[allow(missing_docs)]
    pub buttons: SourceState,
    #[allow(missing_docs)]
    pub console: SourceState,
}

/// The keys, each with its line and pull (the board file pulls the volume keys up).
const BUTTONS: [(Button, Eint, Pull); 4] = [
    (Button::VolumeUp, Eint::of(keys::VOLUME_UP), Pull::Up),
    (Button::VolumeDown, Eint::of(keys::VOLUME_DOWN), Pull::Up),
    (Button::Home, Eint::of(keys::HOME), Pull::None),
    (Button::Power, Eint::of(keys::POWER), Pull::None),
];

/// What [`Input::suspend`] turned off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Suspended {
    /// The touch screen.
    pub touch: bool,
    /// The touch keys.
    pub touch_keys: bool,
}

/// Events held at most; more are dropped and counted.
pub const QUEUE: usize = 64;
const RING: usize = 64;

// Shared with the interrupt handlers.
static TAKEN: AtomicBool = AtomicBool::new(false);
static BUTTON_EVENTS: AtomicU32 = AtomicU32::new(0);
static TOUCH_PENDING: AtomicBool = AtomicBool::new(false);
static TOUCH_ON: AtomicBool = AtomicBool::new(false);
static TOUCHKEY_PENDING: AtomicBool = AtomicBool::new(false);
static RX: [AtomicU8; RING] = [const { AtomicU8::new(0) }; RING];
static RX_HEAD: AtomicUsize = AtomicUsize::new(0);
static RX_TAIL: AtomicUsize = AtomicUsize::new(0);
static RX_DROPPED: AtomicU32 = AtomicU32::new(0);
/// What the handlers call after they flag something, 0 for nothing: [`set_notify`].
static NOTIFY: AtomicUsize = AtomicUsize::new(0);

/// Has every handler call `notify` after it flags something, in IRQ mode, IRQs masked: it
/// should only wake whoever calls [`Input::poll`] (an embassy `Signal`, say).
pub fn set_notify(notify: fn()) {
    NOTIFY.store(notify as usize, Ordering::Release);
}

fn notify() {
    let notify = NOTIFY.load(Ordering::Acquire);
    if notify != 0 {
        // SAFETY: the slot only ever holds 0 or a `fn()` stored by `set_notify`.
        let notify: fn() = unsafe { core::mem::transmute::<usize, fn()>(notify) };
        notify();
    }
}

fn on_eint(_id: u16) {
    let mut flagged = false;
    for (i, (_, line, _)) in BUTTONS.iter().enumerate() {
        if line.is_pending() {
            line.clear();
            BUTTON_EVENTS.fetch_or(1 << i, Ordering::Release);
            flagged = true;
        }
    }
    let attention = synaptics::ATTENTION_LINE;
    if TOUCH_ON.load(Ordering::Acquire) && attention.is_pending() && !attention.is_masked() {
        // Level low: asserted until `poll` has read the controller.
        attention.mask();
        attention.clear();
        TOUCH_PENDING.store(true, Ordering::Release);
        flagged = true;
    }
    if flagged {
        notify();
    }
}

fn on_touchkey(_id: u16) {
    let line = touchkey::INTERRUPT_LINE;
    if line.is_pending() {
        line.clear();
        TOUCHKEY_PENDING.store(true, Ordering::Release);
        notify();
    }
}

fn on_console(_id: u16) {
    let uart = console::uart();
    while let Some(byte) = uart.try_read_byte() {
        let head = RX_HEAD.load(Ordering::Relaxed);
        let next = (head + 1) % RING;
        if next == RX_TAIL.load(Ordering::Acquire) {
            RX_DROPPED.fetch_add(1, Ordering::Relaxed);
        } else {
            RX[head].store(byte, Ordering::Relaxed);
            RX_HEAD.store(next, Ordering::Release);
        }
    }
    uart.clear_rx_interrupt();
    notify();
}

fn take_console_byte() -> Option<u8> {
    let tail = RX_TAIL.load(Ordering::Relaxed);
    if tail == RX_HEAD.load(Ordering::Acquire) {
        return None;
    }
    let byte = RX[tail].load(Ordering::Relaxed);
    RX_TAIL.store((tail + 1) % RING, Ordering::Release);
    Some(byte)
}

/// Counts of what went wrong, for diagnostics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Errors {
    /// Touch screen reads that failed.
    pub touch: u32,
    /// Touch key reads that failed.
    pub touch_keys: u32,
    /// Events dropped because the queue was full.
    pub dropped: u32,
    /// Console bytes dropped because their buffer was full.
    pub console_dropped: u32,
}

/// The input sources and their event queue.
pub struct Input {
    touch: Touch,
    touch_state: Option<(Function, F12, u8)>,
    touch_keys: TouchKey,
    touch_keys_on: bool,
    fingers: [Finger; MAX_FINGERS],
    buttons_down: [bool; BUTTONS.len()],
    touch_keys_down: [bool; 2],
    queue: [Event; QUEUE],
    head: usize,
    len: usize,
    errors: Errors,
    started: Started,
    mct: Mct,
}

fn f01_and_f12(touch: &Touch) -> Result<(Function, F12, u8), &'static str> {
    let mut functions = [Function::default(); MAX_FUNCTIONS];
    let count = touch.scan(&mut functions).map_err(|_| "PDT scan")?;
    let find = |n| functions[..count].iter().find(|f| f.number == n).copied();
    let f01 = find(0x01).ok_or("no F01")?;
    let f12_function = find(0x12).ok_or("no F12")?;
    let f12 = touch.setup_f12(&f12_function).map_err(|_| "F12 setup")?;
    let bit = f12_function.interrupt_bit;
    let mask = if bit < 8 { (((1u16 << f12_function.interrupt_sources) - 1) << bit) as u8 } else { 0xFF };
    Ok((f01, f12, mask))
}

impl Input {
    /// Powers and sets up the sources `config` asks for, configures their interrupts and
    /// registers the handlers. Call [`irq::init`] before and [`irq::enable`] after. The
    /// display need not be on; the touch screen and the display share LDO25, which this leaves
    /// as it is.
    ///
    /// # Panics
    ///
    /// If an `Input` was already started.
    pub fn start(config: Config) -> Self {
        assert!(!TAKEN.swap(true, Ordering::AcqRel), "Input started twice");
        let mct = Mct::new();
        let mut input = Self {
            touch: Touch::new(),
            touch_state: None,
            touch_keys: TouchKey::new(),
            touch_keys_on: false,
            fingers: [Finger::default(); MAX_FINGERS],
            buttons_down: [false; BUTTONS.len()],
            touch_keys_down: [false; 2],
            queue: [Event { time_us: 0, kind: EventKind::Console(0) }; QUEUE],
            head: 0,
            len: 0,
            errors: Errors::default(),
            started: Started {
                touch: SourceState::Off,
                touch_keys: SourceState::Off,
                buttons: SourceState::Off,
                console: SourceState::Off,
            },
            mct,
        };

        if config.touch {
            input.started.touch = input.start_touch();
        }
        if config.touch_keys {
            input.started.touch_keys = input.start_touch_keys();
        }

        if config.buttons {
            for (i, (_, line, pull)) in BUTTONS.iter().enumerate() {
                line.configure(Trigger::BothEdges, *pull);
                input.buttons_down[i] = !line.pin().read();
                irq::register(line.gic_irq(), on_eint);
                line.unmask();
            }
            input.started.buttons = SourceState::On;
        }

        if config.console {
            let uart = console::uart();
            irq::register(uart.id().irq(), on_console);
            uart.enable_rx_interrupt();
            input.started.console = SourceState::On;
        }
        input
    }

    fn start_touch(&mut self) -> SourceState {
        match self.touch.power_on().map_err(|_| "power on").and_then(|()| f01_and_f12(&self.touch)) {
            Ok(state) => {
                self.touch_state = Some(state);
                let line = synaptics::ATTENTION_LINE;
                line.configure(Trigger::LevelLow, Pull::Up);
                TOUCH_ON.store(true, Ordering::Release);
                irq::register(line.gic_irq(), on_eint);
                line.unmask();
                SourceState::On
            }
            Err(step) => SourceState::Failed(step),
        }
    }

    fn start_touch_keys(&mut self) -> SourceState {
        match self.touch_keys.power_on() {
            Ok(_) => {
                let _ = self.touch_keys.set_led(true);
                self.touch_keys_on = true;
                let line = touchkey::INTERRUPT_LINE;
                line.configure(Trigger::FallingEdge, Pull::None);
                irq::register(line.gic_irq(), on_touchkey);
                line.unmask();
                SourceState::On
            }
            Err(_) => SourceState::Failed("power on"),
        }
    }

    /// Turns the touch screen and the touch keys off with their supplies (LDO32 and LDO17;
    /// LDO30 and the LEDs' LDO38), their interrupts masked, for [`standby`](crate::standby).
    /// Fingers still down are let go: a [`Phase::Up`] each, queued. The keys and the console
    /// stay as they are. Returns whether each was on, for [`resume`](Self::resume).
    pub fn suspend(&mut self) -> Suspended {
        let suspended = Suspended { touch: self.touch_state.is_some(), touch_keys: self.touch_keys_on };
        if suspended.touch {
            let line = synaptics::ATTENTION_LINE;
            line.mask();
            TOUCH_ON.store(false, Ordering::Release);
            TOUCH_PENDING.store(false, Ordering::Release);
            line.clear();
            if self.touch.power_off().is_err() {
                self.errors.touch += 1;
            }
            self.touch_state = None;
            for slot in 0..MAX_FINGERS {
                if self.fingers[slot].is_down() {
                    let Finger { x, y, .. } = self.fingers[slot];
                    self.fingers[slot] = Finger::default();
                    self.push(EventKind::Touch { slot: slot as u8, phase: Phase::Up, x, y });
                }
            }
        }
        if suspended.touch_keys {
            let line = touchkey::INTERRUPT_LINE;
            line.mask();
            TOUCHKEY_PENDING.store(false, Ordering::Release);
            line.clear();
            if self.touch_keys.power_off().is_err() {
                self.errors.touch_keys += 1;
            }
            self.touch_keys_on = false;
            self.touch_keys_down = [false; 2];
        }
        suspended
    }

    /// Powers and sets up again what [`suspend`](Self::suspend) turned off, as
    /// [`start`](Self::start) does (about 0.3 s for the touch screen, mostly its start-up
    /// delay), and reads the keys' levels again. The touch screen needs LDO25, the display's
    /// 1.8 V, on first. Returns how each came back, also kept in [`started`](Self::started).
    pub fn resume(&mut self, suspended: Suspended) -> Started {
        if suspended.touch {
            self.started.touch = self.start_touch();
        }
        if suspended.touch_keys {
            self.started.touch_keys = self.start_touch_keys();
        }
        if self.started.buttons == SourceState::On {
            for (i, (_, line, _)) in BUTTONS.iter().enumerate() {
                self.buttons_down[i] = !line.pin().read();
            }
        }
        self.started
    }

    /// How each source came up.
    pub fn started(&self) -> Started {
        self.started
    }

    /// The touch screen's 2D sensor, if it is on: its size and finger slots.
    pub fn touch_sensor(&self) -> Option<F12> {
        self.touch_state.map(|(_, f12, _)| f12)
    }

    /// What went wrong so far.
    pub fn errors(&self) -> Errors {
        Errors { console_dropped: RX_DROPPED.load(Ordering::Relaxed), ..self.errors }
    }

    /// Turns the touch keys' LEDs on or off.
    pub fn set_touch_key_leds(&self, on: bool) -> Result<(), touchkey::Error> {
        if !self.touch_keys_on {
            return Ok(());
        }
        self.touch_keys.set_led(on)
    }

    /// Whether `button` is held, as the last events left it.
    pub fn is_down(&self, button: Button) -> bool {
        match button {
            Button::Menu => self.touch_keys_down[0],
            Button::Back => self.touch_keys_down[1],
            _ => BUTTONS.iter().position(|&(b, _, _)| b == button).is_some_and(|i| self.buttons_down[i]),
        }
    }

    /// The fingers as the last touch read left them.
    pub fn fingers(&self) -> &[Finger; MAX_FINGERS] {
        &self.fingers
    }

    fn push(&mut self, kind: EventKind) {
        if self.len == QUEUE {
            self.errors.dropped += 1;
            return;
        }
        let index = (self.head + self.len) % QUEUE;
        self.queue[index] = Event { time_us: self.mct.micros(), kind };
        self.len += 1;
    }

    fn pop(&mut self) -> Option<Event> {
        if self.len == 0 {
            return None;
        }
        let event = self.queue[self.head];
        self.head = (self.head + 1) % QUEUE;
        self.len -= 1;
        Some(event)
    }

    /// Reads what the interrupts flagged and queues the events. Returns the oldest event, if
    /// any. Never waits.
    pub fn poll(&mut self) -> Option<Event> {
        while let Some(byte) = take_console_byte() {
            self.push(EventKind::Console(byte));
        }
        self.read_buttons();
        if TOUCHKEY_PENDING.swap(false, Ordering::AcqRel) {
            self.read_touch_keys();
        }
        if TOUCH_PENDING.swap(false, Ordering::AcqRel) {
            self.read_touch();
            let line = synaptics::ATTENTION_LINE;
            line.clear();
            line.unmask();
        }
        self.pop()
    }

    /// The next event, sleeping in `wfi` until there is one. IRQs must be enabled.
    pub fn wait(&mut self) -> Event {
        loop {
            if let Some(event) = self.poll() {
                return event;
            }
            irq::wait();
        }
    }

    fn read_buttons(&mut self) {
        let changed = BUTTON_EVENTS.swap(0, Ordering::AcqRel);
        for (i, (button, line, _)) in BUTTONS.iter().enumerate() {
            if changed & (1 << i) != 0 {
                let down = !line.pin().read();
                if down != self.buttons_down[i] {
                    self.buttons_down[i] = down;
                    self.push(EventKind::Button { button: *button, pressed: down });
                }
            }
        }
    }

    fn read_touch_keys(&mut self) {
        match self.touch_keys.read_events() {
            Ok((events, _)) => {
                for event in events.into_iter().flatten() {
                    let (i, button) = match event.key {
                        touchkey::Key::Menu => (0, Button::Menu),
                        touchkey::Key::Back => (1, Button::Back),
                    };
                    if self.touch_keys_down[i] != event.pressed {
                        self.touch_keys_down[i] = event.pressed;
                        self.push(EventKind::Button { button, pressed: event.pressed });
                    }
                }
            }
            Err(_) => self.errors.touch_keys += 1,
        }
    }

    fn read_touch(&mut self) {
        let Some((f01, f12, mask)) = self.touch_state else { return };
        let status = match self.touch.interrupt_status(&f01) {
            Ok(status) => status,
            Err(_) => {
                self.errors.touch += 1;
                return;
            }
        };
        if status & mask == 0 {
            return;
        }
        let mut now = [Finger::default(); MAX_FINGERS];
        if self.touch.read_fingers(&f12, &mut now).is_err() {
            self.errors.touch += 1;
            return;
        }
        let previous = self.fingers;
        for (slot, (&before, &after)) in previous.iter().zip(now.iter()).enumerate() {
            let phase = match (before.is_down(), after.is_down()) {
                (false, true) => Phase::Down,
                (true, true) if (before.x, before.y) != (after.x, after.y) => Phase::Move,
                (true, false) => Phase::Up,
                _ => continue,
            };
            let at = if after.is_down() { after } else { before };
            self.push(EventKind::Touch { slot: slot as u8, phase, x: at.x, y: at.y });
        }
        self.fingers = now;
    }
}
