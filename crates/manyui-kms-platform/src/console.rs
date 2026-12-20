//! The virtual-console owner (Installer `kms-input.md` §4 to §7).
//!
//! One thread owns the console: it alone opens and closes generations of
//! the [`InputWord`], applies and restores the console modes in order,
//! grabs and releases keyboards, drops and regains DRM master, and sends
//! [`Event`]s to the host.
//!
//! The seams below let the order of steps, their outcomes and every
//! injected failure be tested with doubles; the real implementations are
//! [`Tty`](crate::sys::Tty), [`Keyboards`](crate::keyboard::Keyboards) and
//! the display's [`Master`](crate::display::Master).
//!
//! [`Owner`] is the synchronous step engine; [`spawn`] runs it on its own
//! thread, woken by the console's release and acquire signals (`SIGUSR1`,
//! `SIGUSR2` through `VT_PROCESS`), by keyboards and by [`OwnerHandle`].
//!
//! # Channels
//!
//! Control events (`Acquired`, `Lost`, `Error`, `Redraw`) go on an
//! unbounded channel and are never dropped; a closed control channel means
//! the host is gone: input closes, the console is restored as at exit and
//! the thread ends. Keys go on a bounded channel; a full or closed key
//! channel drops the key, never blocking the owner.
//!
//! # Handshake
//!
//! After a loss, the next generation opens only once the host has
//! acknowledged the closed one ([`InputWord::acknowledge_loss`], after its
//! `Session` confirmed the erasing) and any send of it is resolved. The
//! owner retries on a short tick and on [`OwnerHandle::wake`].
//!
//! # Outcomes
//!
//! Each step is classified as in §4. Only an error the kernel proves had no
//! effect counts as *no effect*: `EBUSY`, `EINVAL`, `EACCES` or `EPERM`
//! (to be qualified on the pinned kernel), and for a mode setter only when
//! reading the mode back shows the saved value. A setter that succeeds and
//! reads back the target is *applied*; anything else is *unknown*.
//!
//! An unknown outcome makes the owner [`Phase::Invalid`] and sets
//! [`OwnerHandle::failed`]: no guessed rollback, no `VT_RELDISP` for the
//! loss under way, no reacquisition. **The host must then exit promptly**:
//! process exit releases the grabs and DRM master, the NixOS integration
//! (`TTYReset=` and its recovery) restores the console, and the kernel
//! completes a pending switch. As a bridge while the host exits, a release
//! signal arriving once the owner is already invalid is acknowledged, so
//! that the person can reach the text interface.
//!
//! # One owner, and failures of the thread
//!
//! One owner per process: a second [`spawn`] fails with `AlreadyExists`
//! before registering any signal. The owner is freed only once its thread
//! has restored the console's switching mode; otherwise never, which keeps
//! a second owner out (fail closed).
//!
//! If the thread panics, a guard closes the input word, sets
//! [`OwnerHandle::failed`] and drops the channels; nothing more is sent.
//! The signal handlers stay installed while `VT_PROCESS` may still be set,
//! because the default action of `SIGUSR1`/`SIGUSR2` would kill the process
//! in the middle of its recovery. The host must exit promptly; the NixOS
//! recovery owns the rest. With `panic = "abort"` the process ends at once
//! and the same recovery applies.

use std::io;
use std::os::fd::{AsFd, BorrowedFd, OwnedFd};
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

use manyui_kms_core::input::{
    Event, InputWord, Key, LossReason, Outcome, Pointer, Stage, State, Step, StepReport,
};
use rustix::event::{PollFd, PollFlags, Timespec};
use rustix::pipe::PipeFlags;

use crate::keyboard::XkbTuple;
use crate::sys::{KD_GRAPHICS, K_OFF, VT_ACKACQ, VT_PROCESS};

/// The console operations the owner needs, on its own virtual console.
pub trait ConsoleOps {
    /// `VT_GETMODE`: the console's switching mode.
    fn vt_mode(&self) -> io::Result<VtMode>;
    /// `VT_SETMODE`.
    fn set_vt_mode(&self, mode: VtMode) -> io::Result<()>;
    /// `KDGETMODE`: `KD_TEXT` or `KD_GRAPHICS`.
    fn display_mode(&self) -> io::Result<i32>;
    /// `KDSETMODE`.
    fn set_display_mode(&self, mode: i32) -> io::Result<()>;
    /// `KDGKBMODE`: the console keyboard's mode.
    fn keyboard_mode(&self) -> io::Result<i32>;
    /// `KDSKBMODE`.
    fn set_keyboard_mode(&self, mode: i32) -> io::Result<()>;
    /// `VT_RELDISP` with 1 (release) or `VT_ACKACQ`.
    fn release_display(&self, value: i32) -> io::Result<()>;
    /// `VT_GETSTATE`: the active console's number, at that instant.
    fn active(&self) -> io::Result<u16>;
    /// `VT_ACTIVATE`: a request only, never proof of a switch.
    fn activate(&self, console: u16) -> io::Result<()>;
    /// This console's number (1 for tty1).
    fn number(&self) -> u16;
    /// Saves the console's termios the first time, then clears `ECHO`,
    /// `ECHONL`, `ICANON` and `ISIG`, so that keys reaching the console
    /// while it is in text mode are neither echoed nor turned into signals.
    fn quiet_input(&self) -> io::Result<()>;
    /// `TCIFLUSH`: drops what waits in the console's input queue.
    fn flush_input(&self) -> io::Result<()>;
    /// Restores the termios saved by [`ConsoleOps::quiet_input`].
    fn restore_input(&self) -> io::Result<()>;
}

/// `struct vt_mode` as the owner uses it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VtMode {
    /// `VT_AUTO` (0) or `VT_PROCESS` (1).
    pub mode: i8,
    /// Unused by Linux; kept as read.
    pub waitv: i8,
    /// The signal sent to ask the owner to release the console.
    pub relsig: i16,
    /// The signal sent when the console is acquired again.
    pub acqsig: i16,
    /// Unused by Linux; kept as read.
    pub frsig: i16,
}

/// Why [`KeyboardSet::grab_all`] failed, and how far it went.
#[derive(Debug)]
pub struct GrabFailure {
    /// The error.
    pub error: io::Error,
    /// Keyboards grabbed before the failure, still held.
    pub grabbed: usize,
    /// Whether the error came from `EVIOCGRAB` itself, rather than from
    /// enumerating or opening devices.
    pub at_grab: bool,
}

/// The keyboards the owner grabs and reads.
pub trait KeyboardSet {
    /// Opens and grabs every keyboard, then discards whatever each had
    /// queued: no event read before the generation opens becomes a key.
    /// An incomplete enumeration is a failure.
    fn grab_all(&mut self) -> Result<(), GrabFailure>;
    /// Releases every grab by closing the devices.
    fn release_all(&mut self) -> Outcome;
    /// Descriptors to poll: devices and the hotplug watch.
    fn fds(&self) -> Vec<BorrowedFd<'_>>;
    /// Reads what is ready. A keyboard plugged in is grabbed and drained
    /// before any of its events is decoded, and ends the generation (a
    /// change of input device). A keyboard that fails, cannot be grabbed
    /// or disappears, dropped events and a lost hotplug watch end it too:
    /// `Err(LossReason::Keyboard)`.
    fn drain(&mut self, emit: &mut dyn FnMut(Key)) -> Result<(), LossReason>;
    /// Forgets modifier and dead-key state.
    fn reset(&mut self);
    /// Decodes from now on with exactly `tuple` (the engine's mapping,
    /// I18N-003). On failure the previous decoding is kept and the error
    /// returned.
    fn set_layout(&mut self, tuple: &XkbTuple) -> io::Result<()> {
        let _ = tuple;
        Err(io::Error::from(io::ErrorKind::Unsupported))
    }
    /// Reads the pointer events ready, after [`KeyboardSet::drain`]. A
    /// pointer that fails is dropped: it never ends the generation, and
    /// never touches the keyboards (I18N-004). None by default.
    fn drain_pointer(&mut self, emit: &mut dyn FnMut(Pointer)) {
        let _ = emit;
    }
}

/// DRM master, dropped while the console is away.
pub trait MasterOps: Send {
    /// `DRM_IOCTL_SET_MASTER`.
    fn acquire(&self) -> io::Result<()>;
    /// `DRM_IOCTL_DROP_MASTER`. A failure is an unknown outcome: there is
    /// no read-back of master.
    fn release(&self) -> io::Result<()>;
}

/// How long the owner looks for a console change after acknowledging a
/// release: `ACK_TRIES` readings of `VT_GETSTATE`, `ACK_PAUSE` apart.
const ACK_TRIES: u32 = 20;
const ACK_PAUSE: Duration = Duration::from_millis(5);
/// While a generation waits for the host's acknowledgement or send.
const OPEN_RETRY: Duration = Duration::from_millis(50);
/// While input is lost to a keyboard failure, this console in front.
const RETAKE_RETRY: Duration = Duration::from_secs(1);

/// Errors the kernel returns before applying anything, for the steps that
/// use this rule (to be qualified on the pinned kernel).
const NO_EFFECT_ERRNOS: [i32; 4] = [libc::EBUSY, libc::EINVAL, libc::EACCES, libc::EPERM];

/// One owner per process; see the module documentation.
static OWNER_TAKEN: AtomicBool = AtomicBool::new(false);

/// Where the owner stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Nothing applied, no `VT_PROCESS`.
    Idle,
    /// Every acquisition step applied; a generation is open or waits for
    /// the host's acknowledgement or send.
    Held,
    /// `VT_PROCESS` stays; the other modes are restored; input is closed.
    Away,
    /// An outcome was unknown: input stays closed for good, and the host
    /// must exit.
    Invalid,
    /// Exit ran.
    Exited,
}

/// What acquisition changed, to be restored.
#[derive(Clone, Copy, Debug, Default)]
struct Saved {
    termios: bool,
    vt: Option<VtMode>,
    display: Option<i32>,
    keyboard: Option<i32>,
    grabbed: bool,
    master: bool,
}

/// The synchronous console owner.
pub struct Owner<C: ConsoleOps, K: KeyboardSet, M: MasterOps> {
    console: C,
    keyboards: K,
    master: M,
    word: Arc<InputWord>,
    control: Sender<Event>,
    keys: SyncSender<Event>,
    failed: Arc<AtomicBool>,
    saved: Saved,
    phase: Phase,
    /// Input is held but the next generation waits for the host.
    open_pending: bool,
    /// Input was lost to a keyboard failure while this console stayed in
    /// front: it is taken again on a timer.
    retake_due: bool,
    /// The last failed retake's report, to send an error only on change.
    last_retake: Option<(Vec<StepReport>, Vec<StepReport>)>,
    retaking: bool,
    host_gone: bool,
    dropped_keys: u64,
}

impl<C: ConsoleOps, K: KeyboardSet, M: MasterOps> Owner<C, K, M> {
    /// An owner that has applied nothing yet. Control events go to
    /// `control`, keys to `keys`.
    pub fn new(
        console: C,
        keyboards: K,
        master: M,
        word: Arc<InputWord>,
        control: Sender<Event>,
        keys: SyncSender<Event>,
    ) -> Self {
        Self {
            console,
            keyboards,
            master,
            word,
            control,
            keys,
            failed: Arc::new(AtomicBool::new(false)),
            saved: Saved::default(),
            phase: Phase::Idle,
            open_pending: false,
            retake_due: false,
            last_retake: None,
            retaking: false,
            host_gone: false,
            dropped_keys: 0,
        }
    }

    /// Set once the owner is invalid (or its thread failed): the host must
    /// exit.
    pub fn failed_flag(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.failed)
    }

    /// Where the owner stands.
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// Keys dropped because the key channel was full or closed.
    pub const fn dropped_keys(&self) -> u64 {
        self.dropped_keys
    }

    /// Whether the control channel was found closed.
    pub const fn host_gone(&self) -> bool {
        self.host_gone
    }

    /// How soon [`Owner::tick`] has work, if at all.
    pub const fn tick_interval(&self) -> Option<Duration> {
        if self.open_pending {
            Some(OPEN_RETRY)
        } else if self.retake_due {
            Some(RETAKE_RETRY)
        } else {
            None
        }
    }

    /// Whether `VT_PROCESS` is still set by this owner (the signal
    /// handlers must then stay).
    pub const fn holds_vt_mode(&self) -> bool {
        self.saved.vt.is_some()
    }

    /// §4: first acquisition, termios and `VT_PROCESS` included. The
    /// signals must be registered before (see [`spawn`]).
    pub fn acquire(&mut self) {
        if self.phase == Phase::Idle {
            self.take(Stage::Acquisition, Vec::new());
        }
    }

    /// The console asks to be released (`relsig`): §5 for a switch.
    pub fn on_release(&mut self) {
        match self.phase {
            Phase::Held => self.lose(LossReason::SwitchedAway, true),
            Phase::Away => {
                let ack = self.acknowledge_release();
                if ack != Outcome::Applied {
                    self.invalidate(
                        Stage::Loss,
                        vec![report(Step::Acknowledge, ack)],
                        Vec::new(),
                    );
                }
            }
            // A bridge while the host exits: let the person reach the text
            // interface. The outcome changes nothing any more.
            Phase::Invalid => {
                let _ = self.acknowledge_release();
            }
            Phase::Idle | Phase::Exited => {}
        }
    }

    /// The console was switched back to this one (`acqsig`): §6.
    pub fn on_acquire(&mut self) {
        if self.phase != Phase::Away {
            return;
        }
        let ack = match self.console.release_display(VT_ACKACQ) {
            Ok(()) if self.is_front() => Outcome::Applied,
            _ => Outcome::Unknown,
        };
        let steps = vec![report(Step::Acknowledge, ack)];
        if ack != Outcome::Applied {
            return self.invalidate(Stage::Return, steps, Vec::new());
        }
        self.retake_due = false;
        self.last_retake = None;
        self.take(Stage::Return, steps);
    }

    /// Asks the kernel to show `console` (the text interface on tty2, say).
    /// A request only: the release arrives through `relsig`, and input
    /// closes there. Refuses tty0, this console and numbers above 63; an
    /// error is returned as is and never retried.
    pub fn hand_off(&mut self, console: u16) -> io::Result<()> {
        if console == 0 || console > 63 || console == self.console.number() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "not another numbered console",
            ));
        }
        self.console.activate(console)
    }

    /// Decodes with exactly `tuple` from now on.
    ///
    /// While input is held, the generation closes first (`Lost` with
    /// [`LossReason::Layout`]): keys decoded with the old layout are void.
    /// The decoder is then swapped, and a new generation opens only after
    /// the host's acknowledgement. When the tuple does not compile, an
    /// `Error` follows the `Lost`, the old layout stays, input reopens with
    /// it after the acknowledgement, and the error is returned.
    pub fn set_layout(&mut self, tuple: &XkbTuple) -> io::Result<()> {
        if self.phase != Phase::Held {
            return self.keyboards.set_layout(tuple);
        }
        self.close_input(LossReason::Layout);
        let result = self.keyboards.set_layout(tuple);
        self.keyboards.reset();
        if result.is_err() {
            self.send(Event::Error {
                stage: Stage::Layout,
                steps: vec![report(Step::Layout, Outcome::NoEffect)],
                restorations: Vec::new(),
            });
        }
        self.try_open();
        result
    }

    /// Reads ready keyboards and sends each key tagged with the generation
    /// open at that instant. Keys read while no generation is open are
    /// dropped. A full or closed key channel drops the key.
    pub fn read_keys(&mut self) {
        let word = &self.word;
        let keys = &self.keys;
        let mut dropped = 0;
        let result = self.keyboards.drain(&mut |key| {
            if let State::Open(generation) = word.state() {
                if keys.try_send(Event::Key { generation, key }).is_err() {
                    dropped += 1;
                }
            }
        });
        // Pointer events go on the same channel, so the host sees keys,
        // pointer events and losses in one order.
        if result.is_ok() {
            self.keyboards.drain_pointer(&mut |event| {
                if let State::Open(generation) = word.state() {
                    if keys.try_send(Event::Pointer { generation, event }).is_err() {
                        dropped += 1;
                    }
                }
            });
        }
        self.dropped_keys += dropped;
        if let Err(reason) = result {
            if self.phase == Phase::Held {
                self.lose(reason, false);
            }
        }
    }

    /// Opens the generation that waited for the host, or takes input again
    /// after a keyboard failure that left this console in front.
    pub fn tick(&mut self) {
        if self.phase == Phase::Held && self.open_pending {
            self.try_open();
        }
        if self.phase == Phase::Away && self.retake_due && self.is_front() {
            self.retaking = true;
            self.take(Stage::Return, Vec::new());
            self.retaking = false;
        }
    }

    /// §7: closes input, drops the console's pending input and restores,
    /// in reverse order, what is still applied: grabs, keyboard mode,
    /// master, display mode, `VT_SETMODE`, then termios. With an invalid
    /// context nothing is touched: the console is left to the NixOS
    /// recovery.
    pub fn exit(&mut self) -> Vec<StepReport> {
        if self.phase == Phase::Exited {
            return Vec::new();
        }
        self.close_input(LossReason::Exit);
        let restorations = if self.phase == Phase::Invalid {
            Vec::new()
        } else {
            let flush = match self.console.flush_input() {
                Ok(()) => Outcome::Applied,
                Err(_) => Outcome::Unknown,
            };
            let mut done = vec![report(Step::InputFlush, flush)];
            // An unknown flush stops the exit there: nothing more changes.
            if flush == Outcome::Applied {
                done.extend(self.restore(true));
            }
            done
        };
        self.phase = Phase::Exited;
        restorations
    }

    /// The acquisition steps of §4; a return (§6) skips the termios and
    /// `VT_SETMODE` steps, which stay during an absence, and flushes the
    /// console's input instead.
    fn take(&mut self, stage: Stage, mut steps: Vec<StepReport>) {
        if stage == Stage::Acquisition {
            let outcome = match self.console.quiet_input() {
                Ok(()) => Outcome::Applied,
                Err(error) if proven_no_effect(&error) => Outcome::NoEffect,
                Err(_) => Outcome::Unknown,
            };
            steps.push(report(Step::Termios, outcome));
            if outcome != Outcome::Applied {
                return self.failed(stage, steps, outcome, false);
            }
            self.saved.termios = true;

            let Ok(saved) = self.console.vt_mode() else {
                steps.push(report(Step::VtProcess, Outcome::NoEffect));
                return self.failed(stage, steps, Outcome::NoEffect, false);
            };
            let target = VtMode {
                mode: VT_PROCESS,
                waitv: 0,
                relsig: signal(libc::SIGUSR1),
                acqsig: signal(libc::SIGUSR2),
                frsig: 0,
            };
            let console = &self.console;
            let outcome = checked(
                saved,
                target,
                || console.set_vt_mode(target),
                || console.vt_mode(),
            );
            steps.push(report(Step::VtProcess, outcome));
            if outcome != Outcome::Applied {
                return self.failed(stage, steps, outcome, false);
            }
            self.saved.vt = Some(saved);
        } else {
            let outcome = match self.console.flush_input() {
                Ok(()) => Outcome::Applied,
                Err(_) => Outcome::Unknown,
            };
            steps.push(report(Step::InputFlush, outcome));
            if outcome != Outcome::Applied {
                return self.failed(stage, steps, outcome, false);
            }
        }

        let Ok(display) = self.console.display_mode() else {
            steps.push(report(Step::DisplayMode, Outcome::NoEffect));
            return self.failed(stage, steps, Outcome::NoEffect, false);
        };
        let console = &self.console;
        let outcome = checked(
            display,
            KD_GRAPHICS,
            || console.set_display_mode(KD_GRAPHICS),
            || console.display_mode(),
        );
        steps.push(report(Step::DisplayMode, outcome));
        if outcome != Outcome::Applied {
            return self.failed(stage, steps, outcome, false);
        }
        self.saved.display = Some(display);

        let outcome = match self.master.acquire() {
            Ok(()) => Outcome::Applied,
            Err(error) if proven_no_effect(&error) => Outcome::NoEffect,
            Err(_) => Outcome::Unknown,
        };
        steps.push(report(Step::DrmMaster, outcome));
        if outcome != Outcome::Applied {
            return self.failed(stage, steps, outcome, false);
        }
        self.saved.master = true;

        let Ok(keyboard) = self.console.keyboard_mode() else {
            steps.push(report(Step::KeyboardMode, Outcome::NoEffect));
            return self.failed(stage, steps, Outcome::NoEffect, false);
        };
        let console = &self.console;
        let outcome = checked(
            keyboard,
            K_OFF,
            || console.set_keyboard_mode(K_OFF),
            || console.keyboard_mode(),
        );
        steps.push(report(Step::KeyboardMode, outcome));
        if outcome != Outcome::Applied {
            return self.failed(stage, steps, outcome, false);
        }
        self.saved.keyboard = Some(keyboard);

        let outcome = match self.keyboards.grab_all() {
            Ok(()) => {
                self.saved.grabbed = true;
                Outcome::Applied
            }
            // Nothing grabbed: an enumeration or open failure, or a first
            // EVIOCGRAB refused with an error proving no effect.
            Err(failure)
                if failure.grabbed == 0
                    && (!failure.at_grab || proven_no_effect(&failure.error)) =>
            {
                // Closes the hotplug watch; nothing is held.
                let _ = self.keyboards.release_all();
                Outcome::NoEffect
            }
            // Some keyboards were grabbed: no effect only if releasing them
            // all is confirmed.
            Err(_) => match self.keyboards.release_all() {
                Outcome::Applied => Outcome::NoEffect,
                _ => Outcome::Unknown,
            },
        };
        steps.push(report(Step::Grab, outcome));
        if outcome != Outcome::Applied {
            return self.failed(stage, steps, outcome, false);
        }

        if !self.is_front() {
            steps.push(report(Step::ActiveCheck, Outcome::NoEffect));
            // Not in front: keep `VT_PROCESS` and wait for the acquire
            // signal.
            return self.failed(stage, steps, Outcome::NoEffect, true);
        }
        steps.push(report(Step::ActiveCheck, Outcome::Applied));

        self.phase = Phase::Held;
        self.retake_due = false;
        self.last_retake = None;
        self.keyboards.reset();
        self.try_open();
        if stage == Stage::Return {
            self.send(Event::Redraw);
        }
    }

    /// Opens the next generation if the host allows it (acknowledged loss,
    /// resolved send); otherwise waits for a tick or a wake.
    fn try_open(&mut self) {
        match self.word.open_next() {
            Some(generation) => {
                self.open_pending = false;
                self.send(Event::Acquired(generation));
            }
            None => self.open_pending = true,
        }
    }

    /// A step failed or ended unknown during `stage`.
    fn failed(&mut self, stage: Stage, steps: Vec<StepReport>, outcome: Outcome, wait: bool) {
        if outcome == Outcome::Unknown {
            return self.invalidate(stage, steps, Vec::new());
        }
        // `VT_PROCESS` and termios stay when waiting for the console, and
        // always on a return: it is how the owner learns of the next one.
        let keep = wait || stage != Stage::Acquisition;
        let restorations = self.restore(!keep);
        if restorations.iter().any(|r| r.outcome != Outcome::Applied) {
            return self.invalidate(stage, steps, restorations);
        }
        self.phase = if self.saved.vt.is_some() {
            Phase::Away
        } else {
            Phase::Idle
        };
        if self.retaking {
            // Retaken again on the next tick; reported only when the
            // outcome changes.
            self.retake_due = true;
            let reports = (steps, restorations);
            if self.last_retake.as_ref() == Some(&reports) {
                return;
            }
            self.last_retake = Some(reports.clone());
            let (steps, restorations) = reports;
            return self.send(Event::Error {
                stage,
                steps,
                restorations,
            });
        }
        self.send(Event::Error {
            stage,
            steps,
            restorations,
        });
    }

    /// An unknown outcome: input stays closed for good and the host must
    /// exit. Nothing more is applied or restored.
    fn invalidate(&mut self, stage: Stage, steps: Vec<StepReport>, restorations: Vec<StepReport>) {
        self.word.close();
        self.phase = Phase::Invalid;
        self.open_pending = false;
        self.retake_due = false;
        self.failed.store(true, Ordering::SeqCst);
        self.send(Event::Error {
            stage,
            steps,
            restorations,
        });
    }

    /// §5: input closes first, then grabs, keyboard mode, master and display
    /// mode are restored, then a switch is acknowledged. A restoration that
    /// is not confirmed invalidates the owner, and the switch is then not
    /// acknowledged.
    fn lose(&mut self, reason: LossReason, switch: bool) {
        self.close_input(reason);
        let mut restorations = self.restore(false);
        if restorations.iter().any(|r| r.outcome != Outcome::Applied) {
            return self.invalidate(
                Stage::Loss,
                vec![report(Step::Release, Outcome::Applied)],
                restorations,
            );
        }
        if switch {
            let ack = self.acknowledge_release();
            if ack != Outcome::Applied {
                restorations.push(report(Step::Acknowledge, ack));
                return self.invalidate(
                    Stage::Loss,
                    vec![report(Step::Release, Outcome::Applied)],
                    restorations,
                );
            }
        }
        self.phase = Phase::Away;
        // Only a keyboard failure is retaken on a timer; a switch waits for
        // the acquire signal, a revocation for that or the host's exit.
        self.retake_due = reason == LossReason::Keyboard;
        self.last_retake = None;
    }

    /// Closes the word, then reports the loss of the generation it closed.
    fn close_input(&mut self, reason: LossReason) {
        self.open_pending = false;
        if let Some(generation) = self.word.close() {
            self.send(Event::Lost { generation, reason });
        }
        self.keyboards.reset();
    }

    /// Restores, in reverse order of acquisition, what is applied, and
    /// stops at the first restoration that is not confirmed: the state is
    /// then unknown, nothing after it is touched (the console mode is not
    /// changed with input uncontrolled), and what was not attempted stays
    /// recorded as applied.
    fn restore(&mut self, all: bool) -> Vec<StepReport> {
        let mut done = Vec::new();
        if self.saved.grabbed {
            self.saved.grabbed = false;
            done.push(report(Step::Grab, self.keyboards.release_all()));
            if !confirmed(&done) {
                return done;
            }
        }
        if let Some(saved) = self.saved.keyboard.take() {
            let console = &self.console;
            let outcome = checked(
                K_OFF,
                saved,
                || console.set_keyboard_mode(saved),
                || console.keyboard_mode(),
            );
            done.push(report(Step::KeyboardMode, outcome));
            if !confirmed(&done) {
                return done;
            }
        }
        if self.saved.master {
            self.saved.master = false;
            let outcome = match self.master.release() {
                Ok(()) => Outcome::Applied,
                Err(_) => Outcome::Unknown,
            };
            done.push(report(Step::DrmMaster, outcome));
            if !confirmed(&done) {
                return done;
            }
        }
        if let Some(saved) = self.saved.display.take() {
            let console = &self.console;
            let outcome = checked(
                KD_GRAPHICS,
                saved,
                || console.set_display_mode(saved),
                || console.display_mode(),
            );
            done.push(report(Step::DisplayMode, outcome));
            if !confirmed(&done) {
                return done;
            }
        }
        if all {
            if let Some(saved) = self.saved.vt {
                let console = &self.console;
                let current = console.vt_mode().unwrap_or(saved);
                let outcome = checked(
                    current,
                    saved,
                    || console.set_vt_mode(saved),
                    || console.vt_mode(),
                );
                if outcome == Outcome::Applied {
                    self.saved.vt = None;
                }
                done.push(report(Step::VtProcess, outcome));
                if !confirmed(&done) {
                    return done;
                }
            }
            if self.saved.termios {
                self.saved.termios = false;
                let outcome = match self.console.restore_input() {
                    Ok(()) => Outcome::Applied,
                    Err(_) => Outcome::Unknown,
                };
                done.push(report(Step::Termios, outcome));
                if !confirmed(&done) {
                    return done;
                }
            }
        }
        done
    }

    /// `VT_RELDISP` 1, confirmed by another console in front within a
    /// bounded time. A refused acknowledgement is unknown: the kernel's
    /// switch state is not read back.
    fn acknowledge_release(&self) -> Outcome {
        let own = self.console.number();
        if self.console.release_display(1).is_err() {
            return Outcome::Unknown;
        }
        for attempt in 0..ACK_TRIES {
            match self.console.active() {
                Ok(active) if active != own => return Outcome::Applied,
                Ok(_) => {}
                Err(_) => return Outcome::Unknown,
            }
            if attempt + 1 < ACK_TRIES {
                thread::sleep(ACK_PAUSE);
            }
        }
        Outcome::Unknown
    }

    fn is_front(&self) -> bool {
        self.console
            .active()
            .is_ok_and(|active| active == self.console.number())
    }

    /// A control event; a closed control channel means the host is gone.
    fn send(&mut self, event: Event) {
        if self.control.send(event).is_err() {
            self.host_gone = true;
        }
    }
}

/// Whether `error` is one the kernel returns before applying anything.
fn proven_no_effect(error: &io::Error) -> bool {
    error
        .raw_os_error()
        .is_some_and(|errno| NO_EFFECT_ERRNOS.contains(&errno))
}

/// Whether the last restoration recorded is confirmed.
fn confirmed(done: &[StepReport]) -> bool {
    done.last()
        .is_none_or(|last| last.outcome == Outcome::Applied)
}

/// A setter confirmed by reading back (§4): no effect only for an error
/// that proves it and a read-back of the saved value.
fn checked<T: PartialEq + Copy>(
    saved: T,
    target: T,
    set: impl FnOnce() -> io::Result<()>,
    get: impl Fn() -> io::Result<T>,
) -> Outcome {
    match set() {
        Ok(()) => match get() {
            Ok(value) if value == target => Outcome::Applied,
            _ => Outcome::Unknown,
        },
        Err(error) if proven_no_effect(&error) => match get() {
            Ok(value) if value == saved => Outcome::NoEffect,
            _ => Outcome::Unknown,
        },
        Err(_) => Outcome::Unknown,
    }
}

const fn report(step: Step, outcome: Outcome) -> StepReport {
    StepReport { step, outcome }
}

#[allow(clippy::cast_possible_truncation)]
const fn signal(number: libc::c_int) -> i16 {
    number as i16
}

/// Commands from the host to the owner thread.
enum Command {
    HandOff(u16, Sender<io::Result<()>>),
    SetLayout(XkbTuple, Sender<io::Result<()>>),
    Exit(Sender<Vec<StepReport>>),
}

/// The host's side of the owner thread.
pub struct OwnerHandle {
    commands: Sender<Command>,
    wake: OwnedFd,
    failed: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl OwnerHandle {
    /// Asks for `console` to be shown; see [`Owner::hand_off`].
    pub fn hand_off(&self, console: u16) -> io::Result<()> {
        let (reply, answer) = mpsc::channel();
        self.command(Command::HandOff(console, reply))?;
        answer
            .recv()
            .map_err(|_| io::Error::other("console owner gone"))?
    }

    /// Decodes with exactly `tuple` from now on; see [`Owner::set_layout`].
    pub fn set_layout(&self, tuple: XkbTuple) -> io::Result<()> {
        let (reply, answer) = mpsc::channel();
        self.command(Command::SetLayout(tuple, reply))?;
        answer
            .recv()
            .map_err(|_| io::Error::other("console owner gone"))?
    }

    /// Wakes the owner at once, after the host acknowledged a loss
    /// ([`InputWord::acknowledge_loss`]) or resolved a send
    /// (`end_send`, `fail_send`), so a pending generation opens without
    /// waiting for the next tick.
    pub fn wake(&self) {
        let _ = rustix::io::write(&self.wake, &[0]);
    }

    /// Whether the owner is invalid or its thread failed: the host must
    /// exit promptly (see the module documentation).
    pub fn failed(&self) -> bool {
        self.failed.load(Ordering::SeqCst)
    }

    /// Closes input, restores the console (§7) and ends the thread.
    pub fn exit(mut self) -> io::Result<Teardown> {
        self.stop()
    }

    fn stop(&mut self) -> io::Result<Teardown> {
        let Some(thread) = self.thread.take() else {
            return Ok(Teardown::from_reply(None));
        };
        let (reply, answer) = mpsc::channel();
        let sent = self.command(Command::Exit(reply));
        let restorations = answer.recv().ok();
        thread
            .join()
            .map_err(|_| io::Error::other("console owner panicked"))?;
        sent.map(|()| Teardown::from_reply(restorations))
    }

    fn command(&self, command: Command) -> io::Result<()> {
        self.commands
            .send(command)
            .map_err(|_| io::Error::other("console owner gone"))?;
        self.wake();
        Ok(())
    }
}

/// How the console was given back at exit (§7).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Teardown {
    /// The restorations reported by the owner, in order.
    pub restorations: Vec<StepReport>,
    /// Whether every restoration was applied and confirmed. False when the
    /// owner was invalid, stopped at an unconfirmed step, ended without
    /// answering or had already exited: the console state is then unknown.
    pub confirmed: bool,
}

impl Teardown {
    fn from_reply(reply: Option<Vec<StepReport>>) -> Self {
        // An exit always reports at least the input flush; an empty answer
        // comes from an invalid or already exited owner.
        let restorations = reply.unwrap_or_default();
        let confirmed = !restorations.is_empty()
            && restorations
                .iter()
                .all(|report| report.outcome == Outcome::Applied);
        Self {
            restorations,
            confirmed,
        }
    }
}

impl Drop for OwnerHandle {
    fn drop(&mut self) {
        let _ = self.stop();
    }
}

/// Runs an [`Owner`] on its own thread; control events go to `control`,
/// keys to `keys`. The release and acquire signals are registered before
/// the first acquisition sets `VT_PROCESS`; see the module documentation
/// for the single owner and the thread's failures.
///
/// # Errors
///
/// `AlreadyExists` when this process already has an owner; otherwise the
/// error of creating the pipes, registering the signals or the thread.
pub fn spawn<C, K, M>(
    console: C,
    keyboards: K,
    master: M,
    word: Arc<InputWord>,
    control: Sender<Event>,
    keys: SyncSender<Event>,
) -> io::Result<OwnerHandle>
where
    C: ConsoleOps + Send + 'static,
    K: KeyboardSet + Send + 'static,
    M: MasterOps + 'static,
{
    if OWNER_TAKEN
        .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
        .is_err()
    {
        return Err(io::Error::new(
            io::ErrorKind::AlreadyExists,
            "this process already owns a console",
        ));
    }
    let free = |error: io::Error| {
        OWNER_TAKEN.store(false, Ordering::SeqCst);
        error
    };
    let flags = PipeFlags::CLOEXEC | PipeFlags::NONBLOCK;
    let (release_read, release_write) =
        rustix::pipe::pipe_with(flags).map_err(|e| free(e.into()))?;
    let (acquire_read, acquire_write) =
        rustix::pipe::pipe_with(flags).map_err(|e| free(e.into()))?;
    let (wake_read, wake_write) = rustix::pipe::pipe_with(flags).map_err(|e| free(e.into()))?;
    let release_id =
        signal_hook::low_level::pipe::register(libc::SIGUSR1, release_write).map_err(free)?;
    let acquire_id = match signal_hook::low_level::pipe::register(libc::SIGUSR2, acquire_write) {
        Ok(id) => id,
        Err(error) => {
            let _ = signal_hook::low_level::unregister(release_id);
            return Err(free(error));
        }
    };
    let guard_word = Arc::clone(&word);
    let owner = Owner::new(console, keyboards, master, word, control, keys);
    let failed = owner.failed_flag();
    let guard_failed = Arc::clone(&failed);
    let (commands, received) = mpsc::channel();
    let spawned = thread::Builder::new()
        .name("manyui-kms-console".to_owned())
        .spawn(move || {
            let body = panic::catch_unwind(AssertUnwindSafe(move || {
                let mut owner = owner;
                owner.acquire();
                run(
                    &mut owner,
                    &release_read,
                    &acquire_read,
                    &wake_read,
                    &received,
                );
                owner.holds_vt_mode()
            }));
            match body {
                Ok(false) => {
                    let _ = signal_hook::low_level::unregister(release_id);
                    let _ = signal_hook::low_level::unregister(acquire_id);
                    OWNER_TAKEN.store(false, Ordering::SeqCst);
                }
                // VT_PROCESS may still be set: handlers and the single
                // owner stay (fail closed).
                Ok(true) => {}
                Err(_) => {
                    guard_word.close();
                    guard_failed.store(true, Ordering::SeqCst);
                }
            }
        });
    match spawned {
        Ok(thread) => Ok(OwnerHandle {
            commands,
            wake: wake_write,
            failed,
            thread: Some(thread),
        }),
        Err(error) => {
            let _ = signal_hook::low_level::unregister(release_id);
            let _ = signal_hook::low_level::unregister(acquire_id);
            Err(free(error))
        }
    }
}

/// The owner thread's loop, until exit.
fn run<C: ConsoleOps, K: KeyboardSet, M: MasterOps>(
    owner: &mut Owner<C, K, M>,
    release: &OwnedFd,
    acquire: &OwnedFd,
    wake: &OwnedFd,
    commands: &Receiver<Command>,
) {
    loop {
        if owner.host_gone() {
            owner.exit();
            return;
        }
        let timeout = owner.tick_interval().map(|interval| Timespec {
            tv_sec: i64::try_from(interval.as_secs()).unwrap_or(i64::MAX),
            tv_nsec: i64::from(interval.subsec_nanos()),
        });
        let ready = {
            let keyboards = owner.keyboards.fds();
            let mut fds = vec![
                PollFd::new(release, PollFlags::IN),
                PollFd::new(acquire, PollFlags::IN),
                PollFd::new(wake, PollFlags::IN),
            ];
            fds.extend(
                keyboards
                    .iter()
                    .map(|fd| PollFd::from_borrowed_fd(*fd, PollFlags::IN)),
            );
            match rustix::event::poll(&mut fds, timeout.as_ref()) {
                Ok(_) => Ok(Some((
                    !fds[0].revents().is_empty(),
                    !fds[1].revents().is_empty(),
                    !fds[2].revents().is_empty(),
                    fds[3..].iter().any(|fd| !fd.revents().is_empty()),
                ))),
                Err(rustix::io::Errno::INTR) => Ok(None),
                Err(error) => Err(error),
            }
        };
        let (released, acquired, woken, keys) = match ready {
            Ok(Some(ready)) => ready,
            Ok(None) => continue,
            Err(_) => {
                // The loop cannot wait any more: input closes for good and
                // the console is restored as at exit.
                owner.close_input(LossReason::Error);
                owner.exit();
                return;
            }
        };
        if released {
            drain(release);
            owner.on_release();
        }
        if acquired {
            drain(acquire);
            owner.on_acquire();
        }
        if woken {
            drain(wake);
        }
        loop {
            match commands.try_recv() {
                Ok(Command::HandOff(console, reply)) => {
                    let _ = reply.send(owner.hand_off(console));
                }
                Ok(Command::SetLayout(tuple, reply)) => {
                    let _ = reply.send(owner.set_layout(&tuple));
                }
                Ok(Command::Exit(reply)) => {
                    let _ = reply.send(owner.exit());
                    return;
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    owner.exit();
                    return;
                }
            }
        }
        if keys {
            owner.read_keys();
        }
        owner.tick();
    }
}

/// Empties a non-blocking pipe.
fn drain(fd: impl AsFd) {
    let mut buffer = [0_u8; 64];
    while matches!(rustix::io::read(&fd, &mut buffer), Ok(n) if n > 0) {}
}

/// Lets tests spawn again after one that left the owner taken on purpose.
#[cfg(test)]
fn free_owner_for_tests() {
    OWNER_TAKEN.store(false, Ordering::SeqCst);
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]
mod tests;
