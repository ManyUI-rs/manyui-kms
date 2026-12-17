//! The virtual-console owner (Installer `kms-input.md` §4 to §7).
//!
//! One thread owns the console: it alone opens and closes generations of
//! the [`InputWord`], applies and restores the console modes in order,
//! grabs and releases keyboards, drops and regains DRM master, and sends
//! [`Event`]s to the host through a bounded channel.
//!
//! The seams below let the order of steps, their outcomes and every
//! injected failure be tested with doubles; the real implementations are
//! [`Tty`](crate::sys::Tty), [`Keyboards`](crate::keyboard::Keyboards) and
//! the display's master handle.
//!
//! [`Owner`] is the synchronous step engine; [`spawn`] runs it on its own
//! thread, woken by the console's release and acquire signals (`SIGUSR1`,
//! `SIGUSR2` through `VT_PROCESS`), by keyboards and by [`OwnerHandle`].
//!
//! Each step is classified as in §4: a setter is confirmed by reading the
//! mode back. A setter that succeeds and reads back the target is
//! *applied*; one that fails and reads back the saved mode had *no
//! effect*; anything else is *unknown*. Unknown invalidates the context:
//! no guessed rollback, no reacquisition, and the console is left to the
//! NixOS recovery at exit.

use std::io;
use std::os::fd::{AsFd, BorrowedFd, OwnedFd};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, SyncSender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::Duration;

use manyui_kms_core::input::{
    Event, InputWord, Key, LossReason, Outcome, Stage, State, Step, StepReport,
};
use rustix::event::{PollFd, PollFlags, Timespec};
use rustix::pipe::PipeFlags;

use crate::sys::{KD_GRAPHICS, K_OFF, VT_ACKACQ, VT_PROCESS};

/// The console ioctls the owner needs, on its own virtual console.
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

/// The keyboards the owner grabs and reads.
pub trait KeyboardSet {
    /// Opens and grabs every keyboard. Any failure closes input: what was
    /// grabbed is released by the owner through [`KeyboardSet::release_all`].
    fn grab_all(&mut self) -> io::Result<()>;
    /// Releases every grab by closing the devices.
    fn release_all(&mut self) -> Outcome;
    /// Descriptors to poll: devices and the hotplug watch.
    fn fds(&self) -> Vec<BorrowedFd<'_>>;
    /// Reads what is ready. A keyboard plugged in is grabbed before any of
    /// its events is decoded. A keyboard that fails, cannot be grabbed or
    /// disappears ends the generation: `Err(LossReason::Keyboard)`.
    fn drain(&mut self, emit: &mut dyn FnMut(Key)) -> Result<(), LossReason>;
    /// Forgets modifier, dead-key and composition state.
    fn reset(&mut self);
    /// Decodes from now on with exactly `tuple` (the engine's mapping,
    /// I18N-003). On failure the previous decoding is kept and the error
    /// returned: the host then reports the layout as not applied.
    fn set_layout(&mut self, tuple: &crate::keyboard::XkbTuple) -> io::Result<()> {
        let _ = tuple;
        Err(io::Error::from(io::ErrorKind::Unsupported))
    }
}

/// DRM master, dropped while the console is away.
pub trait MasterOps: Send {
    /// `DRM_IOCTL_SET_MASTER`. A failure is taken to have had no effect
    /// (to be qualified on the pinned kernel).
    fn acquire(&self) -> io::Result<()>;
    /// `DRM_IOCTL_DROP_MASTER`. A failure is an unknown outcome: there is
    /// no read-back of master.
    fn release(&self) -> io::Result<()>;
}

/// How long the owner looks for a console change after acknowledging a
/// release: `ACK_TRIES` readings of `VT_GETSTATE`, `ACK_PAUSE` apart.
const ACK_TRIES: u32 = 20;
const ACK_PAUSE: Duration = Duration::from_millis(5);
/// While a generation waits for the host's send to resolve.
const OPEN_RETRY: Duration = Duration::from_millis(50);
/// While input is lost but this console is still in front.
const REACQUIRE_RETRY: Duration = Duration::from_secs(1);

/// Where the owner stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Nothing applied, no `VT_PROCESS`.
    Idle,
    /// Every acquisition step applied; a generation is open or waits for
    /// the host's send to resolve.
    Held,
    /// `VT_PROCESS` stays; the other modes are restored; input is closed.
    Away,
    /// An outcome was unknown: input stays closed for good.
    Invalid,
    /// Exit ran.
    Exited,
}

/// What acquisition changed, to be restored.
#[derive(Clone, Copy, Debug, Default)]
struct Saved {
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
    events: SyncSender<Event>,
    loss_pending: Arc<AtomicBool>,
    saved: Saved,
    phase: Phase,
    /// Acquisition is done but `open_next` was refused: the host's send of
    /// the previous generation is unresolved.
    open_pending: bool,
    /// Input was lost while this console stayed in front.
    reacquire_due: bool,
    dropped_keys: u64,
}

impl<C: ConsoleOps, K: KeyboardSet, M: MasterOps> Owner<C, K, M> {
    /// An owner that has applied nothing yet.
    pub fn new(
        console: C,
        keyboards: K,
        master: M,
        word: Arc<InputWord>,
        events: SyncSender<Event>,
    ) -> Self {
        Self {
            console,
            keyboards,
            master,
            word,
            events,
            loss_pending: Arc::new(AtomicBool::new(false)),
            saved: Saved::default(),
            phase: Phase::Idle,
            open_pending: false,
            reacquire_due: false,
            dropped_keys: 0,
        }
    }

    /// Set when a `Lost` event could not be queued (full or closed
    /// channel). The word was closed before; the host reads and clears it.
    pub fn loss_pending_flag(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.loss_pending)
    }

    /// Where the owner stands.
    pub const fn phase(&self) -> Phase {
        self.phase
    }

    /// Keys dropped because the channel was full.
    pub const fn dropped_keys(&self) -> u64 {
        self.dropped_keys
    }

    /// How soon [`Owner::tick`] has work, if at all.
    pub const fn tick_interval(&self) -> Option<Duration> {
        if self.open_pending {
            Some(OPEN_RETRY)
        } else if self.reacquire_due {
            Some(REACQUIRE_RETRY)
        } else {
            None
        }
    }

    /// §4: first acquisition, `VT_PROCESS` included. The signals must be
    /// registered before (see [`spawn`]).
    pub fn acquire(&mut self) {
        if self.phase == Phase::Idle {
            self.take(Stage::Acquisition, Vec::new());
        }
    }

    /// The console asks to be released (`relsig`): §5 for a switch.
    pub fn on_release(&mut self) {
        match self.phase {
            Phase::Held => self.lose(LossReason::SwitchedAway, true),
            // Nothing is held: the console is given away at once. Even an
            // invalid context acknowledges, so the person can reach the
            // text interface; giving the console away changes nothing of
            // what the owner holds.
            Phase::Away | Phase::Invalid => {
                let outcome = self.acknowledge_release();
                self.reacquire_due = self.phase == Phase::Away && outcome == Outcome::NoEffect;
            }
            Phase::Idle | Phase::Exited => {}
        }
    }

    /// The console was switched back to this one (`acqsig`): §6.
    pub fn on_acquire(&mut self) {
        if !matches!(self.phase, Phase::Away | Phase::Invalid | Phase::Held) {
            return;
        }
        let ack = match self.console.release_display(VT_ACKACQ) {
            Ok(()) if self.is_front() => Outcome::Applied,
            // The switch happened before the signal: being in front, the
            // owner may go on even though the acknowledgement was refused.
            Err(_) if self.is_front() => Outcome::NoEffect,
            _ => Outcome::Unknown,
        };
        let steps = vec![report(Step::Acknowledge, ack)];
        if self.phase != Phase::Away {
            return;
        }
        if ack == Outcome::Unknown {
            self.phase = Phase::Invalid;
            self.send(Event::Error {
                stage: Stage::Return,
                steps,
                restorations: Vec::new(),
            });
            return;
        }
        self.reacquire_due = false;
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

    /// Decodes with exactly `tuple` from now on; see
    /// [`KeyboardSet::set_layout`].
    pub fn set_layout(&mut self, tuple: &crate::keyboard::XkbTuple) -> io::Result<()> {
        self.keyboards.set_layout(tuple)
    }

    /// Reads ready keyboards and sends each key tagged with the generation
    /// open at that instant. Keys read while no generation is open are
    /// dropped. A full channel drops the key and never blocks the owner.
    pub fn read_keys(&mut self) {
        let word = &self.word;
        let events = &self.events;
        let mut dropped = 0;
        let result = self.keyboards.drain(&mut |key| {
            if let State::Open(generation) = word.state() {
                if events.try_send(Event::Key { generation, key }).is_err() {
                    dropped += 1;
                }
            }
        });
        self.dropped_keys += dropped;
        if let Err(reason) = result {
            if self.phase == Phase::Held {
                self.lose(reason, false);
            }
        }
    }

    /// Opens the generation that waited for the host's send to resolve, or
    /// takes input again after a loss that left this console in front.
    pub fn tick(&mut self) {
        if self.phase == Phase::Held && self.open_pending {
            if let Some(generation) = self.word.open_next() {
                self.open_pending = false;
                self.send(Event::Acquired(generation));
            }
        }
        if self.phase == Phase::Away && self.reacquire_due && self.is_front() {
            self.reacquire_due = false;
            self.take(Stage::Return, Vec::new());
        }
    }

    /// §7: closes input and restores, in reverse order, what is still
    /// applied, `VT_SETMODE` last. With an invalid context nothing is
    /// restored: the console is left to the NixOS recovery.
    pub fn exit(&mut self) -> Vec<StepReport> {
        if self.phase == Phase::Exited {
            return Vec::new();
        }
        self.close_input(LossReason::Exit);
        let restorations = if self.phase == Phase::Invalid {
            Vec::new()
        } else {
            self.restore(true)
        };
        self.phase = Phase::Exited;
        restorations
    }

    /// Whether `VT_PROCESS` is still set by this owner (the signal
    /// handlers must then stay).
    pub const fn holds_vt_mode(&self) -> bool {
        self.saved.vt.is_some()
    }

    /// The acquisition steps of §4 (§6 without `VT_SETMODE`).
    fn take(&mut self, stage: Stage, mut steps: Vec<StepReport>) {
        if stage == Stage::Acquisition {
            let saved = match self.console.vt_mode() {
                Ok(mode) => mode,
                Err(_) => {
                    steps.push(report(Step::VtProcess, Outcome::NoEffect));
                    return self.failed(stage, steps, Outcome::NoEffect, false);
                }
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
            Err(_) => Outcome::NoEffect,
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

        // Whatever was grabbed before a failure is released by restore.
        self.saved.grabbed = true;
        let outcome = match self.keyboards.grab_all() {
            Ok(()) => Outcome::Applied,
            Err(_) => Outcome::NoEffect,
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
        self.keyboards.reset();
        match self.word.open_next() {
            Some(generation) => {
                self.open_pending = false;
                self.send(Event::Acquired(generation));
            }
            // A send of the previous generation is unresolved: open once
            // it is (tick or wake).
            None => self.open_pending = true,
        }
        if stage == Stage::Return {
            self.send(Event::Redraw);
        }
    }

    /// A step failed or ended unknown during `stage`.
    fn failed(&mut self, stage: Stage, steps: Vec<StepReport>, outcome: Outcome, wait: bool) {
        if outcome == Outcome::Unknown {
            self.phase = Phase::Invalid;
            self.send(Event::Error {
                stage,
                steps,
                restorations: Vec::new(),
            });
            return;
        }
        // `VT_PROCESS` stays when waiting for the console, and always on a
        // return: it is how the owner learns of the next one.
        let keep_vt = wait || stage != Stage::Acquisition;
        let restorations = self.restore(!keep_vt);
        if restorations.iter().any(|r| r.outcome != Outcome::Applied) {
            self.phase = Phase::Invalid;
        } else if self.saved.vt.is_some() {
            self.phase = Phase::Away;
        } else {
            self.phase = Phase::Idle;
        }
        self.send(Event::Error {
            stage,
            steps,
            restorations,
        });
    }

    /// §5: input closes first, then grabs, keyboard mode, master and display
    /// mode are restored, then a switch is acknowledged.
    fn lose(&mut self, reason: LossReason, switch: bool) {
        self.close_input(reason);
        let mut restorations = self.restore(false);
        let restored = restorations.iter().all(|r| r.outcome == Outcome::Applied);
        let mut ack = Outcome::NotAttempted;
        if switch {
            ack = self.acknowledge_release();
            restorations.push(report(Step::Acknowledge, ack));
        }
        if !restored || ack == Outcome::Unknown {
            self.phase = Phase::Invalid;
            self.send(Event::Error {
                stage: Stage::Loss,
                steps: vec![report(Step::Release, Outcome::Applied)],
                restorations,
            });
            return;
        }
        self.phase = Phase::Away;
        // Still in front: a keyboard loss, or a release the kernel refused.
        self.reacquire_due = !switch || ack == Outcome::NoEffect;
    }

    /// Closes the word, then reports the loss of the generation it closed.
    fn close_input(&mut self, reason: LossReason) {
        self.open_pending = false;
        if let Some(generation) = self.word.close() {
            let lost = Event::Lost { generation, reason };
            if self.events.try_send(lost).is_err() {
                self.loss_pending.store(true, Ordering::SeqCst);
            }
        }
        self.keyboards.reset();
    }

    /// Restores, in reverse order of acquisition, what is applied. Every
    /// restoration is attempted and reported, independently.
    fn restore(&mut self, include_vt: bool) -> Vec<StepReport> {
        let mut done = Vec::new();
        if self.saved.grabbed {
            self.saved.grabbed = false;
            done.push(report(Step::Grab, self.keyboards.release_all()));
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
        }
        if self.saved.master {
            self.saved.master = false;
            let outcome = match self.master.release() {
                Ok(()) => Outcome::Applied,
                Err(_) => Outcome::Unknown,
            };
            done.push(report(Step::DrmMaster, outcome));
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
        }
        if include_vt {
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
            }
        }
        done
    }

    /// `VT_RELDISP` 1, confirmed by another console in front within a
    /// bounded time.
    fn acknowledge_release(&self) -> Outcome {
        let own = self.console.number();
        match self.console.release_display(1) {
            Ok(()) => {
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
            Err(_) if self.is_front() => Outcome::NoEffect,
            Err(_) => Outcome::Unknown,
        }
    }

    fn is_front(&self) -> bool {
        self.console
            .active()
            .is_ok_and(|active| active == self.console.number())
    }

    fn send(&self, event: Event) {
        // Acquired, Error and Redraw may be lost on a full channel; the
        // host can read the word. Lost is flagged in `close_input`.
        let _ = self.events.try_send(event);
    }
}

/// A setter confirmed by reading back (§4).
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
        Err(_) => match get() {
            Ok(value) if value == saved => Outcome::NoEffect,
            _ => Outcome::Unknown,
        },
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
    SetLayout(crate::keyboard::XkbTuple, Sender<io::Result<()>>),
    Exit(Sender<Vec<StepReport>>),
}

/// The host's side of the owner thread.
pub struct OwnerHandle {
    commands: Sender<Command>,
    wake: OwnedFd,
    loss_pending: Arc<AtomicBool>,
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

    /// Decodes with exactly `tuple` from now on; see
    /// [`KeyboardSet::set_layout`].
    pub fn set_layout(&self, tuple: crate::keyboard::XkbTuple) -> io::Result<()> {
        let (reply, answer) = mpsc::channel();
        self.command(Command::SetLayout(tuple, reply))?;
        answer
            .recv()
            .map_err(|_| io::Error::other("console owner gone"))?
    }

    /// Wakes the owner at once, for instance after the host resolved a send
    /// (`InputWord::end_send` or `fail_send`), so a pending generation opens
    /// without waiting for the next tick.
    pub fn wake(&self) {
        let _ = rustix::io::write(&self.wake, &[0]);
    }

    /// Reads and clears the flag set when a `Lost` event could not be
    /// queued.
    pub fn take_loss_pending(&self) -> bool {
        self.loss_pending.swap(false, Ordering::SeqCst)
    }

    /// Closes input, restores the console (§7) and ends the thread.
    pub fn exit(mut self) -> io::Result<Vec<StepReport>> {
        self.stop()
    }

    fn stop(&mut self) -> io::Result<Vec<StepReport>> {
        let Some(thread) = self.thread.take() else {
            return Ok(Vec::new());
        };
        let (reply, answer) = mpsc::channel();
        let sent = self.command(Command::Exit(reply));
        let restorations = answer.recv().unwrap_or_default();
        thread
            .join()
            .map_err(|_| io::Error::other("console owner panicked"))?;
        sent.map(|()| restorations)
    }

    fn command(&self, command: Command) -> io::Result<()> {
        self.commands
            .send(command)
            .map_err(|_| io::Error::other("console owner gone"))?;
        self.wake();
        Ok(())
    }
}

impl Drop for OwnerHandle {
    fn drop(&mut self) {
        let _ = self.stop();
    }
}

/// Runs an [`Owner`] on its own thread. The release and acquire signals
/// are registered before the first acquisition sets `VT_PROCESS`; they stay
/// registered while `VT_PROCESS` does, since their default action would end
/// the process.
pub fn spawn<C, K, M>(
    console: C,
    keyboards: K,
    master: M,
    word: Arc<InputWord>,
    events: SyncSender<Event>,
) -> io::Result<OwnerHandle>
where
    C: ConsoleOps + Send + 'static,
    K: KeyboardSet + Send + 'static,
    M: MasterOps + 'static,
{
    let flags = PipeFlags::CLOEXEC | PipeFlags::NONBLOCK;
    let (release_read, release_write) = rustix::pipe::pipe_with(flags)?;
    let (acquire_read, acquire_write) = rustix::pipe::pipe_with(flags)?;
    let (wake_read, wake_write) = rustix::pipe::pipe_with(flags)?;
    let release_id = signal_hook::low_level::pipe::register(libc::SIGUSR1, release_write)?;
    let acquire_id = match signal_hook::low_level::pipe::register(libc::SIGUSR2, acquire_write) {
        Ok(id) => id,
        Err(error) => {
            let _ = signal_hook::low_level::unregister(release_id);
            return Err(error);
        }
    };
    let owner = Owner::new(console, keyboards, master, word, events);
    let loss_pending = owner.loss_pending_flag();
    let (commands, received) = mpsc::channel();
    let thread = thread::Builder::new()
        .name("manyui-kms-console".to_owned())
        .spawn(move || {
            let mut owner = owner;
            owner.acquire();
            run(
                &mut owner,
                &release_read,
                &acquire_read,
                &wake_read,
                &received,
            );
            if !owner.holds_vt_mode() {
                let _ = signal_hook::low_level::unregister(release_id);
                let _ = signal_hook::low_level::unregister(acquire_id);
            }
        })?;
    Ok(OwnerHandle {
        commands,
        wake: wake_write,
        loss_pending,
        thread: Some(thread),
    })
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

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]
mod tests;
