//! The console owner against doubles: the order of steps, their outcomes
//! and injected failures (Installer `kms-input.md` §10, as far as doubles
//! go; the real kernel's behaviour is qualified in a VM).

use std::collections::HashMap;
use std::sync::mpsc::{channel, sync_channel, Receiver};
use std::sync::{Arc, Mutex};

use super::*;
use manyui_kms_core::input::{Generation, SendEnd};

type Log = Arc<Mutex<Vec<String>>>;

/// Tests that spawn an owner run one at a time: one owner per process.
static SPAWNS: Mutex<()> = Mutex::new(());

/// How a fake setter misbehaves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    /// Fails without effect, with an errno proving it (`EINVAL`).
    Refuse,
    /// Takes effect, then reports an error.
    EffectThenError,
    /// Succeeds, but the read-back shows the old value.
    LostReadBack,
}

#[derive(Debug)]
struct Console {
    vt: VtMode,
    display: i32,
    keyboard: i32,
    active: u16,
    /// Console the next release switches to.
    next: u16,
    quiet: bool,
    faults: HashMap<&'static str, Fault>,
}

#[derive(Clone)]
struct FakeConsole {
    state: Arc<Mutex<Console>>,
    log: Log,
}

const AUTO: VtMode = VtMode {
    mode: 0,
    waitv: 0,
    relsig: 0,
    acqsig: 0,
    frsig: 0,
};
const KD_TEXT: i32 = 0;
const K_UNICODE: i32 = 3;

fn einval() -> io::Error {
    io::Error::from_raw_os_error(libc::EINVAL)
}

impl FakeConsole {
    fn new(log: &Log) -> Self {
        Self {
            state: Arc::new(Mutex::new(Console {
                vt: AUTO,
                display: KD_TEXT,
                keyboard: K_UNICODE,
                active: 1,
                next: 2,
                quiet: false,
                faults: HashMap::new(),
            })),
            log: Arc::clone(log),
        }
    }

    fn fault(&self, setter: &'static str, fault: Fault) {
        self.state.lock().unwrap().faults.insert(setter, fault);
    }

    fn active_now(&self) -> u16 {
        self.state.lock().unwrap().active
    }
    fn set_active(&self, console: u16) {
        self.state.lock().unwrap().active = console;
    }

    fn snapshot(&self) -> (VtMode, i32, i32, bool) {
        let state = self.state.lock().unwrap();
        (state.vt, state.display, state.keyboard, state.quiet)
    }

    fn set<T: Copy>(
        &self,
        name: &'static str,
        value: T,
        field: impl FnOnce(&mut Console) -> &mut T,
        shown: String,
    ) -> io::Result<()> {
        self.log.lock().unwrap().push(format!("{name} {shown}"));
        let mut state = self.state.lock().unwrap();
        let fault = state.faults.get(name).copied();
        match fault {
            None => {
                *field(&mut state) = value;
                Ok(())
            }
            Some(Fault::Refuse) => Err(einval()),
            Some(Fault::EffectThenError) => {
                *field(&mut state) = value;
                Err(einval())
            }
            Some(Fault::LostReadBack) => Ok(()),
        }
    }

    fn simple(&self, name: &'static str) -> io::Result<()> {
        self.log.lock().unwrap().push(name.to_owned());
        if self.state.lock().unwrap().faults.contains_key(name) {
            Err(io::Error::from_raw_os_error(libc::EIO))
        } else {
            Ok(())
        }
    }
}

impl ConsoleOps for FakeConsole {
    fn vt_mode(&self) -> io::Result<VtMode> {
        Ok(self.state.lock().unwrap().vt)
    }
    fn set_vt_mode(&self, mode: VtMode) -> io::Result<()> {
        self.set("vt", mode, |s| &mut s.vt, format!("{}", mode.mode))
    }
    fn display_mode(&self) -> io::Result<i32> {
        Ok(self.state.lock().unwrap().display)
    }
    fn set_display_mode(&self, mode: i32) -> io::Result<()> {
        self.set("display", mode, |s| &mut s.display, mode.to_string())
    }
    fn keyboard_mode(&self) -> io::Result<i32> {
        Ok(self.state.lock().unwrap().keyboard)
    }
    fn set_keyboard_mode(&self, mode: i32) -> io::Result<()> {
        self.set("keyboard", mode, |s| &mut s.keyboard, mode.to_string())
    }
    fn release_display(&self, value: i32) -> io::Result<()> {
        self.log.lock().unwrap().push(format!("reldisp {value}"));
        let mut state = self.state.lock().unwrap();
        if state.faults.contains_key("reldisp") {
            return Err(einval());
        }
        if value == 1 {
            state.active = state.next;
        }
        Ok(())
    }
    fn active(&self) -> io::Result<u16> {
        Ok(self.state.lock().unwrap().active)
    }
    fn activate(&self, console: u16) -> io::Result<()> {
        self.log.lock().unwrap().push(format!("activate {console}"));
        self.state.lock().unwrap().next = console;
        Ok(())
    }
    fn number(&self) -> u16 {
        1
    }
    fn quiet_input(&self) -> io::Result<()> {
        self.simple("quiet")?;
        self.state.lock().unwrap().quiet = true;
        Ok(())
    }
    fn flush_input(&self) -> io::Result<()> {
        self.simple("flush")
    }
    fn restore_input(&self) -> io::Result<()> {
        self.simple("unquiet")?;
        self.state.lock().unwrap().quiet = false;
        Ok(())
    }
}

/// What a fake grab does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Grab {
    Works,
    /// The first EVIOCGRAB is refused with EBUSY.
    Busy,
    /// One keyboard grabbed, the second refused.
    Partial,
    /// Panics, as a broken double.
    Panic,
}

struct FakeKeyboards {
    log: Log,
    grab: Grab,
    /// Queued on the devices: discarded by the barrier of `grab_all`.
    queued: Vec<Key>,
    keys: Vec<Key>,
    fail_after_keys: Option<LossReason>,
    layout: String,
    /// Pointer events ready, read after the keys.
    pointer: Vec<Pointer>,
}

impl FakeKeyboards {
    fn new(log: &Log) -> Self {
        Self {
            log: Arc::clone(log),
            grab: Grab::Works,
            queued: Vec::new(),
            keys: Vec::new(),
            fail_after_keys: None,
            layout: "us".to_owned(),
            pointer: Vec::new(),
        }
    }
}

impl KeyboardSet for FakeKeyboards {
    fn grab_all(&mut self) -> Result<(), GrabFailure> {
        self.log.lock().unwrap().push("grab".to_owned());
        match self.grab {
            Grab::Works => {
                // The barrier.
                self.queued.clear();
                Ok(())
            }
            Grab::Busy => Err(GrabFailure {
                error: io::Error::from_raw_os_error(libc::EBUSY),
                grabbed: 0,
                at_grab: true,
            }),
            Grab::Partial => Err(GrabFailure {
                error: io::Error::from_raw_os_error(libc::EBUSY),
                grabbed: 1,
                at_grab: true,
            }),
            Grab::Panic => panic!("broken keyboard double"),
        }
    }
    fn release_all(&mut self) -> Outcome {
        self.log.lock().unwrap().push("ungrab".to_owned());
        Outcome::Applied
    }
    fn fds(&self) -> Vec<BorrowedFd<'_>> {
        Vec::new()
    }
    fn drain(&mut self, emit: &mut dyn FnMut(Key)) -> Result<(), LossReason> {
        for key in self.queued.drain(..).chain(self.keys.drain(..)) {
            emit(key);
        }
        self.fail_after_keys.take().map_or(Ok(()), Err)
    }
    fn reset(&mut self) {
        self.log.lock().unwrap().push("reset".to_owned());
    }
    fn set_layout(&mut self, tuple: &XkbTuple) -> io::Result<()> {
        self.log
            .lock()
            .unwrap()
            .push(format!("layout {}", tuple.layout));
        if tuple.layout == "zz" {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "no such"));
        }
        self.layout.clone_from(&tuple.layout);
        Ok(())
    }
    fn drain_pointer(&mut self, emit: &mut dyn FnMut(Pointer)) {
        for event in self.pointer.drain(..) {
            emit(event);
        }
    }
}

struct FakeMaster {
    log: Log,
    refuse: Option<i32>,
    release_fails: Arc<Mutex<bool>>,
}

impl MasterOps for FakeMaster {
    fn acquire(&self) -> io::Result<()> {
        self.log.lock().unwrap().push("master".to_owned());
        match self.refuse {
            Some(errno) => Err(io::Error::from_raw_os_error(errno)),
            None => Ok(()),
        }
    }
    fn release(&self) -> io::Result<()> {
        self.log.lock().unwrap().push("unmaster".to_owned());
        if *self.release_fails.lock().unwrap() {
            Err(io::Error::from_raw_os_error(libc::EIO))
        } else {
            Ok(())
        }
    }
}

struct Rig {
    owner: Owner<FakeConsole, FakeKeyboards, FakeMaster>,
    console: FakeConsole,
    word: Arc<InputWord>,
    control: Receiver<Event>,
    keys: Receiver<Event>,
    release_fails: Arc<Mutex<bool>>,
    log: Log,
}

fn rig_with(capacity: usize, setup: impl FnOnce(&FakeConsole)) -> Rig {
    let log = Log::default();
    let console = FakeConsole::new(&log);
    setup(&console);
    let word = Arc::new(InputWord::new());
    let (control_sender, control) = channel();
    let (key_sender, keys) = sync_channel(capacity);
    let release_fails = Arc::new(Mutex::new(false));
    let owner = Owner::new(
        console.clone(),
        FakeKeyboards::new(&log),
        FakeMaster {
            log: Arc::clone(&log),
            refuse: None,
            release_fails: Arc::clone(&release_fails),
        },
        Arc::clone(&word),
        control_sender,
        key_sender,
    );
    Rig {
        owner,
        console,
        word,
        control,
        keys,
        release_fails,
        log,
    }
}

fn rig() -> Rig {
    rig_with(16, |_| {})
}

impl Rig {
    fn log(&self) -> Vec<String> {
        std::mem::take(&mut *self.log.lock().unwrap())
    }
    fn events(&self) -> Vec<Event> {
        self.control.try_iter().collect()
    }
    fn keys(&self) -> Vec<Key> {
        self.keys
            .try_iter()
            .map(|e| match e {
                Event::Key { key, .. } => key,
                other => panic!("not a key: {other:?}"),
            })
            .collect()
    }
    fn acquired(&mut self) -> Generation {
        self.owner.acquire();
        let events = self.events();
        let Some(Event::Acquired(generation)) = events.first() else {
            panic!("not acquired: {events:?}");
        };
        self.log();
        *generation
    }
    /// The host handles the loss of `g`.
    fn acknowledge(&mut self, g: Generation) {
        self.word.acknowledge_loss(g);
        self.owner.tick();
    }
}

fn acquired_in(events: &[Event]) -> Option<Generation> {
    events.iter().find_map(|e| match e {
        Event::Acquired(g) => Some(*g),
        _ => None,
    })
}

/// The steps and restorations of an error event, as pairs.
type Reports = Vec<(Step, Outcome)>;

fn steps(event: &Event) -> (Stage, Reports, Reports) {
    let Event::Error {
        stage,
        steps,
        restorations,
    } = event
    else {
        panic!("not an error: {event:?}");
    };
    let pairs = |list: &[StepReport]| list.iter().map(|r| (r.step, r.outcome)).collect();
    (*stage, pairs(steps), pairs(restorations))
}

#[test]
fn acquisition_applies_the_steps_in_order_and_opens_the_first_generation() {
    let mut rig = rig();
    rig.owner.acquire();
    assert_eq!(
        rig.log(),
        [
            "quiet",
            "vt 1",
            "display 1",
            "master",
            "keyboard 4",
            "grab",
            "reset"
        ]
    );
    let events = rig.events();
    let [Event::Acquired(generation)] = events.as_slice() else {
        panic!("{events:?}");
    };
    assert!(rig.word.admits(*generation));
    assert_eq!(rig.owner.phase(), Phase::Held);
    let (vt, display, keyboard, quiet) = rig.console.snapshot();
    assert_eq!(
        (vt.mode, vt.relsig, vt.acqsig),
        (1, signal(libc::SIGUSR1), signal(libc::SIGUSR2))
    );
    assert_eq!((display, keyboard, quiet), (KD_GRAPHICS, K_OFF, true));
}

#[test]
fn a_refused_step_rolls_back_the_confirmed_ones_in_reverse_order() {
    let mut rig = rig_with(16, |console| console.fault("keyboard", Fault::Refuse));
    rig.owner.acquire();
    assert_eq!(
        rig.log(),
        [
            "quiet",
            "vt 1",
            "display 1",
            "master",
            "keyboard 4",
            "unmaster",
            "display 0",
            "vt 0",
            "unquiet"
        ]
    );
    let events = rig.events();
    let (stage, steps, restorations) = steps(&events[0]);
    assert_eq!(stage, Stage::Acquisition);
    assert_eq!(
        steps,
        [
            (Step::Termios, Outcome::Applied),
            (Step::VtProcess, Outcome::Applied),
            (Step::DisplayMode, Outcome::Applied),
            (Step::DrmMaster, Outcome::Applied),
            (Step::KeyboardMode, Outcome::NoEffect),
        ]
    );
    assert_eq!(
        restorations,
        [
            (Step::DrmMaster, Outcome::Applied),
            (Step::DisplayMode, Outcome::Applied),
            (Step::VtProcess, Outcome::Applied),
            (Step::Termios, Outcome::Applied),
        ]
    );
    assert_eq!(rig.console.snapshot(), (AUTO, KD_TEXT, K_UNICODE, false));
    assert_eq!(rig.owner.phase(), Phase::Idle);
    assert!(!rig.owner.holds_vt_mode());
}

#[test]
fn a_first_grab_refused_with_ebusy_has_no_effect() {
    let mut rig = rig();
    rig.owner.keyboards.grab = Grab::Busy;
    rig.owner.acquire();
    let log = rig.log();
    assert_eq!(
        &log[5..],
        [
            "grab",
            "ungrab",
            "keyboard 3",
            "unmaster",
            "display 0",
            "vt 0",
            "unquiet"
        ]
    );
    let events = rig.events();
    let (_, steps, _) = steps(&events[0]);
    assert_eq!(steps.last(), Some(&(Step::Grab, Outcome::NoEffect)));
    assert!(matches!(rig.word.state(), State::Closed { .. }));
}

#[test]
fn a_partial_grab_is_no_effect_only_once_released() {
    let mut rig = rig();
    rig.owner.keyboards.grab = Grab::Partial;
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, _) = steps(&events[0]);
    assert_eq!(steps.last(), Some(&(Step::Grab, Outcome::NoEffect)));
    assert_eq!(rig.owner.phase(), Phase::Idle);
}

#[test]
fn a_master_refused_with_an_unproven_error_is_unknown() {
    let mut rig = rig();
    rig.owner.master.refuse = Some(libc::EIO);
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, restorations) = steps(&events[0]);
    assert_eq!(steps.last(), Some(&(Step::DrmMaster, Outcome::Unknown)));
    assert!(restorations.is_empty());
    assert_eq!(rig.owner.phase(), Phase::Invalid);
    assert!(rig.owner.failed_flag().load(Ordering::SeqCst));
}

#[test]
fn a_master_refused_with_ebusy_has_no_effect() {
    let mut rig = rig();
    rig.owner.master.refuse = Some(libc::EBUSY);
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, _) = steps(&events[0]);
    assert_eq!(steps.last(), Some(&(Step::DrmMaster, Outcome::NoEffect)));
    assert_eq!(rig.owner.phase(), Phase::Idle);
}

#[test]
fn an_error_after_an_effect_is_unknown_and_invalidates_the_context() {
    let mut rig = rig_with(16, |console| {
        console.fault("display", Fault::EffectThenError);
    });
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, restorations) = steps(&events[0]);
    assert_eq!(steps.last(), Some(&(Step::DisplayMode, Outcome::Unknown)));
    assert!(restorations.is_empty(), "no guessed rollback");
    assert_eq!(rig.owner.phase(), Phase::Invalid);
    rig.log();
    // No reacquisition, and nothing restored at exit.
    rig.owner.on_acquire();
    rig.owner.tick();
    assert!(rig.owner.exit().is_empty());
    assert_eq!(rig.log(), ["reset"]);
    assert!(matches!(rig.word.state(), State::Closed { .. }));
}

#[test]
fn a_read_back_that_does_not_match_is_unknown() {
    let mut rig = rig_with(16, |console| console.fault("vt", Fault::LostReadBack));
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, _) = steps(&events[0]);
    assert_eq!(
        steps,
        [
            (Step::Termios, Outcome::Applied),
            (Step::VtProcess, Outcome::Unknown)
        ]
    );
    assert_eq!(rig.owner.phase(), Phase::Invalid);
}

#[test]
fn a_switch_away_closes_input_first_then_restores_and_acknowledges() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.on_release();
    assert_eq!(
        rig.log(),
        [
            "reset",
            "ungrab",
            "keyboard 3",
            "unmaster",
            "display 0",
            "reldisp 1"
        ]
    );
    assert_eq!(
        rig.events(),
        [Event::Lost {
            generation: g,
            reason: LossReason::SwitchedAway
        }]
    );
    assert!(!rig.word.admits(g));
    // VT_PROCESS and the quiet termios stay during the absence.
    let (vt, _, _, quiet) = rig.console.snapshot();
    assert_eq!((vt.mode, quiet), (1, true));
    assert_eq!(rig.owner.phase(), Phase::Away);
    assert!(rig.owner.tick_interval().is_none(), "no retake on a timer");
}

#[test]
fn an_unknown_restoration_during_a_loss_never_acknowledges_the_switch() {
    let mut rig = rig();
    rig.acquired();
    *rig.release_fails.lock().unwrap() = true;
    rig.owner.on_release();
    let log = rig.log();
    assert!(!log.iter().any(|e| e == "reldisp 1"), "{log:?}");
    let events = rig.events();
    let (stage, _, restorations) = steps(&events[1]);
    assert_eq!(stage, Stage::Loss);
    assert!(restorations.contains(&(Step::DrmMaster, Outcome::Unknown)));
    assert_eq!(rig.owner.phase(), Phase::Invalid);
    assert!(rig.owner.failed_flag().load(Ordering::SeqCst));
    // Already invalid, a later release is acknowledged as a bridge while
    // the host exits; there is no readmission.
    rig.owner.on_release();
    assert_eq!(rig.log(), ["reldisp 1"]);
    rig.console.set_active(1);
    rig.owner.on_acquire();
    rig.owner.tick();
    assert!(acquired_in(&rig.events()).is_none());
    assert!(matches!(rig.word.state(), State::Closed { .. }));
}

#[test]
fn a_refused_release_acknowledgement_invalidates() {
    let mut rig = rig();
    rig.acquired();
    rig.console.fault("reldisp", Fault::Refuse);
    rig.owner.on_release();
    assert_eq!(rig.owner.phase(), Phase::Invalid);
}

#[test]
fn an_acquisition_acknowledgement_error_invalidates() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.on_release();
    rig.console.set_active(1);
    rig.console.fault("reldisp", Fault::Refuse);
    rig.events();
    rig.owner.on_acquire();
    let events = rig.events();
    let (stage, steps, _) = steps(&events[0]);
    assert_eq!(stage, Stage::Return);
    assert_eq!(steps, [(Step::Acknowledge, Outcome::Unknown)]);
    assert_eq!(rig.owner.phase(), Phase::Invalid);
}

#[test]
fn a_return_waits_for_the_hosts_acknowledgement() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.on_release();
    rig.events();
    rig.log();
    rig.console.set_active(1);
    rig.owner.on_acquire();
    assert_eq!(
        rig.log(),
        [
            "reldisp 2",
            "flush",
            "display 1",
            "master",
            "keyboard 4",
            "grab",
            "reset"
        ]
    );
    assert_eq!(rig.events(), [Event::Redraw], "no Acquired before the ack");
    assert!(rig.owner.tick_interval().is_some());
    rig.acknowledge(g);
    let next = acquired_in(&rig.events()).unwrap();
    assert!(next > g);
    assert!(!rig.word.admits(g));
    assert!(rig.word.admits(next));
    assert!(!rig.word.begin_send(g), "a late commit of g is refused");
}

#[test]
fn a_host_that_never_acknowledges_gets_no_generation_and_no_keys() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.on_release();
    rig.console.set_active(1);
    rig.owner.on_acquire();
    for _ in 0..5 {
        rig.owner.tick();
    }
    rig.owner.keyboards.keys = vec![Key::Enter];
    rig.owner.read_keys();
    assert!(acquired_in(&rig.events()).is_none());
    assert!(rig.keys().is_empty());
}

#[test]
fn a_fast_return_before_the_acknowledgement_opens_once_acknowledged() {
    let mut rig = rig();
    let g = rig.acquired();
    // Away and back before the host has handled the loss.
    rig.owner.on_release();
    rig.console.set_active(1);
    rig.owner.on_acquire();
    rig.owner.on_release();
    rig.console.set_active(1);
    rig.owner.on_acquire();
    assert!(acquired_in(&rig.events()).is_none());
    rig.acknowledge(g);
    let next = acquired_in(&rig.events()).unwrap();
    assert!(next > g);
}

#[test]
fn keys_carry_the_open_generation_and_none_pass_while_closed() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.keyboards.keys = vec![Key::Char('a'), Key::Enter];
    rig.owner.read_keys();
    assert_eq!(rig.keys(), [Key::Char('a'), Key::Enter]);
    assert!(rig.word.admits(g));
    rig.owner.on_release();
    rig.owner.keyboards.keys = vec![Key::Char('b')];
    rig.owner.read_keys();
    assert!(rig.keys().is_empty());
}

#[test]
fn keys_queued_before_the_grab_never_become_keys() {
    let mut rig = rig();
    rig.owner.keyboards.queued = vec![Key::Enter];
    rig.acquired();
    rig.owner.read_keys();
    assert!(rig.keys().is_empty());
}

#[test]
fn a_full_or_closed_key_channel_drops_keys_but_never_control_events() {
    let mut rig = rig_with(1, |_| {});
    let g = rig.acquired();
    rig.owner.keyboards.keys = vec![Key::Char('a'), Key::Char('b'), Key::Char('c')];
    rig.owner.read_keys();
    assert_eq!(rig.owner.dropped_keys(), 2);
    rig.owner.on_release();
    assert_eq!(
        rig.events(),
        [Event::Lost {
            generation: g,
            reason: LossReason::SwitchedAway
        }],
        "a full key channel never holds back a loss"
    );
    let Rig {
        mut owner,
        keys,
        control,
        ..
    } = rig;
    drop(keys);
    owner.console.set_active(1);
    owner.on_acquire();
    owner.keyboards.keys = vec![Key::Char('d')];
    owner.read_keys();
    assert!(!owner.host_gone(), "only the control channel tells");
    assert!(control.try_iter().any(|e| e == Event::Redraw));
}

#[test]
fn a_closed_control_channel_means_the_host_is_gone() {
    let Rig {
        mut owner, control, ..
    } = rig();
    drop(control);
    owner.acquire();
    assert!(owner.host_gone());
}

#[test]
fn an_unresolved_send_keeps_the_next_generation_closed_until_it_ends() {
    let mut rig = rig();
    let g = rig.acquired();
    assert!(rig.word.begin_send(g));
    rig.owner.on_release();
    rig.events();
    rig.console.set_active(1);
    rig.owner.on_acquire();
    rig.word.acknowledge_loss(g);
    rig.owner.tick();
    assert_eq!(rig.events(), [Event::Redraw], "no Acquired while sending");
    assert_eq!(rig.word.end_send(g), SendEnd::InFlightAtLoss);
    rig.owner.tick();
    let next = acquired_in(&rig.events()).unwrap();
    assert!(next > g);
    assert!(rig.owner.tick_interval().is_none());
}

#[test]
fn a_keyboard_loss_restores_and_retakes_after_the_acknowledgement() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.keyboards.fail_after_keys = Some(LossReason::Keyboard);
    rig.owner.read_keys();
    assert_eq!(
        rig.events(),
        [Event::Lost {
            generation: g,
            reason: LossReason::Keyboard
        }]
    );
    let log = rig.log();
    assert!(!log.iter().any(|e| e.starts_with("reldisp")), "{log:?}");
    assert_eq!(rig.owner.phase(), Phase::Away);
    assert!(rig.owner.tick_interval().is_some());
    rig.owner.tick();
    assert_eq!(rig.events(), [Event::Redraw]);
    assert!(rig.log().contains(&"flush".to_owned()));
    rig.acknowledge(g);
    assert!(acquired_in(&rig.events()).is_some_and(|next| next > g));
}

#[test]
fn a_failing_retake_reports_only_when_its_outcome_changes() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.keyboards.fail_after_keys = Some(LossReason::Keyboard);
    rig.owner.read_keys();
    rig.events();
    rig.owner.keyboards.grab = Grab::Busy;
    rig.owner.tick();
    rig.owner.tick();
    rig.owner.tick();
    let errors = rig
        .events()
        .iter()
        .filter(|e| matches!(e, Event::Error { .. }))
        .count();
    assert_eq!(errors, 1);
    assert!(rig.owner.tick_interval().is_some());
}

#[test]
fn a_revocation_is_never_retaken_on_a_timer() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.keyboards.fail_after_keys = Some(LossReason::Revoked);
    rig.owner.read_keys();
    assert_eq!(rig.owner.phase(), Phase::Away);
    assert!(rig.owner.tick_interval().is_none());
}

#[test]
fn a_console_not_in_front_keeps_vt_process_and_waits_for_it() {
    let mut rig = rig_with(16, |console| console.set_active(3));
    rig.owner.acquire();
    let events = rig.events();
    let (stage, steps, restorations) = steps(&events[0]);
    assert_eq!(stage, Stage::Acquisition);
    assert_eq!(steps.last(), Some(&(Step::ActiveCheck, Outcome::NoEffect)));
    assert!(!restorations.iter().any(|(s, _)| *s == Step::VtProcess));
    assert_eq!(rig.owner.phase(), Phase::Away);
    assert!(rig.owner.holds_vt_mode());
    rig.console.set_active(1);
    rig.owner.on_acquire();
    let events = rig.events();
    assert!(
        matches!(events.as_slice(), [Event::Acquired(_), Event::Redraw]),
        "{events:?}"
    );
}

#[test]
fn a_layout_change_closes_the_generation_and_reopens_after_the_ack() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.keyboards.keys = vec![Key::Char('a')];
    rig.owner.read_keys();
    rig.owner.set_layout(&tuple("fr")).unwrap();
    assert_eq!(rig.owner.keyboards.layout, "fr");
    assert_eq!(
        rig.events(),
        [Event::Lost {
            generation: g,
            reason: LossReason::Layout
        }]
    );
    // The key read before is void for the host: its generation is closed.
    assert!(!rig.word.admits(g));
    rig.owner.keyboards.keys = vec![Key::Char('b')];
    rig.owner.read_keys();
    assert_eq!(rig.keys(), [Key::Char('a')], "no key between the two");
    rig.acknowledge(g);
    let next = acquired_in(&rig.events()).unwrap();
    rig.owner.keyboards.keys = vec![Key::Char('c')];
    rig.owner.read_keys();
    assert_eq!(rig.keys(), [Key::Char('c')]);
    assert!(rig.word.admits(next));
}

#[test]
fn a_layout_that_does_not_compile_keeps_the_old_one_after_the_ack() {
    let mut rig = rig();
    let g = rig.acquired();
    assert!(rig.owner.set_layout(&tuple("zz")).is_err());
    assert_eq!(rig.owner.keyboards.layout, "us");
    let events = rig.events();
    assert_eq!(
        events[0],
        Event::Lost {
            generation: g,
            reason: LossReason::Layout
        }
    );
    let (stage, steps, _) = steps(&events[1]);
    assert_eq!(stage, Stage::Layout);
    assert_eq!(steps, [(Step::Layout, Outcome::NoEffect)]);
    rig.acknowledge(g);
    assert!(acquired_in(&rig.events()).is_some());
}

fn tuple(layout: &str) -> XkbTuple {
    XkbTuple {
        layout: layout.to_owned(),
        ..XkbTuple::default()
    }
}

#[test]
fn exit_flushes_then_restores_in_reverse_order_with_termios_last() {
    let mut rig = rig();
    let g = rig.acquired();
    let restorations = rig.owner.exit();
    assert_eq!(
        rig.log(),
        [
            "reset",
            "flush",
            "ungrab",
            "keyboard 3",
            "unmaster",
            "display 0",
            "vt 0",
            "unquiet"
        ]
    );
    assert!(restorations.iter().all(|r| r.outcome == Outcome::Applied));
    assert_eq!(
        rig.events(),
        [Event::Lost {
            generation: g,
            reason: LossReason::Exit
        }]
    );
    assert_eq!(rig.console.snapshot(), (AUTO, KD_TEXT, K_UNICODE, false));
    assert!(!rig.owner.holds_vt_mode());
}

#[test]
fn exit_while_away_restores_only_vt_mode_and_termios() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.on_release();
    rig.log();
    let restorations = rig.owner.exit();
    assert_eq!(rig.log(), ["reset", "flush", "vt 0", "unquiet"]);
    let steps: Vec<Step> = restorations.iter().map(|r| r.step).collect();
    assert_eq!(steps, [Step::InputFlush, Step::VtProcess, Step::Termios]);
}

#[test]
fn a_hand_off_is_only_a_request_and_refuses_tty0_and_itself() {
    let mut rig = rig();
    let g = rig.acquired();
    assert!(rig.owner.hand_off(0).is_err());
    assert!(rig.owner.hand_off(1).is_err());
    assert!(rig.owner.hand_off(64).is_err());
    rig.owner.hand_off(2).unwrap();
    assert_eq!(rig.log(), ["activate 2"]);
    // Input holds until the release signal.
    assert!(rig.word.admits(g));
    rig.owner.on_release();
    assert!(!rig.word.admits(g));
}

#[test]
fn a_stray_acquire_signal_while_held_changes_nothing() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.on_acquire();
    assert!(rig.word.admits(g));
    assert!(rig.log().is_empty());
}

fn spawn_rig(
    console: &FakeConsole,
    log: &Log,
    grab: Grab,
) -> io::Result<(OwnerHandle, Arc<InputWord>, Receiver<Event>)> {
    let word = Arc::new(InputWord::new());
    let (control_sender, control) = channel();
    let (key_sender, _keys) = sync_channel(16);
    let mut keyboards = FakeKeyboards::new(log);
    keyboards.grab = grab;
    let handle = spawn(
        console.clone(),
        keyboards,
        FakeMaster {
            log: Arc::clone(log),
            refuse: None,
            release_fails: Arc::new(Mutex::new(false)),
        },
        Arc::clone(&word),
        control_sender,
        key_sender,
    )?;
    Ok((handle, word, control))
}

#[test]
fn the_owner_thread_follows_the_signals_and_restores_at_exit() {
    let _one = SPAWNS.lock().unwrap_or_else(|p| p.into_inner());
    let log = Log::default();
    let console = FakeConsole::new(&log);
    let (handle, word, events) = spawn_rig(&console, &log, Grab::Works).unwrap();
    let wait = Duration::from_secs(5);
    let Event::Acquired(g) = events.recv_timeout(wait).unwrap() else {
        panic!("not acquired");
    };
    handle.hand_off(2).unwrap();
    signal_hook::low_level::raise(libc::SIGUSR1).unwrap();
    assert_eq!(
        events.recv_timeout(wait).unwrap(),
        Event::Lost {
            generation: g,
            reason: LossReason::SwitchedAway
        }
    );
    // The loss is sent before the release is acknowledged (input closes
    // first): wait until the owner has released the console, so that the
    // switch back below comes after it, as on a real console.
    let released = std::time::Instant::now();
    while console.active_now() != 2 {
        assert!(released.elapsed() < wait, "the console was never released");
        thread::sleep(Duration::from_millis(1));
    }
    console.set_active(1);
    signal_hook::low_level::raise(libc::SIGUSR2).unwrap();
    assert_eq!(events.recv_timeout(wait).unwrap(), Event::Redraw);
    word.acknowledge_loss(g);
    handle.wake();
    let Event::Acquired(next) = events.recv_timeout(wait).unwrap() else {
        panic!("not acquired again");
    };
    assert!(next > g);
    assert!(!handle.failed());
    let teardown = handle.exit().unwrap();
    assert!(teardown.confirmed);
    assert!(teardown
        .restorations
        .iter()
        .all(|r| r.outcome == Outcome::Applied));
    assert_eq!(console.snapshot(), (AUTO, KD_TEXT, K_UNICODE, false));
}

#[test]
fn a_second_owner_in_the_process_is_refused() {
    let _one = SPAWNS.lock().unwrap_or_else(|p| p.into_inner());
    let log = Log::default();
    let console = FakeConsole::new(&log);
    let (handle, _word, _events) = spawn_rig(&console, &log, Grab::Works).unwrap();
    let second = spawn_rig(&FakeConsole::new(&log), &log, Grab::Works);
    assert_eq!(
        second.err().map(|e| e.kind()),
        Some(io::ErrorKind::AlreadyExists)
    );
    handle.exit().unwrap();
    // Restored: the owner is free again.
    let (handle, _word, _events) = spawn_rig(&console, &log, Grab::Works).unwrap();
    handle.exit().unwrap();
}

#[test]
fn a_panic_in_the_owner_closes_the_word_and_marks_it_failed() {
    let _one = SPAWNS.lock().unwrap_or_else(|p| p.into_inner());
    let log = Log::default();
    let console = FakeConsole::new(&log);
    let (handle, word, events) = spawn_rig(&console, &log, Grab::Panic).unwrap();
    // The channels are dropped with the owner.
    assert!(events.recv_timeout(Duration::from_secs(5)).is_err());
    for _ in 0..500 {
        if handle.failed() {
            break;
        }
        thread::sleep(Duration::from_millis(10));
    }
    assert!(handle.failed());
    assert!(matches!(word.state(), State::Closed { .. }));
    drop(handle);
    // VT_PROCESS may still be set: the owner stays taken (fail closed).
    let refused = spawn_rig(&console, &log, Grab::Works);
    assert!(refused.is_err());
    free_owner_for_tests();
}

#[test]
fn pointer_events_follow_the_keys_on_the_same_channel_with_their_generation() {
    let mut rig = rig();
    let generation = rig.acquired();
    rig.owner.keyboards.keys.push(Key::Enter);
    rig.owner.keyboards.pointer = vec![
        Pointer::Moved { x: 3, y: 4 },
        Pointer::Button { pressed: true },
    ];
    rig.owner.read_keys();
    let events: Vec<Event> = rig.keys.try_iter().collect();
    assert_eq!(
        events,
        [
            Event::Key {
                generation,
                key: Key::Enter
            },
            Event::Pointer {
                generation,
                event: Pointer::Moved { x: 3, y: 4 }
            },
            Event::Pointer {
                generation,
                event: Pointer::Button { pressed: true }
            },
        ]
    );
}

#[test]
fn no_pointer_event_is_sent_once_the_keyboards_end_the_generation() {
    let mut rig = rig();
    let _ = rig.acquired();
    rig.owner.keyboards.fail_after_keys = Some(LossReason::Keyboard);
    rig.owner.keyboards.pointer = vec![Pointer::Button { pressed: true }];
    rig.owner.read_keys();
    assert!(rig.keys.try_iter().next().is_none());
}

#[test]
fn pointer_events_while_input_is_closed_are_dropped() {
    let mut rig = rig();
    rig.owner.keyboards.pointer = vec![Pointer::Wheel { steps: 1 }];
    rig.owner.read_keys();
    assert!(rig.keys.try_iter().next().is_none());
}
