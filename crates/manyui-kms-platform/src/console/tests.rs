//! The console owner against doubles: the order of steps, their outcomes
//! and injected failures (Installer `kms-input.md` §10, as far as doubles
//! go; the real kernel's behaviour is qualified in a VM).

use std::collections::HashMap;
use std::sync::mpsc::{sync_channel, Receiver};
use std::sync::{Arc, Mutex};

use super::*;
use manyui_kms_core::input::{Generation, SendEnd};

type Log = Arc<Mutex<Vec<String>>>;

/// How a fake setter misbehaves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fault {
    /// Fails without effect.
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
    faults: HashMap<&'static str, Fault>,
    /// Read-backs that lie, by getter name.
    lying: HashMap<&'static str, bool>,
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

impl FakeConsole {
    fn new(log: &Log) -> Self {
        Self {
            state: Arc::new(Mutex::new(Console {
                vt: AUTO,
                display: KD_TEXT,
                keyboard: K_UNICODE,
                active: 1,
                next: 2,
                faults: HashMap::new(),
                lying: HashMap::new(),
            })),
            log: Arc::clone(log),
        }
    }

    fn fault(&self, setter: &'static str, fault: Fault) {
        self.state.lock().unwrap().faults.insert(setter, fault);
    }

    fn set_active(&self, console: u16) {
        self.state.lock().unwrap().active = console;
    }

    fn snapshot(&self) -> (VtMode, i32, i32) {
        let state = self.state.lock().unwrap();
        (state.vt, state.display, state.keyboard)
    }

    /// Applies a setter under its fault, returning the result.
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
            Some(Fault::Refuse) => Err(io::Error::other("refused")),
            Some(Fault::EffectThenError) => {
                *field(&mut state) = value;
                Err(io::Error::other("error after effect"))
            }
            Some(Fault::LostReadBack) => {
                state.lying.insert(name, true);
                Ok(())
            }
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
        if state.faults.get("reldisp") == Some(&Fault::Refuse) {
            return Err(io::Error::other("refused"));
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
}

struct FakeKeyboards {
    log: Log,
    refuse_grab: bool,
    keys: Vec<Key>,
    fail_after_keys: Option<LossReason>,
}

impl KeyboardSet for FakeKeyboards {
    fn grab_all(&mut self) -> io::Result<()> {
        self.log.lock().unwrap().push("grab".to_owned());
        if self.refuse_grab {
            Err(io::Error::other("busy"))
        } else {
            Ok(())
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
        for key in self.keys.drain(..) {
            emit(key);
        }
        self.fail_after_keys.take().map_or(Ok(()), Err)
    }
    fn reset(&mut self) {
        self.log.lock().unwrap().push("reset".to_owned());
    }
}

struct FakeMaster {
    log: Log,
    refuse: bool,
}

impl MasterOps for FakeMaster {
    fn acquire(&self) -> io::Result<()> {
        self.log.lock().unwrap().push("master".to_owned());
        if self.refuse {
            Err(io::Error::other("busy"))
        } else {
            Ok(())
        }
    }
    fn release(&self) -> io::Result<()> {
        self.log.lock().unwrap().push("unmaster".to_owned());
        Ok(())
    }
}

struct Rig {
    owner: Owner<FakeConsole, FakeKeyboards, FakeMaster>,
    console: FakeConsole,
    word: Arc<InputWord>,
    events: Receiver<Event>,
    log: Log,
}

fn rig_with(capacity: usize, setup: impl FnOnce(&FakeConsole)) -> Rig {
    let log = Log::default();
    let console = FakeConsole::new(&log);
    setup(&console);
    let word = Arc::new(InputWord::new());
    let (sender, events) = sync_channel(capacity);
    let owner = Owner::new(
        console.clone(),
        FakeKeyboards {
            log: Arc::clone(&log),
            refuse_grab: false,
            keys: Vec::new(),
            fail_after_keys: None,
        },
        FakeMaster {
            log: Arc::clone(&log),
            refuse: false,
        },
        Arc::clone(&word),
        sender,
    );
    Rig {
        owner,
        console,
        word,
        events,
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
        self.events.try_iter().collect()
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
}

fn steps(event: &Event) -> (Stage, Vec<(Step, Outcome)>, Vec<(Step, Outcome)>) {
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
        ["vt 1", "display 1", "master", "keyboard 4", "grab", "reset"]
    );
    let events = rig.events();
    let [Event::Acquired(generation)] = events.as_slice() else {
        panic!("{events:?}");
    };
    assert!(rig.word.admits(*generation));
    assert_eq!(rig.owner.phase(), Phase::Held);
    let (vt, display, keyboard) = rig.console.snapshot();
    assert_eq!(
        (vt.mode, vt.relsig, vt.acqsig),
        (1, signal(libc::SIGUSR1), signal(libc::SIGUSR2))
    );
    assert_eq!((display, keyboard), (KD_GRAPHICS, K_OFF));
}

#[test]
fn a_refused_step_rolls_back_the_confirmed_ones_in_reverse_order() {
    let mut rig = rig_with(16, |console| console.fault("keyboard", Fault::Refuse));
    rig.owner.acquire();
    assert_eq!(
        rig.log(),
        [
            "vt 1",
            "display 1",
            "master",
            "keyboard 4",
            "unmaster",
            "display 0",
            "vt 0"
        ]
    );
    let events = rig.events();
    let (stage, steps, restorations) = steps(&events[0]);
    assert_eq!(stage, Stage::Acquisition);
    assert_eq!(
        steps,
        [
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
        ]
    );
    assert_eq!(rig.console.snapshot(), (AUTO, KD_TEXT, K_UNICODE));
    assert_eq!(rig.owner.phase(), Phase::Idle);
    assert!(!rig.owner.holds_vt_mode());
}

#[test]
fn a_refused_grab_releases_what_was_grabbed_and_closes_input() {
    let mut rig = rig();
    rig.owner.keyboards.refuse_grab = true;
    rig.owner.acquire();
    let log = rig.log();
    assert_eq!(
        &log[4..],
        [
            "grab",
            "ungrab",
            "keyboard 3",
            "unmaster",
            "display 0",
            "vt 0"
        ]
    );
    assert!(matches!(rig.word.state(), State::Closed { .. }));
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
    assert_eq!(rig.log(), ["reldisp 2", "reset"]);
    assert!(matches!(rig.word.state(), State::Closed { .. }));
}

#[test]
fn a_read_back_that_does_not_match_is_unknown() {
    let mut rig = rig_with(16, |console| console.fault("vt", Fault::LostReadBack));
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, _) = steps(&events[0]);
    assert_eq!(steps, [(Step::VtProcess, Outcome::Unknown)]);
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
    // VT_PROCESS stays during the absence.
    assert_eq!(rig.console.snapshot().0.mode, 1);
    assert_eq!(rig.owner.phase(), Phase::Away);
}

#[test]
fn a_return_opens_a_newer_generation_and_refuses_older_keys() {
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
            "display 1",
            "master",
            "keyboard 4",
            "grab",
            "reset"
        ]
    );
    let events = rig.events();
    let [Event::Acquired(next), Event::Redraw] = events.as_slice() else {
        panic!("{events:?}");
    };
    assert!(*next > g);
    assert!(!rig.word.admits(g));
    assert!(rig.word.admits(*next));
    // A late commit of g is refused.
    assert!(!rig.word.begin_send(g));
}

#[test]
fn keys_carry_the_open_generation_and_none_pass_while_closed() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.owner.keyboards.keys = vec![Key::Char('a'), Key::Enter];
    rig.owner.read_keys();
    assert_eq!(
        rig.events(),
        [
            Event::Key {
                generation: g,
                key: Key::Char('a')
            },
            Event::Key {
                generation: g,
                key: Key::Enter
            }
        ]
    );
    rig.owner.on_release();
    rig.events();
    rig.owner.keyboards.keys = vec![Key::Char('b')];
    rig.owner.read_keys();
    assert!(rig.events().is_empty());
}

#[test]
fn a_full_channel_drops_keys_without_blocking() {
    let mut rig = rig_with(1, |_| {});
    rig.acquired();
    rig.owner.keyboards.keys = vec![Key::Char('a'), Key::Char('b'), Key::Char('c')];
    rig.owner.read_keys();
    assert_eq!(rig.owner.dropped_keys(), 2);
}

#[test]
fn a_loss_that_cannot_be_queued_is_flagged_and_input_is_closed() {
    let mut rig = rig_with(1, |_| {});
    let g = rig.acquired();
    // Fill the channel.
    rig.owner.keyboards.keys = vec![Key::Enter];
    rig.owner.read_keys();
    let flag = rig.owner.loss_pending_flag();
    rig.owner.on_release();
    assert!(flag.load(Ordering::SeqCst));
    assert!(!rig.word.admits(g));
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
    let events = rig.events();
    assert_eq!(events, [Event::Redraw], "no Acquired while sending");
    assert!(rig.owner.tick_interval().is_some());
    rig.owner.tick();
    assert!(rig.events().is_empty());
    assert_eq!(rig.word.end_send(g), SendEnd::InFlightAtLoss);
    rig.owner.tick();
    let events = rig.events();
    let [Event::Acquired(next)] = events.as_slice() else {
        panic!("{events:?}");
    };
    assert!(*next > g);
    assert!(rig.owner.tick_interval().is_none());
}

#[test]
fn a_keyboard_loss_restores_and_reacquires_while_in_front() {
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
    let events = rig.events();
    assert!(
        matches!(events.as_slice(), [Event::Acquired(next), Event::Redraw] if *next > g),
        "{events:?}"
    );
}

#[test]
fn a_console_not_in_front_keeps_vt_process_and_waits_for_it() {
    let mut rig = rig_with(16, |console| console.set_active(3));
    rig.owner.acquire();
    let events = rig.events();
    let (_, steps, restorations) = steps(&events[0]);
    assert_eq!(steps.last(), Some(&(Step::ActiveCheck, Outcome::NoEffect)));
    assert!(!restorations.iter().any(|(s, _)| *s == Step::VtProcess));
    assert_eq!(rig.owner.phase(), Phase::Away);
    assert!(rig.owner.holds_vt_mode());
    rig.console.set_active(1);
    rig.owner.on_acquire();
    let events = rig.events();
    assert!(matches!(
        events.as_slice(),
        [Event::Acquired(_), Event::Redraw]
    ));
}

#[test]
fn exit_restores_in_reverse_order_with_the_vt_mode_last() {
    let mut rig = rig();
    let g = rig.acquired();
    let restorations = rig.owner.exit();
    assert_eq!(
        rig.log(),
        [
            "reset",
            "ungrab",
            "keyboard 3",
            "unmaster",
            "display 0",
            "vt 0"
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
    assert_eq!(rig.console.snapshot(), (AUTO, KD_TEXT, K_UNICODE));
    assert!(!rig.owner.holds_vt_mode());
}

#[test]
fn exit_while_away_restores_only_the_vt_mode() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.on_release();
    rig.log();
    let restorations = rig.owner.exit();
    assert_eq!(rig.log(), ["reset", "vt 0"]);
    assert_eq!(
        restorations,
        [StepReport {
            step: Step::VtProcess,
            outcome: Outcome::Applied
        }]
    );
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
fn a_refused_release_keeps_the_console_and_reacquires() {
    let mut rig = rig();
    let g = rig.acquired();
    rig.console.fault("reldisp", Fault::Refuse);
    rig.owner.on_release();
    let events = rig.events();
    assert_eq!(
        events,
        [Event::Lost {
            generation: g,
            reason: LossReason::SwitchedAway
        }]
    );
    assert_eq!(rig.owner.phase(), Phase::Away);
    rig.console.state.lock().unwrap().faults.clear();
    rig.owner.tick();
    assert!(matches!(
        rig.events().as_slice(),
        [Event::Acquired(next), Event::Redraw] if *next > g
    ));
}

#[test]
fn a_late_loss_signal_does_not_touch_a_newer_generation() {
    let mut rig = rig();
    rig.acquired();
    rig.owner.on_release();
    rig.console.set_active(1);
    rig.owner.on_acquire();
    let next = rig
        .events()
        .into_iter()
        .find_map(|e| match e {
            Event::Acquired(g) => Some(g),
            _ => None,
        })
        .unwrap();
    // A stray acquire signal while held changes nothing.
    rig.owner.on_acquire();
    assert!(rig.word.admits(next));
}

#[test]
fn the_owner_thread_follows_the_signals_and_restores_at_exit() {
    let log = Log::default();
    let console = FakeConsole::new(&log);
    let word = Arc::new(InputWord::new());
    let (sender, events) = sync_channel(16);
    let handle = spawn(
        console.clone(),
        FakeKeyboards {
            log: Arc::clone(&log),
            refuse_grab: false,
            keys: Vec::new(),
            fail_after_keys: None,
        },
        FakeMaster {
            log: Arc::clone(&log),
            refuse: false,
        },
        Arc::clone(&word),
        sender,
    )
    .unwrap();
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
    console.set_active(1);
    signal_hook::low_level::raise(libc::SIGUSR2).unwrap();
    let Event::Acquired(next) = events.recv_timeout(wait).unwrap() else {
        panic!("not acquired again");
    };
    assert!(next > g);
    let restorations = handle.exit().unwrap();
    assert!(restorations.iter().all(|r| r.outcome == Outcome::Applied));
    assert_eq!(console.snapshot(), (AUTO, KD_TEXT, K_UNICODE));
}
