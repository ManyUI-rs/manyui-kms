//! The input word and the events between a KMS platform and its host
//! (Installer `architecture/kms-input.md`, §3).
//!
//! One atomic 64-bit word says whether input is open, and for which
//! generation:
//!
//! * bit 0 is *closed*, bit 1 is *sending*, bits 2 to 63 hold the generation;
//! * `Open(g)` has both flags clear, `Sending(g)` has *sending* set, and
//!   `Closed(g)` has *closed* set, whatever *sending* is.
//!
//! Only the platform's console owner opens and closes generations. The host
//! sets and clears *sending* for its own generation around the one
//! irreversible action, sending a secret answer. A closed generation never
//! reopens: input opens again only as a newer generation.
//!
//! Handshake: after a loss, the host acknowledges the closed generation
//! ([`InputWord::acknowledge_loss`]) once its `Session` has confirmed the
//! erasing of partial entries. The next generation opens only after that,
//! so that no key of a new generation reaches a host that has not yet
//! handled the loss of the previous one.

#[cfg(not(target_has_atomic = "64"))]
compile_error!("the input word needs native 64-bit atomics");

use std::sync::atomic::{AtomicU64, Ordering::SeqCst};

const CLOSED: u64 = 0b01;
const SENDING: u64 = 0b10;
const FLAGS: u64 = CLOSED | SENDING;
/// The largest generation: 62 bits.
const LAST: u64 = u64::MAX >> 2;

/// One input generation. Generations only increase and are never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Generation(u64);

impl Generation {
    /// The generation's number, for reports and protocol messages.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// The state read from the word at one instant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Keys of this generation are admitted.
    Open(Generation),
    /// A secret answer of this generation is being written.
    Sending(Generation),
    /// This generation is over; `sending` tells whether a write of it is
    /// still unresolved.
    Closed {
        generation: Generation,
        sending: bool,
    },
}

/// How the end of a secret answer's write is reported.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SendEnd {
    /// The write ended while input still held: the generation is open again.
    Reopened,
    /// Input was lost during the write: the answer was in flight at the loss.
    /// The generation stays closed.
    InFlightAtLoss,
}

/// The shared input word.
#[derive(Debug)]
pub struct InputWord {
    word: AtomicU64,
    /// The newest closed generation whose loss the host has handled.
    acknowledged: AtomicU64,
}

impl Default for InputWord {
    fn default() -> Self {
        Self::new()
    }
}

impl InputWord {
    /// A word closed at generation 0: nothing is admitted until the console
    /// owner opens generation 1.
    pub const fn new() -> Self {
        Self {
            word: AtomicU64::new(CLOSED),
            acknowledged: AtomicU64::new(0),
        }
    }

    /// The state at this instant; not a lease.
    pub fn state(&self) -> State {
        decode(self.word.load(SeqCst))
    }

    /// Admission of one key of generation `g`: one load compared to
    /// `Open(g)`. This is the linearisation point against revocation.
    pub fn admits(&self, g: Generation) -> bool {
        self.word.load(SeqCst) == encode(g)
    }

    /// Console owner only: closes the current generation with one
    /// fetch-or. Returns the generation it closed, or `None` when it was
    /// closed already. Cannot fail and never waits for the host.
    pub fn close(&self) -> Option<Generation> {
        let before = self.word.fetch_or(CLOSED, SeqCst);
        (before & CLOSED == 0).then_some(Generation(before >> 2))
    }

    /// Console owner only: opens the next generation. Refused while the
    /// word is open, while a send of the closed generation is unresolved,
    /// until the host has acknowledged the loss of the closed generation
    /// (generation 0 needs none), and once the generations are exhausted,
    /// in which case input stays closed for good.
    pub fn open_next(&self) -> Option<Generation> {
        let current = self.word.load(SeqCst);
        if current & FLAGS != CLOSED {
            return None;
        }
        if self.acknowledged.load(SeqCst) < current >> 2 {
            return None;
        }
        let next = (current >> 2).checked_add(1).filter(|g| *g <= LAST)?;
        self.word
            .compare_exchange(current, next << 2, SeqCst, SeqCst)
            .ok()
            .map(|_| Generation(next))
    }

    /// Host only: the loss of `g` is handled; partial entries are erased
    /// and confirmed by the `Session`. Acknowledging a generation that is
    /// still open or newer than the word's has no effect on admission; an
    /// older acknowledgement never lowers a newer one.
    pub fn acknowledge_loss(&self, g: Generation) {
        let current = self.word.load(SeqCst);
        if current & CLOSED != 0 && g.0 == current >> 2 {
            self.acknowledged.fetch_max(g.0, SeqCst);
        }
    }

    /// Whether the loss of the closed generation still waits for the
    /// host's acknowledgement.
    pub fn loss_unacknowledged(&self) -> bool {
        let current = self.word.load(SeqCst);
        current & CLOSED != 0 && self.acknowledged.load(SeqCst) < current >> 2
    }

    /// Host only: the commit point of a secret answer whose keys were all
    /// admitted under `g`. `Open(g)` → `Sending(g)`; a refusal means the
    /// answer is dropped and nothing is sent. Never retried.
    pub fn begin_send(&self, g: Generation) -> bool {
        self.word
            .compare_exchange(encode(g), encode(g) | SENDING, SeqCst, SeqCst)
            .is_ok()
    }

    /// Host only: the write of `g`'s answer ended successfully.
    ///
    /// # Panics
    ///
    /// Never; a word that is neither `Sending(g)` nor `Closed(g)` with
    /// *sending* set is left untouched and reported as in flight at loss.
    pub fn end_send(&self, g: Generation) -> SendEnd {
        let sending = encode(g) | SENDING;
        if self
            .word
            .compare_exchange(sending, encode(g), SeqCst, SeqCst)
            .is_ok()
        {
            return SendEnd::Reopened;
        }
        // A loss raced the write: only `Closed(g)` with *sending* can be
        // there, since reacquisition waits for *sending* to clear.
        let _ = self
            .word
            .compare_exchange(sending | CLOSED, encode(g) | CLOSED, SeqCst, SeqCst);
        SendEnd::InFlightAtLoss
    }

    /// Host only: the write of `g`'s answer failed, ended partly or its
    /// outcome is unknown. `g` is closed before *sending* is cleared, so
    /// `Open(g)` is never published again.
    pub fn fail_send(&self, g: Generation) {
        let sending = encode(g) | SENDING;
        let _ = self
            .word
            .compare_exchange(sending, sending | CLOSED, SeqCst, SeqCst);
        let _ = self
            .word
            .compare_exchange(sending | CLOSED, encode(g) | CLOSED, SeqCst, SeqCst);
    }
}

const fn encode(g: Generation) -> u64 {
    g.0 << 2
}

const fn decode(word: u64) -> State {
    let generation = Generation(word >> 2);
    if word & CLOSED != 0 {
        State::Closed {
            generation,
            sending: word & SENDING != 0,
        }
    } else if word & SENDING != 0 {
        State::Sending(generation)
    } else {
        State::Open(generation)
    }
}

/// Why a generation ended (§3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LossReason {
    /// The person switched to another console.
    SwitchedAway,
    /// A keyboard could not be grabbed, or was removed.
    Keyboard,
    /// The layout changed: keys decoded with the old one are void.
    Layout,
    /// Access was taken away: a keyboard revoked (`EVIOCREVOKE`), DRM
    /// master or the seat lost.
    Revoked,
    /// A step failed; see the accompanying [`Event::Error`].
    Error,
    /// A step ended with an unknown outcome; see the accompanying
    /// [`Event::Error`]. The context is invalid: no reacquisition.
    Uncertain,
    /// The platform is closing.
    Exit,
}

/// The console-owner sequence a report belongs to (§4 to §7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    /// §4.
    Acquisition,
    /// §5.
    Loss,
    /// §6.
    Return,
    /// §7.
    Exit,
    /// A change of keyboard layout while input is held.
    Layout,
}

/// A key decoded with the exact XKB tuple of the session.
///
/// Characters are public here only in the sense that they cross this
/// bounded channel once; the host keeps any secret value and erases it.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Key {
    /// Text produced by the key, after any composition.
    Char(char),
    Enter,
    Escape,
    Backspace,
    Delete,
    Tab,
    BackTab,
    Up,
    Down,
    Left,
    Right,
    Home,
    End,
    PageUp,
    PageDown,
    /// A function key, 1 to 12.
    F(u8),
    /// Ctrl with a letter, lower case.
    Ctrl(char),
    /// A dead key or a composition in progress: no text yet. Refused
    /// visibly in a secret field (ASK-004).
    Dead,
    /// A composition that produced nothing (cancelled or invalid).
    ComposeFailed,
    /// Alt+Fn or Ctrl+Alt+Fn: the person asks for console `n`.
    SwitchConsole(u8),
}

impl std::fmt::Debug for Key {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            // Never print a typed character: it may belong to a secret.
            Self::Char(_) => f.write_str("Char(..)"),
            Self::Ctrl(_) => f.write_str("Ctrl(..)"),
            Self::Enter => f.write_str("Enter"),
            Self::Escape => f.write_str("Escape"),
            Self::Backspace => f.write_str("Backspace"),
            Self::Delete => f.write_str("Delete"),
            Self::Tab => f.write_str("Tab"),
            Self::BackTab => f.write_str("BackTab"),
            Self::Up => f.write_str("Up"),
            Self::Down => f.write_str("Down"),
            Self::Left => f.write_str("Left"),
            Self::Right => f.write_str("Right"),
            Self::Home => f.write_str("Home"),
            Self::End => f.write_str("End"),
            Self::PageUp => f.write_str("PageUp"),
            Self::PageDown => f.write_str("PageDown"),
            Self::F(n) => write!(f, "F({n})"),
            Self::Dead => f.write_str("Dead"),
            Self::ComposeFailed => f.write_str("ComposeFailed"),
            Self::SwitchConsole(n) => write!(f, "SwitchConsole({n})"),
        }
    }
}

/// How a step of acquisition, loss, return or exit ended (§4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    NotAttempted,
    Applied,
    NoEffect,
    Unknown,
}

/// The console-owner steps, in the order of §4 and §5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    VtProcess,
    DisplayMode,
    KeyboardMode,
    Grab,
    ActiveCheck,
    Release,
    Acknowledge,
    DrmMaster,
    /// The console's termios: echo, canonical mode and signals off at
    /// acquisition, restored at exit.
    Termios,
    /// `TCIFLUSH` of the console's input queue.
    InputFlush,
    /// The keyboard layout's compilation.
    Layout,
}

/// One step and its outcome.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StepReport {
    pub step: Step,
    pub outcome: Outcome,
}

/// One pointer event, in display pixels (kms-graphical-renderer §6.2).
/// Public: a position, the primary button or wheel steps, never a history.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pointer {
    /// The pointer is at `x`, `y`, clamped to the display.
    Moved {
        /// Column, from 0.
        x: u32,
        /// Row, from 0.
        y: u32,
    },
    /// The primary button (or a touch) was pressed or released. A release
    /// always follows a press of the same generation; none is invented.
    Button {
        /// Pressed (`true`) or released.
        pressed: bool,
    },
    /// Whole wheel steps: positive up (away from the person), negative down.
    Wheel {
        /// Steps, never 0.
        steps: i32,
    },
}

/// An event from the platform to the host.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// Input is open for this generation.
    Acquired(Generation),
    /// This generation is over; the word was closed before this was sent.
    Lost {
        generation: Generation,
        reason: LossReason,
    },
    /// A step failed or ended uncertain. Input stays closed; nothing not
    /// confirmed is claimed.
    Error {
        /// The sequence that failed.
        stage: Stage,
        /// Every step of that sequence and its outcome.
        steps: Vec<StepReport>,
        /// Each restoration attempted and its outcome.
        restorations: Vec<StepReport>,
    },
    /// One decoded key. The host admits it with `InputWord::admits`.
    Key { generation: Generation, key: Key },
    /// One pointer event, in order with the keys on the same channel. The
    /// host admits it with `InputWord::admits`, as a key.
    Pointer {
        generation: Generation,
        event: Pointer,
    },
    /// The display must be drawn again (return to the console).
    Redraw,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nothing_is_admitted_before_the_first_generation() {
        let word = InputWord::new();
        assert!(!word.admits(Generation(0)));
        assert_eq!(
            word.state(),
            State::Closed {
                generation: Generation(0),
                sending: false
            }
        );
    }

    #[test]
    fn a_closed_generation_never_reopens() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        assert!(word.admits(g));
        assert_eq!(word.close(), Some(g));
        assert_eq!(word.close(), None);
        assert!(!word.admits(g));
        assert_eq!(word.open_next(), None, "the loss is not acknowledged");
        word.acknowledge_loss(g);
        let next = word.open_next().unwrap();
        assert!(next > g);
        assert!(!word.admits(g));
        assert!(word.admits(next));
    }

    #[test]
    fn a_word_open_refuses_another_generation() {
        let word = InputWord::new();
        word.open_next().unwrap();
        assert_eq!(word.open_next(), None);
    }

    #[test]
    fn a_commit_after_a_loss_is_refused() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        word.close();
        assert!(!word.begin_send(g));
    }

    #[test]
    fn an_unresolved_send_blocks_reacquisition() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        assert!(word.begin_send(g));
        assert!(!word.admits(g), "no key while sending");
        assert_eq!(word.close(), Some(g));
        assert_eq!(word.open_next(), None, "g+1 waits for the send of g");
        assert_eq!(word.end_send(g), SendEnd::InFlightAtLoss);
        assert_eq!(
            word.state(),
            State::Closed {
                generation: g,
                sending: false
            }
        );
        word.acknowledge_loss(g);
        let next = word.open_next().unwrap();
        // A late end of g leaves g+1 untouched.
        assert_eq!(word.end_send(g), SendEnd::InFlightAtLoss);
        assert!(word.admits(next));
    }

    #[test]
    fn a_failed_send_after_a_racing_loss_leaves_its_generation_closed() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        assert!(word.begin_send(g));
        assert_eq!(word.close(), Some(g));
        word.fail_send(g);
        assert_eq!(
            word.state(),
            State::Closed {
                generation: g,
                sending: false
            }
        );
        word.acknowledge_loss(g);
        let next = word.open_next().unwrap();
        assert!(next > g);
    }

    #[test]
    fn a_send_that_ends_while_input_holds_reopens_its_generation() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        assert!(word.begin_send(g));
        assert_eq!(word.end_send(g), SendEnd::Reopened);
        assert!(word.admits(g));
    }

    #[test]
    fn a_failed_send_closes_before_clearing() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        assert!(word.begin_send(g));
        word.fail_send(g);
        assert_eq!(
            word.state(),
            State::Closed {
                generation: g,
                sending: false
            }
        );
        assert!(!word.admits(g));
    }

    #[test]
    fn exhausted_generations_keep_input_closed() {
        let word = InputWord {
            word: AtomicU64::new((LAST << 2) | CLOSED),
            acknowledged: AtomicU64::new(LAST),
        };
        assert_eq!(word.open_next(), None);
    }

    #[test]
    fn a_host_that_never_acknowledges_keeps_input_closed() {
        let word = InputWord::new();
        let g = word.open_next().unwrap();
        assert!(!word.loss_unacknowledged());
        word.close();
        assert!(word.loss_unacknowledged());
        // An acknowledgement of an older or open generation does nothing.
        word.acknowledge_loss(Generation(0));
        assert_eq!(word.open_next(), None);
        word.acknowledge_loss(g);
        assert!(!word.loss_unacknowledged());
        let next = word.open_next().unwrap();
        word.acknowledge_loss(next);
        word.close();
        assert_eq!(word.open_next(), None, "acknowledging while open is void");
    }

    #[test]
    fn a_typed_character_is_never_printed() {
        assert_eq!(format!("{:?}", Key::Char('s')), "Char(..)");
    }
}
