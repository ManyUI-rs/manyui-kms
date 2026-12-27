//! Grabbed evdev keyboards decoded with XKB.
//!
//! [`Keyboards`] implements [`KeyboardSet`] for the console owner: every
//! keyboard under the devices directory is opened read-only
//! (`O_CLOEXEC`, `O_NONBLOCK`), never duplicated, and grabbed exclusively
//! (`EVIOCGRAB`) before any of its events is decoded, including a keyboard
//! plugged in later. [`Decoder`] turns evdev key codes into [`Key`]s with the
//! exact XKB tuple given, classifying each keysym before any text. It never
//! composes (ASK-004, `dead-key-refusal/1`): a dead key gives [`Key::Dead`]
//! and the next key its own plain character, so that the host can refuse
//! the dead key visibly. A compose table would turn the pair into one
//! character and defeat that refusal, so none is loaded.
//!
//! # Barriers and the EnterGate guarantee
//!
//! Whatever a device had queued when it is grabbed (at acquisition, at a
//! return, or when plugged in) is read and discarded at once, and the
//! decoder forgets its state: no event from before the barrier becomes a
//! key. A modifier held across the barrier is therefore not known after
//! it, and a release with no matching press only updates modifiers in a
//! fresh state, which is harmless.
//!
//! EnterGate: the decoder never delivers a repeat (evdev value 2) of
//! Enter, Escape, Ctrl with a letter, a console switch or a function key;
//! only text characters, Backspace and the arrows repeat. A key held across
//! a barrier (a loss, a layout change, a return) only gives repeats, so one
//! of those keys needs a fresh press to act. This needs no keyboard
//! identity: a repeat is refused whichever device sends it.
//!
//! # Failing closed
//!
//! * `SYN_DROPPED` (the kernel dropped events: key state unknown), a
//!   hotplug watch overflow (`IN_Q_OVERFLOW`) or error end the generation
//!   (`Err(LossReason::Keyboard)`).
//! * Enumeration: an error reading the devices directory or one of its
//!   entries fails [`KeyboardSet::grab_all`]: the set would be incomplete.
//! * An event node that cannot be opened: `ENOENT` or `ENODEV` means it is
//!   gone and it is skipped; any other error fails `grab_all` (or `drain`,
//!   for a node plugged in), since it cannot be shown not to be a keyboard.
//! * Except a node plugged in that this process may not open yet (`EACCES`
//!   or `EPERM`): the kernel creates it for root only, and udev gives it its
//!   group and mode a moment later. It is tried again at that change (the
//!   watch reports `ATTRIB`), and the generation goes on meanwhile: a node
//!   it cannot open gives it no key, and K_OFF keeps that device's keys
//!   from the console beneath. Any input device plugged in passes through
//!   this window, a mouse or a tablet too, which must not end the
//!   generation. A node that never becomes readable stays out,
//!   and nothing waits for it.
//! * A keyboard plugged in, at once or at its `ATTRIB`, is grabbed and then
//!   ends the generation: it is a change of input device (I18N-004). The
//!   retake grabs it with the others. A device with no key below `BTN_MISC`
//!   (a mouse, a tablet) is no keyboard and ends nothing.
//! * A node that is not an evdev device (`ENOTTY` or `EINVAL` from the
//!   evdev version query) cannot be a keyboard and is skipped.
//!
//! Residual copies outside this module's control (`kms-input.md` §8): the
//! kernel's evdev buffers, the `evdev` crate's event buffer (raw codes, not
//! text), libxkbcommon's state, and the `String` that the `xkbcommon` binding
//! allocates for `key_get_utf8`. That string is wiped here once read; the binding's own temporaries and
//! libxkbcommon's internal buffers are not, and are recorded as residual.

use std::collections::HashSet;
use std::ffi::OsStr;
use std::fs::OpenOptions;
use std::io;
use std::os::fd::{AsFd, BorrowedFd, OwnedFd};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};

use evdev::raw_stream::RawDevice;
use evdev::EventType;
use inotify::{EventMask, Inotify, WatchMask};
use manyui_kms_core::input::{Key, LossReason, Outcome};
use xkbcommon::xkb::{self, Keysym};
use zeroize::Zeroize;

use crate::console::{GrabFailure, KeyboardSet};

/// The exact XKB tuple the engine gives (I18N-003): no fallback.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct XkbTuple {
    /// Rules, such as `evdev`.
    pub rules: String,
    /// Model, such as `pc105`.
    pub model: String,
    /// Layout, such as `fr`; must not be empty.
    pub layout: String,
    /// Variant, possibly empty.
    pub variant: String,
    /// Options, possibly empty.
    pub options: String,
}

/// Offset between evdev key codes and XKB key codes.
const EVDEV_OFFSET: u32 = 8;
/// `SYN_DROPPED`: the kernel dropped events; key state is unknown.
const SYN_DROPPED: u16 = 3;

/// Turns evdev key events into [`Key`]s with one XKB keymap.
pub struct Decoder {
    keymap: xkb::Keymap,
    state: xkb::State,
    /// For each layout of the tuple, whether it types Latin letters on the
    /// letter keys (see [`Decoder::ctrl_letter`]).
    latin: Vec<bool>,
}

// SAFETY: libxkbcommon objects are not thread-safe because their reference
// counts are not atomic, not because they are tied to a thread. A Decoder owns
// its keymap and state, and every reference between them (the state's keymap,
// the keymap's context) stays inside it; no clone ever leaves it. Moving the
// whole Decoder to another thread (the console owner's) therefore moves every
// reference together, and nothing touches them from two threads. Decoder is
// still not Sync.
//
// This holds only while no reference leaves the Decoder: deriving or writing
// Clone (xkb::State's Clone shares the same xkb_state), exposing the keymap
// or the state, or calling State::get_keymap outside it voids this impl.
// Any such change needs this reasoning reviewed again.
#[allow(unsafe_code)]
unsafe impl Send for Decoder {}

impl Decoder {
    /// Compiles the keymap of exactly `tuple`. The environment's
    /// `XKB_DEFAULT_*` names are ignored; an empty layout or a keymap that
    /// does not compile is an error, never replaced by a default.
    /// No compose table is loaded.
    ///
    /// # Errors
    ///
    /// `InvalidInput` when the layout is empty or the keymap does not
    /// compile.
    pub fn new(tuple: &XkbTuple) -> io::Result<Self> {
        if tuple.layout.is_empty() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "an XKB layout is required",
            ));
        }
        let context = xkb::Context::new(xkb::CONTEXT_NO_ENVIRONMENT_NAMES);
        let options = (!tuple.options.is_empty()).then(|| tuple.options.clone());
        let keymap = xkb::Keymap::new_from_names(
            &context,
            tuple.rules.as_str(),
            tuple.model.as_str(),
            tuple.layout.as_str(),
            tuple.variant.as_str(),
            options,
            xkb::KEYMAP_COMPILE_NO_FLAGS,
        )
        .ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "the XKB tuple does not compile",
            )
        })?;
        let state = xkb::State::new(&keymap);
        let latin = (0..keymap.num_layouts())
            .map(|layout| is_latin(&keymap, layout))
            .collect();
        Ok(Self {
            keymap,
            state,
            latin,
        })
    }

    /// Forgets modifiers and latches.
    pub fn reset(&mut self) {
        self.state = xkb::State::new(&self.keymap);
    }

    /// One evdev key event: `value` 0 is a release, 1 a press, 2 a repeat.
    ///
    /// A release only updates the modifiers. A press or repeat is classified
    /// by its keysym before any text: modifiers give nothing, console
    /// switches, Ctrl with a letter and named keys come next, a dead key
    /// gives [`Key::Dead`], and only then is text produced, one printable
    /// character at most. Nothing is composed.
    pub fn decode(&mut self, code: u16, value: i32) -> Option<Key> {
        let keycode = xkb::Keycode::new(u32::from(code) + EVDEV_OFFSET);
        match value {
            0 => {
                self.state.update_key(keycode, xkb::KeyDirection::Up);
                return None;
            }
            1 => {}
            // EnterGate: only text, Backspace and the arrows repeat.
            2 => return self.press(keycode).filter(|key| repeats(*key)),
            _ => return None,
        }
        // The keysym is read before the press changes the modifiers, as
        // libxkbcommon recommends.
        let key = self.press(keycode);
        self.state.update_key(keycode, xkb::KeyDirection::Down);
        key
    }

    fn active(&self, name: &str) -> bool {
        self.state
            .mod_name_is_active(name, xkb::STATE_MODS_EFFECTIVE)
    }

    /// Ctrl with a letter, on any layout, so that Ctrl+C interrupts on every
    /// keyboard.
    ///
    /// * The active layout's letter comes first: Ctrl+A is the key that
    ///   types `a`, on an AZERTY keyboard too.
    /// * On a Latin layout, a key that is no letter gives nothing, except a
    ///   letter outside ASCII on a letter key, such as Turkish `ı`, which
    ///   takes the letter of its position on a US keyboard.
    /// * On a layout that is not Latin (Russian, Greek, Hebrew, Arabic…),
    ///   the key takes its letter in the tuple's first Latin layout, such as
    ///   `fr` in `ru,fr`, and else, when the tuple has none, the letter of
    ///   its position on a US keyboard.
    ///
    /// Only Ctrl uses these letters; text is always the active layout's.
    fn ctrl_letter(&self, keycode: xkb::Keycode, sym: Keysym) -> Option<char> {
        if let Some(letter) = ctrl_letter(sym) {
            return Some(letter);
        }
        let active = self.state.key_get_layout(keycode);
        let active_is_latin = usize::try_from(active)
            .ok()
            .and_then(|layout| self.latin.get(layout).copied())
            .unwrap_or(false);
        if active_is_latin {
            return latin_letter(keycode, sym);
        }
        let first_latin = (0..)
            .zip(&self.latin)
            .find_map(|(layout, &latin)| latin.then_some(layout));
        match first_latin {
            Some(layout) => self
                .keymap
                .key_get_syms_by_level(keycode, layout, 0)
                .first()
                .and_then(|&other| latin_letter(keycode, other)),
            None => position_letter(keycode),
        }
    }

    fn press(&mut self, keycode: xkb::Keycode) -> Option<Key> {
        let sym = self.state.key_get_one_sym(keycode);
        if sym.is_modifier_key() || sym.raw() == 0 {
            return None;
        }
        if let Some(console) = switch_console(sym, self.active(xkb::MOD_NAME_ALT)) {
            return Some(Key::SwitchConsole(console));
        }
        if self.active(xkb::MOD_NAME_CTRL) && !self.active(xkb::MOD_NAME_ALT) {
            return self.ctrl_letter(keycode, sym).map(Key::Ctrl);
        }
        if let Some(named) = named(sym) {
            return Some(named);
        }
        if is_dead(sym) {
            return Some(Key::Dead);
        }
        if self.active(xkb::MOD_NAME_ALT) {
            // Alt with text is no character of the answer.
            return None;
        }
        let mut text = self.state.key_get_utf8(keycode);
        let key = single_char(&text).map(Key::Char);
        text.zeroize();
        key
    }
}

/// Whether a held key may repeat (the EnterGate guarantee).
const fn repeats(key: Key) -> bool {
    matches!(
        key,
        Key::Char(_) | Key::Backspace | Key::Up | Key::Down | Key::Left | Key::Right
    )
}

/// One printable character, or nothing.
fn single_char(text: &str) -> Option<char> {
    let mut chars = text.chars();
    let first = chars.next()?;
    (chars.next().is_none() && !first.is_control()).then_some(first)
}

/// The dead and compose family: every `dead_*` keysym of the xkbcommon
/// 0.9 table (0xfe50..=0xfe6f, 0xfe80..=0xfe8c, 0xfe90..=0xfe93, with the
/// unassigned codes between them), `Multi_key` (Compose, 0xff20) and the
/// input-method keys `Codeinput`, `SingleCandidate`, `MultipleCandidate`
/// and `PreviousCandidate`. Each gives [`Key::Dead`], refused visibly.
fn is_dead(sym: Keysym) -> bool {
    let raw = sym.raw();
    (0xfe50..=0xfe93).contains(&raw) || matches!(raw, 0xff20 | 0xff37 | 0xff3c..=0xff3e)
}

/// Ctrl with a letter, lower case.
fn ctrl_letter(sym: Keysym) -> Option<char> {
    let c = sym.key_char()?.to_ascii_lowercase();
    c.is_ascii_lowercase().then_some(c)
}

/// The letter keys of a US keyboard: the evdev code of each row's first
/// key, and the row's letters.
const LETTER_ROWS: [(u32, &[u8]); 3] = [(16, b"qwertyuiop"), (30, b"asdfghjkl"), (44, b"zxcvbnm")];

/// The XKB key codes of the 26 letter keys.
fn letter_keys() -> impl Iterator<Item = xkb::Keycode> {
    LETTER_ROWS.iter().flat_map(|&(first, letters)| {
        (first..)
            .take(letters.len())
            .map(|code| xkb::Keycode::new(code + EVDEV_OFFSET))
    })
}

/// Ctrl's letter for a key of a Latin layout: its own letter, else, for a
/// letter outside ASCII such as Turkish `ı`, its position's; else nothing.
fn latin_letter(keycode: xkb::Keycode, sym: Keysym) -> Option<char> {
    match sym.key_char() {
        Some(c) if c.is_alphabetic() && !c.is_ascii() => position_letter(keycode),
        _ => ctrl_letter(sym),
    }
}

/// The letter of a key's position on a US keyboard, for Ctrl only.
fn position_letter(keycode: xkb::Keycode) -> Option<char> {
    let code = keycode.raw().checked_sub(EVDEV_OFFSET)?;
    LETTER_ROWS.iter().find_map(|&(first, letters)| {
        let index = usize::try_from(code.checked_sub(first)?).ok()?;
        letters.get(index).map(|&letter| char::from(letter))
    })
}

/// Whether a layout types a Latin letter on most of the letter keys.
fn is_latin(keymap: &xkb::Keymap, layout: xkb::LayoutIndex) -> bool {
    let letters = letter_keys()
        .filter(|&key| {
            keymap
                .key_get_syms_by_level(key, layout, 0)
                .iter()
                .any(|&sym| ctrl_letter(sym).is_some())
        })
        .count();
    2 * letters >= letter_keys().count()
}

/// `XF86Switch_VT_n`, or Alt with Fn.
fn switch_console(sym: Keysym, alt: bool) -> Option<u8> {
    let raw = sym.raw();
    let first_vt = xkb::keysyms::KEY_XF86Switch_VT_1;
    if (first_vt..first_vt + 12).contains(&raw) {
        return u8::try_from(raw - first_vt + 1).ok();
    }
    if alt {
        return function(raw);
    }
    None
}

fn function(raw: u32) -> Option<u8> {
    let f1 = xkb::keysyms::KEY_F1;
    (f1..f1 + 12)
        .contains(&raw)
        .then(|| u8::try_from(raw - f1 + 1).ok())
        .flatten()
}

fn named(sym: Keysym) -> Option<Key> {
    use xkb::keysyms as k;
    let raw = sym.raw();
    Some(match raw {
        k::KEY_Return | k::KEY_KP_Enter => Key::Enter,
        k::KEY_Escape => Key::Escape,
        k::KEY_BackSpace => Key::Backspace,
        k::KEY_Delete | k::KEY_KP_Delete => Key::Delete,
        k::KEY_Tab | k::KEY_KP_Tab => Key::Tab,
        k::KEY_ISO_Left_Tab => Key::BackTab,
        k::KEY_Up | k::KEY_KP_Up => Key::Up,
        k::KEY_Down | k::KEY_KP_Down => Key::Down,
        k::KEY_Left | k::KEY_KP_Left => Key::Left,
        k::KEY_Right | k::KEY_KP_Right => Key::Right,
        k::KEY_Home | k::KEY_KP_Home => Key::Home,
        k::KEY_End | k::KEY_KP_End => Key::End,
        k::KEY_Prior | k::KEY_KP_Prior => Key::PageUp,
        k::KEY_Next | k::KEY_KP_Next => Key::PageDown,
        _ => return function(raw).map(Key::F),
    })
}

/// One grabbed keyboard.
struct Keyboard {
    path: PathBuf,
    device: RawDevice,
}

/// The keyboards under one devices directory, grabbed while input is held.
pub struct Keyboards {
    decoder: Decoder,
    directory: PathBuf,
    keyboards: Vec<Keyboard>,
    watch: Option<Inotify>,
}

impl Keyboards {
    /// Keyboards under `directory` (normally `/dev/input`), decoded with
    /// exactly `tuple`. Nothing is opened until [`KeyboardSet::grab_all`].
    ///
    /// # Errors
    ///
    /// As [`Decoder::new`].
    pub fn new(tuple: &XkbTuple, directory: PathBuf) -> io::Result<Self> {
        Ok(Self {
            decoder: Decoder::new(tuple)?,
            directory,
            keyboards: Vec::new(),
            watch: None,
        })
    }

    /// How many keyboards are grabbed.
    pub fn grabbed(&self) -> usize {
        self.keyboards.len()
    }

    /// Opens `path` and, when it is a keyboard, grabs it and discards what
    /// it had queued (the barrier). `Ok(false)` when it is gone, not an
    /// evdev device or not a keyboard; see the module documentation for
    /// the errors.
    fn admit(&mut self, path: &Path) -> Result<bool, Admission> {
        if !is_event_node(path) || self.keyboards.iter().any(|k| k.path == path) {
            return Ok(false);
        }
        let file = match OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
            .open(path)
        {
            Ok(file) => file,
            Err(error) if gone(&error) => return Ok(false),
            Err(error) => return Err(Admission::Open(error)),
        };
        let mut device = match RawDevice::from_fd(OwnedFd::from(file)) {
            Ok(device) => device,
            Err(error) if gone(&error) || not_evdev(&error) => return Ok(false),
            Err(error) => return Err(Admission::Open(error)),
        };
        if !is_keyboard(&device) {
            return Ok(false);
        }
        device.grab().map_err(Admission::Grab)?;
        // The barrier: nothing queued before the grab becomes a key. On an
        // error the device is dropped, which closes it and its grab.
        discard_queued(&mut device).map_err(Admission::Open)?;
        self.decoder.reset();
        self.keyboards.push(Keyboard {
            path: path.to_path_buf(),
            device,
        });
        Ok(true)
    }

    /// New nodes reported by the watch; each keyboard among them is grabbed
    /// before any of its events is read.
    fn hotplug(&mut self) -> Result<(), LossReason> {
        let Some(watch) = &mut self.watch else {
            return Ok(());
        };
        let mut buffer = [0u8; 4096];
        let mut names = Vec::new();
        loop {
            match watch.read_events(&mut buffer) {
                Ok(events) => {
                    let mut any = false;
                    for event in events {
                        any = true;
                        if event.mask.contains(EventMask::Q_OVERFLOW)
                            || event.mask.contains(EventMask::IGNORED)
                        {
                            // Events lost, or the watch is gone: a keyboard
                            // may have been missed.
                            return Err(LossReason::Keyboard);
                        }
                        if let Some(name) = event.name {
                            names.push(name.to_os_string());
                        }
                    }
                    if !any {
                        break;
                    }
                }
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => break,
                Err(_) => return Err(LossReason::Keyboard),
            }
        }
        let mut seen = HashSet::new();
        let mut admitted = false;
        for name in names {
            if seen.insert(name.clone()) {
                let path = self.directory.join(name);
                match self.admit(&path) {
                    Ok(keyboard) => admitted |= keyboard,
                    // Not readable yet: tried again at its ATTRIB.
                    Err(Admission::Open(error)) if not_yet(&error) => {}
                    Err(_) => return Err(LossReason::Keyboard),
                }
            }
        }
        // A keyboard plugged in is a change of input device: the
        // generation ends, and the retake grabs it with the others
        // (I18N-004: the keyboard proof is asked again).
        if admitted {
            return Err(LossReason::Keyboard);
        }
        Ok(())
    }
}

/// Why a node could not be admitted.
enum Admission {
    /// Opening, querying or draining it failed.
    Open(io::Error),
    /// `EVIOCGRAB` failed.
    Grab(io::Error),
}

/// The node is gone.
fn gone(error: &io::Error) -> bool {
    matches!(error.raw_os_error(), Some(libc::ENOENT | libc::ENODEV))
}

/// The node is not readable by this process (yet): permission denied.
fn not_yet(error: &io::Error) -> bool {
    matches!(error.raw_os_error(), Some(libc::EACCES | libc::EPERM))
}

/// The node answers no evdev query: it is no input device.
fn not_evdev(error: &io::Error) -> bool {
    matches!(error.raw_os_error(), Some(libc::ENOTTY | libc::EINVAL))
}

/// Reads and drops everything a device has queued.
fn discard_queued(device: &mut RawDevice) -> io::Result<()> {
    loop {
        match device.fetch_events() {
            Ok(events) => {
                if events.count() == 0 {
                    return Ok(());
                }
            }
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(()),
            Err(error) => return Err(error),
        }
    }
}

fn is_event_node(path: &Path) -> bool {
    path.file_name()
        .and_then(OsStr::to_str)
        .is_some_and(|name| name.starts_with("event"))
}

/// Whether the device can type: it reports key events with any code below
/// `BTN_MISC` (0x100), the range of keyboard keys. A split keyboard, a
/// keypad or a device with only some letters is admitted; a mouse or a
/// touchpad, which report only `BTN_*` codes, is not. Devices such as a
/// power button are admitted too and grabbed: fail closed, at the cost of
/// that button doing nothing while the gui holds its console.
fn is_keyboard(device: &RawDevice) -> bool {
    device.supported_events().contains(EventType::KEY)
        && device
            .supported_keys()
            .is_some_and(|keys| keys.iter().any(|key| key.code() < 0x100))
}

impl KeyboardSet for Keyboards {
    fn grab_all(&mut self) -> Result<(), GrabFailure> {
        let enumeration = |error: io::Error| GrabFailure {
            error,
            grabbed: 0,
            at_grab: false,
        };
        // Watch first, so that a keyboard plugged in during enumeration is
        // seen by one or the other.
        let watch = Inotify::init().map_err(enumeration)?;
        watch
            .watches()
            .add(
                &self.directory,
                WatchMask::CREATE | WatchMask::ATTRIB | WatchMask::MOVED_TO,
            )
            .map_err(enumeration)?;
        self.watch = Some(watch);
        let mut paths = Vec::new();
        for entry in std::fs::read_dir(&self.directory).map_err(enumeration)? {
            paths.push(entry.map_err(enumeration)?.path());
        }
        paths.sort();
        for path in paths {
            if let Err(admission) = self.admit(&path) {
                let (error, at_grab) = match admission {
                    Admission::Open(error) => (error, false),
                    Admission::Grab(error) => (error, true),
                };
                return Err(GrabFailure {
                    error,
                    grabbed: self.keyboards.len(),
                    at_grab,
                });
            }
        }
        // Nodes created between the listing and now are admitted (grabbed,
        // then drained) before input opens. What this guarantees, and what
        // it does not:
        // * every key the gui decodes comes from a device it grabbed, and
        //   no event queued before that grab is decoded;
        // * a node created after the watch's queue was last read is grabbed
        //   when the watch reports it, later; until then that keyboard is
        //   not the gui's. Its keys still reach no console, a getty or a
        //   shell while the gui holds its console: K_OFF turns every
        //   keyboard off for the console beneath, grabbed or not, and no
        //   other process reads input devices on the medium (a property of
        //   the NixOS integration, checked there). Physical exclusivity of
        //   a new device in that window is not claimed.
        if self.hotplug().is_err() {
            return Err(GrabFailure {
                error: io::Error::other("a keyboard may have been missed"),
                grabbed: self.keyboards.len(),
                at_grab: false,
            });
        }
        self.decoder.reset();
        Ok(())
    }

    fn release_all(&mut self) -> Outcome {
        let mut outcome = Outcome::Applied;
        for mut keyboard in self.keyboards.drain(..) {
            // A device already gone holds no grab. Closing the one descriptor
            // releases the grab too, as it is never duplicated or inherited.
            if let Err(e) = keyboard.device.ungrab() {
                if e.raw_os_error() != Some(libc::ENODEV) {
                    outcome = Outcome::Unknown;
                }
            }
        }
        self.watch = None;
        self.decoder.reset();
        outcome
    }

    fn fds(&self) -> Vec<BorrowedFd<'_>> {
        self.keyboards
            .iter()
            .map(|k| k.device.as_fd())
            .chain(self.watch.as_ref().map(AsFd::as_fd))
            .collect()
    }

    fn drain(&mut self, emit: &mut dyn FnMut(Key)) -> Result<(), LossReason> {
        self.hotplug()?;
        let Self {
            decoder, keyboards, ..
        } = self;
        for keyboard in keyboards.iter_mut() {
            let events = match keyboard.device.fetch_events() {
                Ok(events) => events,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => continue,
                Err(_) => return Err(LossReason::Keyboard),
            };
            for event in events {
                if event.event_type() == EventType::KEY {
                    if let Some(key) = decoder.decode(event.code(), event.value()) {
                        emit(key);
                    }
                } else if event.event_type() == EventType::SYNCHRONIZATION
                    && event.code() == SYN_DROPPED
                {
                    // Key state is unknown: the generation ends.
                    decoder.reset();
                    return Err(LossReason::Keyboard);
                }
            }
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.decoder.reset();
    }

    fn set_layout(&mut self, tuple: &XkbTuple) -> io::Result<()> {
        self.decoder = Decoder::new(tuple)?;
        Ok(())
    }
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "tests")]
mod tests {
    use super::*;

    /// The console owner's thread takes the keyboards (`spawn` needs Send).
    #[test]
    fn the_keyboards_can_move_to_the_owner_thread() {
        fn movable<T: Send>() {}
        movable::<Keyboards>();
    }

    const KEY_Q: u16 = 16;
    const KEY_E: u16 = 18;
    const KEY_C: u16 = 46;
    const KEY_I: u16 = 23;
    const KEY_M: u16 = 50;
    const KEY_ENTER: u16 = 28;
    const KEY_LEFTCTRL: u16 = 29;
    const KEY_LEFTSHIFT: u16 = 42;
    const KEY_LEFTALT: u16 = 56;
    const KEY_APOSTROPHE: u16 = 40;
    const KEY_F2: u16 = 60;
    const KEY_UP: u16 = 103;
    const KEY_ESC: u16 = 1;
    const KEY_BACKSPACE: u16 = 14;
    const KEY_RIGHTALT: u16 = 100;

    fn tuple(layout: &str, variant: &str) -> XkbTuple {
        XkbTuple {
            rules: "evdev".into(),
            model: "pc105".into(),
            layout: layout.into(),
            variant: variant.into(),
            options: String::new(),
        }
    }

    #[test]
    fn enter_and_the_other_acting_keys_never_repeat() {
        let mut us = Decoder::new(&tuple("us", "")).unwrap();
        assert_eq!(us.decode(KEY_ENTER, 1), Some(Key::Enter));
        assert_eq!(us.decode(KEY_ENTER, 2), None);
        us.decode(KEY_ENTER, 0);
        assert_eq!(us.decode(KEY_ESC, 1), Some(Key::Escape));
        assert_eq!(us.decode(KEY_ESC, 2), None);
        us.decode(KEY_ESC, 0);
        assert_eq!(us.decode(KEY_F2, 2), None);
        us.decode(KEY_LEFTCTRL, 1);
        assert_eq!(us.decode(KEY_C, 1), Some(Key::Ctrl('c')));
        assert_eq!(us.decode(KEY_C, 2), None);
        us.decode(KEY_C, 0);
        us.decode(KEY_LEFTCTRL, 0);
        // Text, Backspace and the arrows repeat.
        assert_eq!(us.decode(KEY_Q, 2), Some(Key::Char('q')));
        assert_eq!(us.decode(KEY_BACKSPACE, 2), Some(Key::Backspace));
        assert_eq!(us.decode(KEY_UP, 2), Some(Key::Up));
    }

    #[test]
    fn an_enter_held_across_a_barrier_needs_a_fresh_press() {
        let mut us = Decoder::new(&tuple("us", "")).unwrap();
        // Pressed before the barrier: that press is discarded with the
        // queue; afterwards only repeats arrive.
        us.reset();
        assert_eq!(us.decode(KEY_ENTER, 2), None);
        assert_eq!(us.decode(KEY_ENTER, 2), None);
        // Its release only updates a fresh state.
        assert_eq!(us.decode(KEY_ENTER, 0), None);
        assert_eq!(us.decode(KEY_ENTER, 1), Some(Key::Enter));
    }

    #[test]
    fn compose_is_refused_as_a_dead_key() {
        let mut compose = tuple("us", "");
        compose.options = "compose:ralt".into();
        let mut us = Decoder::new(&compose).unwrap();
        assert_eq!(tap(&mut us, KEY_RIGHTALT), Some(Key::Dead));
        assert_eq!(tap(&mut us, KEY_E), Some(Key::Char('e')));
    }

    fn tap(decoder: &mut Decoder, code: u16) -> Option<Key> {
        let key = decoder.decode(code, 1);
        decoder.decode(code, 0);
        key
    }

    #[test]
    fn the_exact_layout_is_used() {
        let mut fr = Decoder::new(&tuple("fr", "")).unwrap();
        assert_eq!(tap(&mut fr, KEY_Q), Some(Key::Char('a')));
        let mut us = Decoder::new(&tuple("us", "")).unwrap();
        assert_eq!(tap(&mut us, KEY_Q), Some(Key::Char('q')));
    }

    #[test]
    fn named_keys_shift_and_repeat() {
        let mut us = Decoder::new(&tuple("us", "")).unwrap();
        assert_eq!(tap(&mut us, KEY_ENTER), Some(Key::Enter));
        assert_eq!(tap(&mut us, KEY_UP), Some(Key::Up));
        assert_eq!(us.decode(KEY_LEFTSHIFT, 1), None);
        assert_eq!(us.decode(KEY_Q, 1), Some(Key::Char('Q')));
        assert_eq!(us.decode(KEY_Q, 2), Some(Key::Char('Q')));
        assert_eq!(us.decode(KEY_Q, 0), None);
        assert_eq!(us.decode(KEY_LEFTSHIFT, 0), None);
        assert_eq!(tap(&mut us, KEY_Q), Some(Key::Char('q')));
    }

    #[test]
    fn ctrl_letters_and_console_switches() {
        let mut us = Decoder::new(&tuple("us", "")).unwrap();
        us.decode(KEY_LEFTCTRL, 1);
        assert_eq!(tap(&mut us, KEY_C), Some(Key::Ctrl('c')));
        us.decode(KEY_LEFTALT, 1);
        assert_eq!(tap(&mut us, KEY_F2), Some(Key::SwitchConsole(2)));
        us.decode(KEY_LEFTCTRL, 0);
        assert_eq!(tap(&mut us, KEY_F2), Some(Key::SwitchConsole(2)));
        us.decode(KEY_LEFTALT, 0);
        assert_eq!(tap(&mut us, KEY_F2), Some(Key::F(2)));
    }

    #[test]
    fn ctrl_c_interrupts_on_a_layout_that_is_not_latin() {
        for layout in ["ru", "ua", "gr", "il", "ara"] {
            let mut decoder = Decoder::new(&tuple(layout, "")).unwrap();
            decoder.decode(KEY_LEFTCTRL, 1);
            assert_eq!(tap(&mut decoder, KEY_C), Some(Key::Ctrl('c')), "{layout}");
            assert_eq!(tap(&mut decoder, KEY_Q), Some(Key::Ctrl('q')), "{layout}");
            assert_eq!(tap(&mut decoder, KEY_F2), None, "{layout}");
            decoder.decode(KEY_LEFTCTRL, 0);
        }
        // Without Ctrl, the layout's own text.
        let mut ru = Decoder::new(&tuple("ru", "")).unwrap();
        assert_eq!(tap(&mut ru, KEY_C), Some(Key::Char('с')));
    }

    #[test]
    fn ctrl_takes_the_first_latin_layout_of_the_tuple() {
        // Russian is active; French gives the letter, not the US position.
        let mut both = Decoder::new(&tuple("ru,fr", "")).unwrap();
        both.decode(KEY_LEFTCTRL, 1);
        assert_eq!(tap(&mut both, KEY_Q), Some(Key::Ctrl('a')));
        assert_eq!(tap(&mut both, KEY_C), Some(Key::Ctrl('c')));
        // The Latin layout's letter outside ASCII takes its position, as
        // when that layout is active.
        let mut turkish = Decoder::new(&tuple("ru,tr", "")).unwrap();
        turkish.decode(KEY_LEFTCTRL, 1);
        assert_eq!(tap(&mut turkish, KEY_I), Some(Key::Ctrl('i')));
    }

    #[test]
    fn a_latin_layout_keeps_its_own_ctrl_letters() {
        let mut azerty = Decoder::new(&tuple("fr", "")).unwrap();
        azerty.decode(KEY_LEFTCTRL, 1);
        assert_eq!(tap(&mut azerty, KEY_Q), Some(Key::Ctrl('a')));
        // A key that is no letter gives nothing, as before.
        assert_eq!(tap(&mut azerty, KEY_M), None);
        assert_eq!(tap(&mut azerty, KEY_APOSTROPHE), None);
        assert_eq!(tap(&mut azerty, KEY_ENTER), None);
        // A letter outside ASCII on a letter key takes its position.
        let mut turkish = Decoder::new(&tuple("tr", "")).unwrap();
        turkish.decode(KEY_LEFTCTRL, 1);
        assert_eq!(tap(&mut turkish, KEY_I), Some(Key::Ctrl('i')));
    }

    #[test]
    fn layouts_are_latin_or_not() {
        let latin = |layout: &str| Decoder::new(&tuple(layout, "")).unwrap().latin;
        assert_eq!(latin("us"), [true]);
        assert_eq!(latin("fr"), [true]);
        assert_eq!(latin("tr"), [true]);
        assert_eq!(latin("ru"), [false]);
        assert_eq!(latin("il"), [false]);
        assert_eq!(latin("ru,fr"), [false, true]);
    }

    #[test]
    fn position_letters_follow_a_us_keyboard() {
        let letter = |code: u32| position_letter(xkb::Keycode::new(code + EVDEV_OFFSET));
        assert_eq!(letter(16), Some('q'));
        assert_eq!(letter(25), Some('p'));
        assert_eq!(letter(26), None);
        assert_eq!(letter(30), Some('a'));
        assert_eq!(letter(38), Some('l'));
        assert_eq!(letter(39), None);
        assert_eq!(letter(46), Some('c'));
        assert_eq!(letter(50), Some('m'));
        assert_eq!(letter(51), None);
        assert_eq!(letter(1), None);
        assert_eq!(letter_keys().count(), 26);
    }

    #[test]
    fn a_dead_key_is_never_composed() {
        let mut intl = Decoder::new(&tuple("us", "intl")).unwrap();
        assert_eq!(tap(&mut intl, KEY_APOSTROPHE), Some(Key::Dead));
        assert_eq!(tap(&mut intl, KEY_E), Some(Key::Char('e')));
    }

    #[test]
    fn reset_forgets_held_modifiers() {
        let mut us = Decoder::new(&tuple("us", "")).unwrap();
        us.decode(KEY_LEFTSHIFT, 1);
        us.reset();
        assert_eq!(tap(&mut us, KEY_Q), Some(Key::Char('q')));
    }

    #[test]
    fn no_fallback_for_an_unknown_or_empty_layout() {
        assert!(Decoder::new(&tuple("zz-no-such-layout", "")).is_err());
        assert!(Decoder::new(&tuple("", "")).is_err());
    }

    #[test]
    fn a_node_plugged_in_not_readable_yet_does_not_end_the_generation() {
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(format!("kms-keyboard-late-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut keyboards = Keyboards::new(&tuple("us", ""), dir.clone()).unwrap();
        keyboards.grab_all().unwrap();
        // As the kernel creates it, before udev: root only. (As root the
        // open succeeds and the empty file is no evdev device: skipped.)
        let node = dir.join("event7");
        std::fs::write(&node, b"").unwrap();
        std::fs::set_permissions(&node, std::fs::Permissions::from_mode(0o000)).unwrap();
        let mut keys = Vec::new();
        assert_eq!(keyboards.drain(&mut |k| keys.push(k)), Ok(()));
        // udev's change: readable now, and still no keyboard.
        std::fs::set_permissions(&node, std::fs::Permissions::from_mode(0o644)).unwrap();
        assert_eq!(keyboards.drain(&mut |k| keys.push(k)), Ok(()));
        assert_eq!(keyboards.grabbed(), 0);
        assert!(keys.is_empty());
        let _ = keyboards.release_all();
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn a_directory_without_keyboards_grabs_none() {
        let dir = std::env::temp_dir().join(format!("kms-keyboard-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("event0"), b"").unwrap();
        let mut keyboards = Keyboards::new(&tuple("us", ""), dir.clone()).unwrap();
        keyboards.grab_all().unwrap();
        assert_eq!(keyboards.grabbed(), 0);
        assert_eq!(keyboards.fds().len(), 1, "only the hotplug watch");
        let mut keys = Vec::new();
        keyboards.drain(&mut |k| keys.push(k)).unwrap();
        assert!(keys.is_empty());
        assert_eq!(keyboards.release_all(), Outcome::Applied);
        assert!(keyboards.fds().is_empty());
        let _ = std::fs::remove_dir_all(dir);
    }
}
