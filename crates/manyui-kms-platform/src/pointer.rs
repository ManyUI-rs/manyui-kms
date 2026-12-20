//! Grabbed evdev pointers: mice, touchpads, tablets and touch screens
//! (kms-graphical-renderer §6.2).
//!
//! [`Pointers`] is a set apart from the keyboards: every pointer under the
//! devices directory is opened read-only (`O_CLOEXEC`, `O_NONBLOCK`), never
//! duplicated, and grabbed exclusively (`EVIOCGRAB`) before any of its
//! events is read, including a pointer plugged in later; what it had queued
//! is discarded. [`Devices`] joins it to the [`Keyboards`] for the console
//! owner, which grabs and releases both together.
//!
//! A pointer never ends the generation and never touches the keyboards
//! (I18N-004): one that cannot be opened or grabbed is left out, one that
//! fails or disappears is dropped, a watch that overflows rescans the
//! directory. A pointer is public: it gives a position, the primary button
//! and wheel steps, never a history. Acting on what it points at is the
//! host's, on the frame on screen (the renderer's gate).
//!
//! [`Tracker`] turns evdev events into [`Pointer`] events in display
//! pixels, clamped:
//! * relative axes (`REL_X`, `REL_Y`), a mouse;
//! * absolute axes scaled from their range to the display (`ABS_X`,
//!   `ABS_Y`), a tablet (the QEMU `usb-tablet`) or a touch screen, where a
//!   touch (`BTN_TOUCH`) is the button;
//! * a touchpad (`INPUT_PROP_POINTER` with absolute axes) moves the pointer
//!   by the finger's motion, and only its physical button clicks;
//! * `BTN_LEFT` is the button; a release is given only after a press;
//! * `REL_WHEEL_HI_RES` gathered into whole steps (120 a step), or
//!   `REL_WHEEL` on a wheel without it.
//!
//! `SYN_DROPPED` discards the frame and the button state, without inventing
//! a release. At each grab and reset the state is forgotten and the pointer
//! is put at the display's centre.

use std::collections::HashSet;
use std::ffi::OsStr;
use std::fs::OpenOptions;
use std::io;
use std::os::fd::{AsFd, BorrowedFd, OwnedFd};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};

use evdev::raw_stream::RawDevice;
use evdev::{AbsoluteAxisCode, EventType, KeyCode, PropType, RelativeAxisCode};
use inotify::{EventMask, Inotify, WatchMask};
use manyui_kms_core::input::{Key, LossReason, Outcome, Pointer};

use crate::console::{GrabFailure, KeyboardSet};
use crate::keyboard::{Keyboards, XkbTuple};

const SYN_REPORT: u16 = 0;
const SYN_DROPPED: u16 = 3;
const REL_X: u16 = 0x00;
const REL_Y: u16 = 0x01;
const REL_WHEEL: u16 = 0x08;
const REL_WHEEL_HI_RES: u16 = 0x0b;
const ABS_X: u16 = 0x00;
const ABS_Y: u16 = 0x01;
const BTN_LEFT: u16 = 0x110;
const BTN_TOUCH: u16 = 0x14a;
/// A wheel step in `REL_WHEEL_HI_RES` units.
const HI_RES_STEP: i32 = 120;

/// How a device moves the pointer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Relative motion: a mouse.
    Relative,
    /// Absolute position over the display: a tablet or a touch screen.
    Absolute,
    /// Absolute finger position turned into motion: a touchpad.
    Touchpad,
}

/// What a device reports, read once when it is admitted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Axes {
    /// How it moves the pointer.
    pub mode: Mode,
    /// The range of `ABS_X`, when it has one.
    pub x: Option<(i32, i32)>,
    /// The range of `ABS_Y`, when it has one.
    pub y: Option<(i32, i32)>,
    /// It reports `REL_WHEEL_HI_RES` (`REL_WHEEL` is then ignored).
    pub hi_res: bool,
}

/// One pointer's state, shared by every device: one position, one button.
#[derive(Debug)]
pub struct Tracker {
    size: (u32, u32),
    x: i64,
    y: i64,
    /// The position last given.
    shown: Option<(u32, u32)>,
    pressed: bool,
    hi_res: i32,
    steps: i32,
    /// Events until the next `SYN_REPORT` are void (after `SYN_DROPPED`).
    dropping: bool,
    /// A touchpad finger's last position, while it touches.
    finger: (Option<i32>, Option<i32>),
}

impl Tracker {
    /// A pointer over a display of `size` pixels, at its centre.
    #[must_use]
    pub fn new(size: (u32, u32)) -> Self {
        let mut tracker = Self {
            size,
            x: i64::from(size.0 / 2),
            y: i64::from(size.1 / 2),
            shown: None,
            pressed: false,
            hi_res: 0,
            steps: 0,
            dropping: false,
            finger: (None, None),
        };
        tracker.reset();
        tracker
    }

    /// The display's size changed: the position is clamped to it.
    pub fn set_size(&mut self, size: (u32, u32)) {
        self.size = size;
        self.clamp();
    }

    /// Forgets the button, the wheel and any frame in progress. The
    /// position is kept: an absolute device does not report a position it
    /// already reported, so a click after a reset happens where the pointer
    /// is (see [`Tracker::place`]). The next report gives the position
    /// again.
    pub fn reset(&mut self) {
        self.clamp();
        self.shown = None;
        self.pressed = false;
        self.hi_res = 0;
        self.steps = 0;
        self.dropping = false;
        self.finger = (None, None);
    }

    fn clamp(&mut self) {
        let max_x = i64::from(self.size.0.saturating_sub(1));
        let max_y = i64::from(self.size.1.saturating_sub(1));
        self.x = self.x.clamp(0, max_x);
        self.y = self.y.clamp(0, max_y);
    }

    /// An absolute device's position read from the kernel (`x`, `y` in
    /// its units): the pointer is there. Relative devices and touchpads
    /// have no position of their own.
    pub fn place(&mut self, axes: &Axes, x: i32, y: i32) {
        if axes.mode != Mode::Absolute {
            return;
        }
        if let (Some(rx), Some(ry)) = (axes.x, axes.y) {
            self.x = Self::scale(x, rx, self.size.0);
            self.y = Self::scale(y, ry, self.size.1);
            self.shown = None;
        }
    }

    /// The position, when it changed since last given.
    fn flush_motion(&mut self, out: &mut Vec<Pointer>) {
        self.clamp();
        let at = (
            u32::try_from(self.x).unwrap_or(0),
            u32::try_from(self.y).unwrap_or(0),
        );
        if self.shown != Some(at) {
            self.shown = Some(at);
            out.push(Pointer::Moved { x: at.0, y: at.1 });
        }
    }

    /// `value` over `range`, scaled to `0..extent`.
    fn scale(value: i32, (min, max): (i32, i32), extent: u32) -> i64 {
        let span = i64::from(max) - i64::from(min);
        if span <= 0 {
            return 0;
        }
        (i64::from(value) - i64::from(min)) * i64::from(extent.saturating_sub(1)) / span
    }

    /// One evdev event of a device with `axes`; what it gives goes to `out`.
    pub fn event(
        &mut self,
        axes: &Axes,
        kind: EventType,
        code: u16,
        value: i32,
        out: &mut Vec<Pointer>,
    ) {
        if kind == EventType::SYNCHRONIZATION {
            match code {
                SYN_DROPPED => {
                    // State unknown: the frame is void, and so is a press
                    // (no release is invented for it).
                    self.dropping = true;
                    self.pressed = false;
                    self.hi_res = 0;
                    self.steps = 0;
                    self.finger = (None, None);
                }
                SYN_REPORT if self.dropping => self.dropping = false,
                SYN_REPORT => {
                    self.flush_motion(out);
                    if self.steps != 0 {
                        out.push(Pointer::Wheel { steps: self.steps });
                        self.steps = 0;
                    }
                }
                _ => {}
            }
            return;
        }
        if self.dropping {
            return;
        }
        match (kind, axes.mode) {
            (EventType::RELATIVE, _) => match code {
                REL_X => self.x += i64::from(value),
                REL_Y => self.y += i64::from(value),
                REL_WHEEL if !axes.hi_res => self.steps += value,
                REL_WHEEL_HI_RES if axes.hi_res => {
                    self.hi_res += value;
                    self.steps += self.hi_res / HI_RES_STEP;
                    self.hi_res %= HI_RES_STEP;
                }
                _ => {}
            },
            (EventType::ABSOLUTE, Mode::Absolute) => match (code, axes.x, axes.y) {
                (ABS_X, Some(range), _) => self.x = Self::scale(value, range, self.size.0),
                (ABS_Y, _, Some(range)) => self.y = Self::scale(value, range, self.size.1),
                _ => {}
            },
            (EventType::ABSOLUTE, Mode::Touchpad) => {
                // The finger's motion, scaled as if the pad were the display.
                let (last, range, extent) = match (code, axes.x, axes.y) {
                    (ABS_X, Some(range), _) => (&mut self.finger.0, range, self.size.0),
                    (ABS_Y, _, Some(range)) => (&mut self.finger.1, range, self.size.1),
                    _ => return,
                };
                let previous = last.replace(value);
                if let Some(previous) = previous {
                    let delta =
                        Self::scale(value, range, extent) - Self::scale(previous, range, extent);
                    if code == ABS_X {
                        self.x += delta;
                    } else {
                        self.y += delta;
                    }
                }
            }
            (EventType::KEY, mode) => {
                let button = code == BTN_LEFT || (code == BTN_TOUCH && mode == Mode::Absolute);
                if code == BTN_TOUCH && mode == Mode::Touchpad {
                    // A finger put down or lifted: motion starts afresh.
                    self.finger = (None, None);
                    return;
                }
                if !button || value == 2 {
                    return;
                }
                let pressed = value != 0;
                if pressed == self.pressed {
                    return;
                }
                // Where the button acts: the position first.
                self.flush_motion(out);
                self.pressed = pressed;
                out.push(Pointer::Button { pressed });
            }
            _ => {}
        }
    }
}

/// One grabbed pointer.
struct Device {
    path: PathBuf,
    device: RawDevice,
    axes: Axes,
}

/// The pointers under one devices directory, grabbed while input is held.
pub struct Pointers {
    directory: PathBuf,
    devices: Vec<Device>,
    watch: Option<Inotify>,
    tracker: Tracker,
}

impl Pointers {
    /// Pointers under `directory` (normally `/dev/input`) over a display of
    /// `size` pixels. Nothing is opened until [`Pointers::grab_all`].
    #[must_use]
    pub fn new(directory: PathBuf, size: (u32, u32)) -> Self {
        Self {
            directory,
            devices: Vec::new(),
            watch: None,
            tracker: Tracker::new(size),
        }
    }

    /// How many pointers are grabbed.
    #[must_use]
    pub fn grabbed(&self) -> usize {
        self.devices.len()
    }

    /// Opens `path` and, when it is a pointer, grabs it and discards what
    /// it had queued. Any failure leaves it out: `false`.
    fn admit(&mut self, path: &Path) -> bool {
        if !is_event_node(path) || self.devices.iter().any(|d| d.path == path) {
            return false;
        }
        let Ok(file) = OpenOptions::new()
            .read(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
            .open(path)
        else {
            return false;
        };
        let Ok(mut device) = RawDevice::from_fd(OwnedFd::from(file)) else {
            return false;
        };
        let Some(axes) = pointer_axes(&device) else {
            return false;
        };
        if device.grab().is_err() || discard_queued(&mut device).is_err() {
            // Dropping it closes it, and its grab with it.
            return false;
        }
        self.devices.push(Device {
            path: path.to_path_buf(),
            device,
            axes,
        });
        true
    }

    /// Admits every pointer under the directory not held yet.
    fn scan(&mut self) {
        let Ok(entries) = std::fs::read_dir(&self.directory) else {
            return;
        };
        let mut paths: Vec<PathBuf> = entries.filter_map(|e| e.ok().map(|e| e.path())).collect();
        paths.sort();
        for path in paths {
            self.admit(&path);
        }
    }

    /// Watches the directory, then grabs every pointer under it. Never
    /// fails: a pointer that cannot be held is left out.
    pub fn grab_all(&mut self) {
        self.watch = Inotify::init().ok().filter(|watch| {
            watch
                .watches()
                .add(
                    &self.directory,
                    WatchMask::CREATE | WatchMask::ATTRIB | WatchMask::MOVED_TO,
                )
                .is_ok()
        });
        self.scan();
        self.tracker.reset();
        self.sync();
    }

    /// Puts the pointer where an absolute device (a tablet, a touch screen)
    /// says it is: after a grab, a reset or a device plugged in, its next
    /// click may come with no motion (the kernel drops a report of the
    /// position it already has).
    fn sync(&mut self) {
        let Self {
            devices, tracker, ..
        } = self;
        for device in devices.iter().filter(|d| d.axes.mode == Mode::Absolute) {
            let Ok(state) = device.device.get_abs_state() else {
                continue;
            };
            if let (Some(x), Some(y)) =
                (state.get(usize::from(ABS_X)), state.get(usize::from(ABS_Y)))
            {
                tracker.place(&device.axes, x.value, y.value);
            }
        }
    }

    /// Releases every grab by closing the devices.
    pub fn release_all(&mut self) -> Outcome {
        let mut outcome = Outcome::Applied;
        for mut device in self.devices.drain(..) {
            if let Err(e) = device.device.ungrab() {
                if e.raw_os_error() != Some(libc::ENODEV) {
                    outcome = Outcome::Unknown;
                }
            }
        }
        self.watch = None;
        self.tracker.reset();
        outcome
    }

    /// Descriptors to poll: devices and the hotplug watch.
    pub fn fds(&self) -> Vec<BorrowedFd<'_>> {
        self.devices
            .iter()
            .map(|d| d.device.as_fd())
            .chain(self.watch.as_ref().map(AsFd::as_fd))
            .collect()
    }

    /// Forgets the button and the wheel; the position is kept, and read
    /// again from an absolute device.
    pub fn reset(&mut self) {
        self.tracker.reset();
        self.sync();
    }

    /// New nodes reported by the watch are admitted; an overflow rescans.
    fn hotplug(&mut self) {
        let Some(watch) = &mut self.watch else {
            return;
        };
        let mut buffer = [0u8; 4096];
        let mut names = Vec::new();
        let mut rescan = false;
        while let Ok(events) = watch.read_events(&mut buffer) {
            let mut any = false;
            for event in events {
                any = true;
                if event.mask.contains(EventMask::Q_OVERFLOW) {
                    rescan = true;
                } else if let Some(name) = event.name {
                    names.push(name.to_os_string());
                }
            }
            if !any {
                break;
            }
        }
        if rescan {
            self.scan();
            self.sync();
            return;
        }
        let mut seen = HashSet::new();
        let mut admitted = false;
        for name in names {
            if seen.insert(name.clone()) {
                let path = self.directory.join(name);
                admitted |= self.admit(&path);
            }
        }
        if admitted {
            // A tablet plugged in: the pointer is where it says.
            self.sync();
        }
    }

    /// Reads what is ready. A pointer that fails is dropped.
    pub fn drain(&mut self, emit: &mut dyn FnMut(Pointer)) {
        self.hotplug();
        let mut out = Vec::new();
        let Self {
            devices, tracker, ..
        } = self;
        devices.retain_mut(|device| {
            let events = match device.device.fetch_events() {
                Ok(events) => events,
                Err(e) if e.kind() == io::ErrorKind::WouldBlock => return true,
                Err(_) => return false,
            };
            for event in events {
                tracker.event(
                    &device.axes,
                    event.event_type(),
                    event.code(),
                    event.value(),
                    &mut out,
                );
            }
            true
        });
        for event in out {
            emit(event);
        }
    }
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

/// How `device` moves a pointer, or `None` when it is no pointer. A device
/// that can type (a key below `BTN_MISC`) is the keyboards', never a
/// pointer: it is grabbed once, there.
fn pointer_axes(device: &RawDevice) -> Option<Axes> {
    let keys = device.supported_keys()?;
    if keys.iter().any(|key| key.code() < 0x100) {
        return None;
    }
    let left = keys.contains(KeyCode::BTN_LEFT);
    let touch = keys.contains(KeyCode::BTN_TOUCH);
    let rel = device.supported_relative_axes();
    let has_rel = |code: RelativeAxisCode| rel.is_some_and(|axes| axes.contains(code));
    let hi_res = has_rel(RelativeAxisCode::REL_WHEEL_HI_RES);
    if left && has_rel(RelativeAxisCode::REL_X) && has_rel(RelativeAxisCode::REL_Y) {
        return Some(Axes {
            mode: Mode::Relative,
            x: None,
            y: None,
            hi_res,
        });
    }
    let state = device.get_abs_state().ok()?;
    let range = |code: u16| {
        let info = state.get(usize::from(code))?;
        (info.maximum > info.minimum).then_some((info.minimum, info.maximum))
    };
    let abs = device.supported_absolute_axes()?;
    let (x, y) = (
        abs.contains(AbsoluteAxisCode::ABS_X)
            .then(|| range(ABS_X))
            .flatten(),
        abs.contains(AbsoluteAxisCode::ABS_Y)
            .then(|| range(ABS_Y))
            .flatten(),
    );
    if x.is_none() || y.is_none() {
        return None;
    }
    let mode = if device.properties().contains(PropType::POINTER) {
        if !left {
            return None;
        }
        Mode::Touchpad
    } else if left || touch {
        Mode::Absolute
    } else {
        return None;
    };
    Some(Axes { mode, x, y, hi_res })
}

/// The keyboards and the pointers, grabbed and released together by the
/// console owner. The keyboards' outcome is the set's; a pointer never
/// fails an acquisition.
pub struct Devices {
    keyboards: Keyboards,
    pointers: Pointers,
}

impl Devices {
    /// Keyboards decoded with exactly `tuple` and pointers over a display
    /// of `size` pixels, all under `directory`.
    ///
    /// # Errors
    ///
    /// As [`Keyboards::new`].
    pub fn new(tuple: &XkbTuple, directory: PathBuf, size: (u32, u32)) -> io::Result<Self> {
        Ok(Self {
            keyboards: Keyboards::new(tuple, directory.clone())?,
            pointers: Pointers::new(directory, size),
        })
    }
}

impl KeyboardSet for Devices {
    fn grab_all(&mut self) -> Result<(), GrabFailure> {
        self.keyboards.grab_all()?;
        self.pointers.grab_all();
        Ok(())
    }

    fn release_all(&mut self) -> Outcome {
        let keyboards = self.keyboards.release_all();
        let pointers = self.pointers.release_all();
        if keyboards == Outcome::Applied && pointers != Outcome::Applied {
            // A pointer still grabbed is an outcome not known either.
            return pointers;
        }
        keyboards
    }

    fn fds(&self) -> Vec<BorrowedFd<'_>> {
        let mut fds = self.keyboards.fds();
        fds.extend(self.pointers.fds());
        fds
    }

    fn drain(&mut self, emit: &mut dyn FnMut(Key)) -> Result<(), LossReason> {
        self.keyboards.drain(emit)
    }

    fn reset(&mut self) {
        self.keyboards.reset();
        self.pointers.reset();
    }

    fn set_layout(&mut self, tuple: &XkbTuple) -> io::Result<()> {
        self.keyboards.set_layout(tuple)
    }

    fn drain_pointer(&mut self, emit: &mut dyn FnMut(Pointer)) {
        self.pointers.drain(emit);
    }
}

#[cfg(test)]
#[expect(clippy::unwrap_used, reason = "tests")]
mod tests {
    use super::*;

    const MOUSE: Axes = Axes {
        mode: Mode::Relative,
        x: None,
        y: None,
        hi_res: true,
    };
    const TABLET: Axes = Axes {
        mode: Mode::Absolute,
        x: Some((0, 32767)),
        y: Some((0, 32767)),
        hi_res: false,
    };
    const PAD: Axes = Axes {
        mode: Mode::Touchpad,
        x: Some((0, 1000)),
        y: Some((0, 1000)),
        hi_res: false,
    };

    fn feed(tracker: &mut Tracker, axes: &Axes, events: &[(EventType, u16, i32)]) -> Vec<Pointer> {
        let mut out = Vec::new();
        for &(kind, code, value) in events {
            tracker.event(axes, kind, code, value, &mut out);
        }
        out
    }

    const SYN: (EventType, u16, i32) = (EventType::SYNCHRONIZATION, SYN_REPORT, 0);

    fn buttons(out: &[Pointer]) -> Vec<Pointer> {
        out.iter()
            .copied()
            .filter(|e| matches!(e, Pointer::Button { .. }))
            .collect()
    }

    #[test]
    fn a_mouse_moves_from_the_centre_and_is_clamped() {
        let mut t = Tracker::new((800, 600));
        let out = feed(
            &mut t,
            &MOUSE,
            &[
                (EventType::RELATIVE, REL_X, 10),
                (EventType::RELATIVE, REL_Y, -5),
                SYN,
            ],
        );
        assert_eq!(out, [Pointer::Moved { x: 410, y: 295 }]);
        let out = feed(
            &mut t,
            &MOUSE,
            &[
                (EventType::RELATIVE, REL_X, -5000),
                (EventType::RELATIVE, REL_Y, 5000),
                SYN,
            ],
        );
        assert_eq!(out, [Pointer::Moved { x: 0, y: 599 }]);
        // No motion, nothing given.
        assert!(feed(&mut t, &MOUSE, &[SYN]).is_empty());
    }

    #[test]
    fn a_tablet_is_scaled_to_the_display() {
        let mut t = Tracker::new((1024, 768));
        let out = feed(
            &mut t,
            &TABLET,
            &[
                (EventType::ABSOLUTE, ABS_X, 32767),
                (EventType::ABSOLUTE, ABS_Y, 0),
                SYN,
            ],
        );
        assert_eq!(out, [Pointer::Moved { x: 1023, y: 0 }]);
        let out = feed(&mut t, &TABLET, &[(EventType::ABSOLUTE, ABS_X, 16384), SYN]);
        assert_eq!(out, [Pointer::Moved { x: 511, y: 0 }]);
    }

    #[test]
    fn the_button_comes_after_the_position_and_a_release_only_after_a_press() {
        let mut t = Tracker::new((100, 100));
        // A release with no press is not given (the first frame gives the
        // position only).
        let out = feed(&mut t, &TABLET, &[(EventType::KEY, BTN_LEFT, 0), SYN]);
        assert_eq!(out, [Pointer::Moved { x: 50, y: 50 }]);
        let out = feed(
            &mut t,
            &TABLET,
            &[
                (EventType::ABSOLUTE, ABS_X, 0),
                (EventType::ABSOLUTE, ABS_Y, 0),
                (EventType::KEY, BTN_LEFT, 1),
                SYN,
            ],
        );
        assert_eq!(
            out,
            [
                Pointer::Moved { x: 0, y: 0 },
                Pointer::Button { pressed: true }
            ]
        );
        // Autorepeat and a second press are not given.
        assert!(feed(
            &mut t,
            &TABLET,
            &[
                (EventType::KEY, BTN_LEFT, 2),
                (EventType::KEY, BTN_LEFT, 1),
                SYN
            ]
        )
        .is_empty());
        let out = feed(&mut t, &TABLET, &[(EventType::KEY, BTN_LEFT, 0), SYN]);
        assert_eq!(out, [Pointer::Button { pressed: false }]);
    }

    #[test]
    fn a_touch_screen_touch_is_the_button() {
        let mut t = Tracker::new((100, 100));
        let out = feed(&mut t, &TABLET, &[(EventType::KEY, BTN_TOUCH, 1), SYN]);
        assert_eq!(
            out,
            [
                Pointer::Moved { x: 50, y: 50 },
                Pointer::Button { pressed: true }
            ]
        );
    }

    #[test]
    fn a_dropped_frame_forgets_the_press_without_a_release() {
        let mut t = Tracker::new((100, 100));
        let _ = feed(&mut t, &MOUSE, &[(EventType::KEY, BTN_LEFT, 1), SYN]);
        let out = feed(
            &mut t,
            &MOUSE,
            &[
                (EventType::RELATIVE, REL_X, 5),
                (EventType::SYNCHRONIZATION, SYN_DROPPED, 0),
                (EventType::RELATIVE, REL_X, 7),
                (EventType::KEY, BTN_LEFT, 0),
                SYN,
                (EventType::KEY, BTN_LEFT, 0),
                SYN,
            ],
        );
        assert!(buttons(&out).is_empty(), "{out:?}");
    }

    #[test]
    fn hi_res_wheel_steps_are_gathered_and_plain_steps_ignored() {
        let mut t = Tracker::new((100, 100));
        let out = feed(
            &mut t,
            &MOUSE,
            &[
                (EventType::RELATIVE, REL_WHEEL, 1),
                (EventType::RELATIVE, REL_WHEEL_HI_RES, 60),
                SYN,
                (EventType::RELATIVE, REL_WHEEL_HI_RES, 60),
                SYN,
                (EventType::RELATIVE, REL_WHEEL_HI_RES, -240),
                SYN,
            ],
        );
        assert_eq!(
            out,
            [
                Pointer::Moved { x: 50, y: 50 },
                Pointer::Wheel { steps: 1 },
                Pointer::Wheel { steps: -2 }
            ]
        );
        let plain = Axes {
            hi_res: false,
            ..MOUSE
        };
        let out = feed(&mut t, &plain, &[(EventType::RELATIVE, REL_WHEEL, -1), SYN]);
        assert_eq!(out, [Pointer::Wheel { steps: -1 }]);
    }

    #[test]
    fn a_touchpad_moves_by_the_finger_and_its_touch_is_no_click() {
        let mut t = Tracker::new((1001, 1001));
        let out = feed(
            &mut t,
            &PAD,
            &[
                (EventType::KEY, BTN_TOUCH, 1),
                (EventType::ABSOLUTE, ABS_X, 900),
                SYN,
                (EventType::ABSOLUTE, ABS_X, 910),
                SYN,
                (EventType::KEY, BTN_TOUCH, 0),
                (EventType::KEY, BTN_TOUCH, 1),
                (EventType::ABSOLUTE, ABS_X, 100),
                SYN,
            ],
        );
        // The first contact and the new one only set the finger; the
        // motion between them moves the pointer.
        assert_eq!(
            out,
            [
                Pointer::Moved { x: 500, y: 500 },
                Pointer::Moved { x: 510, y: 500 }
            ]
        );
    }

    #[test]
    fn a_reset_keeps_the_position_and_forgets_the_button() {
        let mut t = Tracker::new((100, 100));
        let _ = feed(
            &mut t,
            &MOUSE,
            &[
                (EventType::RELATIVE, REL_X, 20),
                (EventType::KEY, BTN_LEFT, 1),
                SYN,
            ],
        );
        t.reset();
        let out = feed(&mut t, &MOUSE, &[(EventType::KEY, BTN_LEFT, 0), SYN]);
        assert_eq!(out, [Pointer::Moved { x: 70, y: 50 }], "no release");
        let out = feed(&mut t, &MOUSE, &[(EventType::RELATIVE, REL_X, 1), SYN]);
        assert_eq!(out, [Pointer::Moved { x: 71, y: 50 }]);
    }

    #[test]
    fn a_tablet_click_after_a_reset_lands_where_the_tablet_is() {
        // The kernel drops a report of the position a tablet already has:
        // after a reset (a new layout, a return), a click at the same
        // place comes with no motion at all.
        let mut t = Tracker::new((1024, 768));
        let _ = feed(
            &mut t,
            &TABLET,
            &[
                (EventType::ABSOLUTE, ABS_X, 32767),
                (EventType::ABSOLUTE, ABS_Y, 32767),
                SYN,
            ],
        );
        t.reset();
        // What the kernel reports for the device (EVIOCGABS).
        t.place(&TABLET, 32767, 32767);
        let out = feed(&mut t, &TABLET, &[(EventType::KEY, BTN_LEFT, 1), SYN]);
        assert_eq!(
            out,
            [
                Pointer::Moved { x: 1023, y: 767 },
                Pointer::Button { pressed: true }
            ]
        );
    }

    #[test]
    fn a_directory_without_pointers_holds_none() {
        let dir = std::env::temp_dir().join(format!("kms-pointer-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("event0"), b"").unwrap();
        let mut pointers = Pointers::new(dir.clone(), (100, 100));
        pointers.grab_all();
        assert_eq!(pointers.grabbed(), 0);
        let mut events = Vec::new();
        pointers.drain(&mut |e| events.push(e));
        assert!(events.is_empty());
        assert_eq!(pointers.release_all(), Outcome::Applied);
        assert!(pointers.fds().is_empty());
        let _ = std::fs::remove_dir_all(dir);
    }

    /// The console owner's thread takes the devices (`spawn` needs Send).
    #[test]
    fn the_devices_can_move_to_the_owner_thread() {
        fn movable<T: Send>() {}
        movable::<Devices>();
    }
}
