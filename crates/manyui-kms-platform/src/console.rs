//! The virtual-console owner (Installer `kms-input.md` §4 to §7).
//!
//! One thread owns the console: it alone opens and closes generations of
//! the [`InputWord`], applies and restores the console modes in order,
//! grabs and releases keyboards, drops and regains DRM master, and sends
//! [`Event`]s to the host through a bounded channel.
//!
//! The seams below let the order of steps, their outcomes and every
//! injected failure be tested with doubles; the real implementations are
//! [`sys`](crate::sys) ioctls, [`Keyboards`](crate::keyboard::Keyboards)
//! and [`Master`](crate::display::Master).

use std::io;
use std::os::fd::BorrowedFd;

use manyui_kms_core::input::{Key, LossReason, Outcome};

/// The console ioctls the owner needs, on its own virtual console.
pub trait ConsoleOps {
    /// `VT_GETMODE`: (mode, relsig, acqsig).
    fn vt_mode(&self) -> io::Result<VtMode>;
    /// `VT_SETMODE`.
    fn set_vt_mode(&self, mode: VtMode) -> io::Result<()>;
    /// `KDGETMODE`.
    fn display_mode(&self) -> io::Result<i32>;
    /// `KDSETMODE`.
    fn set_display_mode(&self, mode: i32) -> io::Result<()>;
    /// `KDGKBMODE`.
    fn keyboard_mode(&self) -> io::Result<i32>;
    /// `KDSKBMODE`.
    fn set_keyboard_mode(&self, mode: i32) -> io::Result<()>;
    /// `VT_RELDISP` with 1 (release) or `VT_ACKACQ`.
    fn release_display(&self, value: i32) -> io::Result<()>;
    /// `VT_GETSTATE`: the active console's number.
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
    /// Whether writes wait for the console to be active.
    pub waitv: i8,
    /// Signal sent when a release is requested.
    pub relsig: i16,
    /// Signal sent when the console is acquired.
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
}

/// DRM master, dropped while the console is away.
pub trait MasterOps: Send {
    /// Becomes DRM master again.
    fn acquire(&self) -> io::Result<()>;
    /// Drops DRM master.
    fn release(&self) -> io::Result<()>;
}
