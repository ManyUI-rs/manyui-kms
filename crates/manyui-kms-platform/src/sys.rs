//! Linux virtual-console ioctls on one console the platform owns.
//!
//! The only unsafe code of the crate: each `ioctl` call is allowed on its
//! own, with the Linux UAPI type it reads or writes. The descriptor is
//! checked to be a virtual console (`/dev/ttyN`, major 4, minor 1 to 63)
//! before any of these ioctls receives a payload, since another character
//! device may give the same request number another meaning.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::sync::Mutex;

use rustix::termios::{LocalModes, OptionalActions, QueueSelector, SpecialCodeIndex, Termios};

use crate::console::{ConsoleOps, VtMode};

#[cfg(not(all(
    target_os = "linux",
    target_env = "gnu",
    any(target_arch = "x86_64", target_arch = "aarch64")
)))]
compile_error!("the console ioctls are written for x86_64 and aarch64 GNU/Linux");

// Linux UAPI <linux/vt.h> and <linux/kd.h>.
const VT_GETMODE: libc::Ioctl = 0x5601;
const VT_SETMODE: libc::Ioctl = 0x5602;
const VT_GETSTATE: libc::Ioctl = 0x5603;
const VT_RELDISP: libc::Ioctl = 0x5605;
const VT_ACTIVATE: libc::Ioctl = 0x5606;
const KDSETMODE: libc::Ioctl = 0x4B3A;
const KDGETMODE: libc::Ioctl = 0x4B3B;
const KDGKBMODE: libc::Ioctl = 0x4B44;
const KDSKBMODE: libc::Ioctl = 0x4B45;

/// `KD_TEXT`: the console draws its text.
pub const KD_TEXT: i32 = 0;
/// `KD_GRAPHICS`: the console draws nothing.
pub const KD_GRAPHICS: i32 = 1;
/// `K_OFF`: the console keyboard delivers nothing.
pub const K_OFF: i32 = 0x04;
/// `VT_AUTO`: the kernel switches consoles on its own.
pub const VT_AUTO: i8 = 0;
/// `VT_PROCESS`: switches wait for the owner's acknowledgement.
pub const VT_PROCESS: i8 = 1;
/// `VT_ACKACQ`: acknowledges an acquisition through `VT_RELDISP`.
pub const VT_ACKACQ: i32 = 2;

/// `struct vt_mode`.
#[repr(C)]
#[derive(Default)]
struct RawVtMode {
    // `char` in the kernel's header; only the layout matters here.
    mode: i8,
    waitv: i8,
    relsig: libc::c_short,
    acqsig: libc::c_short,
    frsig: libc::c_short,
}

/// `struct vt_stat`.
#[repr(C)]
#[derive(Default)]
struct VtStat {
    active: libc::c_ushort,
    signal: libc::c_ushort,
    state: libc::c_ushort,
}

/// One virtual console, opened by the platform.
#[derive(Debug)]
pub struct Tty {
    file: File,
    number: u16,
    /// The termios found at the first [`ConsoleOps::quiet_input`].
    saved: Mutex<Option<Termios>>,
}

impl Tty {
    /// Opens `/dev/ttyN` for reading and writing, close-on-exec, without
    /// making it the controlling terminal, and checks it is a virtual
    /// console other than `tty0`.
    pub fn open(path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOCTTY | libc::O_CLOEXEC)
            .open(path)?;
        let stat = rustix::fs::fstat(&file)?;
        let kind = rustix::fs::FileType::from_raw_mode(stat.st_mode);
        let major = rustix::fs::major(stat.st_rdev);
        let minor = rustix::fs::minor(stat.st_rdev);
        if kind != rustix::fs::FileType::CharacterDevice || major != 4 || !(1..=63).contains(&minor)
        {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "not a numbered Linux virtual console",
            ));
        }
        let number = u16::try_from(minor)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "console number"))?;
        Ok(Self {
            file,
            number,
            saved: Mutex::new(None),
        })
    }

    /// An ioctl whose argument is an integer, not a pointer.
    #[allow(unsafe_code)]
    fn ioctl_value(&self, request: libc::Ioctl, value: libc::c_ulong) -> io::Result<()> {
        // SAFETY: the descriptor is a virtual console borrowed for the call,
        // and these requests (VT_RELDISP, VT_ACTIVATE, KDSETMODE, KDSKBMODE)
        // take their argument by value: no memory is read or written.
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), request, value) };
        if rc < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    /// An ioctl that writes one `c_int` (KDGETMODE, KDGKBMODE).
    #[allow(unsafe_code)]
    fn ioctl_read_int(&self, request: libc::Ioctl) -> io::Result<i32> {
        let mut value: libc::c_int = 0;
        // SAFETY: KDGETMODE and KDGKBMODE write one c_int through the
        // pointer, which points to a live, writable c_int.
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), request, &mut value) };
        if rc < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(value)
        }
    }
}

impl ConsoleOps for Tty {
    #[allow(unsafe_code)]
    fn vt_mode(&self) -> io::Result<VtMode> {
        let mut raw = RawVtMode::default();
        // SAFETY: VT_GETMODE writes one `struct vt_mode`, whose layout
        // RawVtMode reproduces, through a pointer to a live value.
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), VT_GETMODE, &mut raw) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(VtMode {
            mode: raw.mode,
            waitv: raw.waitv,
            relsig: raw.relsig,
            acqsig: raw.acqsig,
            frsig: raw.frsig,
        })
    }

    #[allow(unsafe_code)]
    fn set_vt_mode(&self, mode: VtMode) -> io::Result<()> {
        let raw = RawVtMode {
            mode: mode.mode,
            waitv: mode.waitv,
            relsig: mode.relsig,
            acqsig: mode.acqsig,
            frsig: mode.frsig,
        };
        // SAFETY: VT_SETMODE reads one `struct vt_mode` through a pointer to
        // a live value of that layout.
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), VT_SETMODE, &raw) };
        if rc < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }

    fn display_mode(&self) -> io::Result<i32> {
        self.ioctl_read_int(KDGETMODE)
    }

    fn set_display_mode(&self, mode: i32) -> io::Result<()> {
        self.ioctl_value(KDSETMODE, int_arg(mode)?)
    }

    fn keyboard_mode(&self) -> io::Result<i32> {
        self.ioctl_read_int(KDGKBMODE)
    }

    fn set_keyboard_mode(&self, mode: i32) -> io::Result<()> {
        self.ioctl_value(KDSKBMODE, int_arg(mode)?)
    }

    fn release_display(&self, value: i32) -> io::Result<()> {
        self.ioctl_value(VT_RELDISP, int_arg(value)?)
    }

    #[allow(unsafe_code)]
    fn active(&self) -> io::Result<u16> {
        let mut stat = VtStat::default();
        // SAFETY: VT_GETSTATE writes one `struct vt_stat` through a pointer
        // to a live value of that layout.
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), VT_GETSTATE, &mut stat) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        let _ = (stat.signal, stat.state);
        Ok(stat.active)
    }

    fn activate(&self, console: u16) -> io::Result<()> {
        self.ioctl_value(VT_ACTIVATE, libc::c_ulong::from(console))
    }

    fn number(&self) -> u16 {
        self.number
    }

    fn quiet_input(&self) -> io::Result<()> {
        let mut saved = self
            .saved
            .lock()
            .map_err(|_| unknown("termios lock poisoned"))?;
        let current = rustix::termios::tcgetattr(&self.file)?;
        let original = saved.get_or_insert_with(|| current.clone()).clone();
        let mut quiet = original.clone();
        quiet.local_modes &= !QUIET;
        self.set_confirmed(&quiet, &current)
    }

    fn flush_input(&self) -> io::Result<()> {
        rustix::termios::tcflush(&self.file, QueueSelector::IFlush)?;
        Ok(())
    }

    fn restore_input(&self) -> io::Result<()> {
        let saved = self
            .saved
            .lock()
            .map_err(|_| unknown("termios lock poisoned"))?;
        let Some(original) = saved.as_ref() else {
            return Ok(());
        };
        let current = rustix::termios::tcgetattr(&self.file)?;
        self.set_confirmed(original, &current)
    }
}

/// The local modes cleared while the gui holds its console.
const QUIET: LocalModes = LocalModes::ECHO
    .union(LocalModes::ECHONL)
    .union(LocalModes::ICANON)
    .union(LocalModes::ISIG);

impl Tty {
    /// `tcsetattr`, confirmed by reading back (§4): success needs every
    /// mode field read back (input, output, control, local, and the
    /// special characters) equal to `target`; an error counts as no effect
    /// only with a proving errno and every field read back equal to
    /// `before`. Anything else is reported as an unknown outcome.
    fn set_confirmed(
        &self,
        target: &rustix::termios::Termios,
        before: &rustix::termios::Termios,
    ) -> io::Result<()> {
        let set = rustix::termios::tcsetattr(&self.file, OptionalActions::Now, target);
        let read = rustix::termios::tcgetattr(&self.file);
        match (set, read) {
            (Ok(()), Ok(read)) if same(&read, target) => Ok(()),
            (Err(error), Ok(read)) if same(&read, before) => {
                // Passed on with its errno; the owner decides whether it
                // proves no effect.
                Err(error.into())
            }
            _ => Err(unknown("termios not confirmed")),
        }
    }
}

/// Whether two termios agree on the fields compared: the four mode words
/// and the sixteen special characters of [`SPECIAL`]. The line discipline,
/// the speeds and `VSWTC` are not compared: acquisition changes only the
/// local modes, so these stay as they were read.
fn same(a: &rustix::termios::Termios, b: &rustix::termios::Termios) -> bool {
    a.input_modes == b.input_modes
        && a.output_modes == b.output_modes
        && a.control_modes == b.control_modes
        && a.local_modes == b.local_modes
        && SPECIAL
            .iter()
            .all(|index| a.special_codes[*index] == b.special_codes[*index])
}

/// The special characters compared; any other is not read back.
const SPECIAL: [SpecialCodeIndex; 16] = [
    SpecialCodeIndex::VINTR,
    SpecialCodeIndex::VQUIT,
    SpecialCodeIndex::VERASE,
    SpecialCodeIndex::VKILL,
    SpecialCodeIndex::VEOF,
    SpecialCodeIndex::VTIME,
    SpecialCodeIndex::VMIN,
    SpecialCodeIndex::VSTART,
    SpecialCodeIndex::VSTOP,
    SpecialCodeIndex::VSUSP,
    SpecialCodeIndex::VEOL,
    SpecialCodeIndex::VREPRINT,
    SpecialCodeIndex::VDISCARD,
    SpecialCodeIndex::VWERASE,
    SpecialCodeIndex::VLNEXT,
    SpecialCodeIndex::VEOL2,
];

/// An error that proves nothing: no errno, classified unknown.
fn unknown(what: &str) -> io::Error {
    io::Error::other(what)
}

/// A non-negative ioctl value.
fn int_arg(value: i32) -> io::Result<libc::c_ulong> {
    libc::c_ulong::try_from(value)
        .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "negative ioctl value"))
}
