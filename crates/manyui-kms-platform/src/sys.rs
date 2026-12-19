//! Linux virtual-console ioctls on one console the platform owns, and the
//! memory calls that keep a private screen's pixels in this process
//! (MUI-050).
//!
//! The only unsafe code of the crate: each `ioctl` call is allowed on its
//! own, with the Linux UAPI type it reads or writes. The descriptor is
//! checked to be a virtual console (`/dev/ttyN`, major 4, minor 1 to 63)
//! before any of these ioctls receives a payload, since another character
//! device may give the same request number another meaning.
//!
//! The memory calls (`mlock`, `munlock`, `madvise` with `MADV_DONTFORK`,
//! `MADV_DOFORK`, `MADV_DONTDUMP`, `MADV_DODUMP`, and `prctl` with
//! `PR_SET_DUMPABLE`) neither read nor write the memory they name and
//! never change its contents: on a range that is not mapped they fail with
//! `ENOMEM`. Their safety does not depend on the address they are given;
//! what they change is only whether the pages may be swapped out, copied
//! into a child or written to a core dump.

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

/// Whole pages of this process's memory that hold private pixels: locked
/// in RAM (`mlock`) and kept out of children and core dumps
/// (`MADV_DONTFORK`, `MADV_DONTDUMP`), from [`Pinned::pin`] until
/// [`Pinned::unpin`] or drop (MUI-050 item 6).
///
/// For `manyui-raster`'s `PrivateFrame`, in this order: pin
/// `frame.memory()` before the first private draw, and fail closed if
/// that fails; wipe the frame; unpin; only then drop the frame, so that
/// its pages go back to the allocator as ordinary memory. The range must
/// belong to the caller alone: unpinning clears the flags on every page of
/// it, whoever set them.
#[derive(Debug)]
#[must_use = "dropping it unpins the range at once"]
pub struct Pinned {
    address: usize,
    length: usize,
    /// The flags may be set: undone once, by `unpin` or at drop.
    pinned: bool,
}

impl Pinned {
    /// Locks `length` bytes from `address` and keeps them out of forks and
    /// core dumps. Both must be multiples of the page size, and the length
    /// non-zero.
    ///
    /// The process's `RLIMIT_MEMLOCK` must hold the whole range: an
    /// unprivileged process under systemd gets 8 MiB by default, less than
    /// one 1920×1080 XRGB8888 frame (about 8.3 MB). The service sets
    /// `LimitMEMLOCK=` to at least the display's width × height × 4,
    /// rounded up to whole pages (MUI-050 item 6).
    ///
    /// # Errors
    ///
    /// `InvalidInput` for a range that is not whole pages; otherwise the
    /// first call that failed, with its errno. Over `RLIMIT_MEMLOCK`,
    /// `mlock` fails with `ENOMEM`, which `io::Error::kind` gives as
    /// `OutOfMemory`; with a limit of 0 and no `CAP_IPC_LOCK`, with `EPERM`
    /// (`PermissionDenied`). A live frame's range is always mapped, so for
    /// it `OutOfMemory` means the limit. What was applied before the
    /// failure is undone.
    pub fn pin(address: *const u8, length: usize) -> io::Result<Self> {
        let page = page_size()?;
        let address = address as usize;
        if length == 0 || !address.is_multiple_of(page) || !length.is_multiple_of(page) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "not whole pages",
            ));
        }
        // From here on, a failure undoes everything at drop: `munlock`,
        // `MADV_DOFORK` and `MADV_DODUMP` on pages without those flags
        // change nothing.
        let pinned = Self {
            address,
            length,
            pinned: true,
        };
        mlock(address, length)?;
        advise(address, length, libc::MADV_DONTFORK)?;
        advise(address, length, libc::MADV_DONTDUMP)?;
        Ok(pinned)
    }

    /// The pinned range: address and length.
    pub const fn range(&self) -> (usize, usize) {
        (self.address, self.length)
    }

    /// Unlocks the range and lets forks and core dumps see it again
    /// (`munlock`, `MADV_DOFORK`, `MADV_DODUMP`), all three attempted.
    ///
    /// # Errors
    ///
    /// The first call that failed.
    pub fn unpin(mut self) -> io::Result<()> {
        self.undo()
    }

    fn undo(&mut self) -> io::Result<()> {
        if !self.pinned {
            return Ok(());
        }
        self.pinned = false;
        let unlocked = munlock(self.address, self.length);
        let fork = advise(self.address, self.length, libc::MADV_DOFORK);
        let dump = advise(self.address, self.length, libc::MADV_DODUMP);
        unlocked.and(fork).and(dump)
    }
}

impl Drop for Pinned {
    fn drop(&mut self) {
        // Nothing to report to: `unpin` is the reporting path.
        let _ = self.undo();
    }
}

/// Keeps a mapping out of forks and core dumps (`MADV_DONTFORK`,
/// `MADV_DONTDUMP`) until it is unmapped; for the display's dumb-buffer
/// mappings while a private screen is up. The mapping must start on a
/// page boundary, as every `mmap` does.
///
/// # Errors
///
/// `InvalidInput` for a slice that does not start on a page, or the first
/// `madvise` that failed.
pub fn exclude(mapping: &mut [u8]) -> io::Result<()> {
    let page = page_size()?;
    let address = mapping.as_mut_ptr() as usize;
    if mapping.is_empty() || !address.is_multiple_of(page) {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "not a page-aligned mapping",
        ));
    }
    advise(address, mapping.len(), libc::MADV_DONTFORK)?;
    advise(address, mapping.len(), libc::MADV_DONTDUMP)
}

/// Makes this process not dumpable (`PR_SET_DUMPABLE` 0) for the rest of
/// its life, confirmed by reading it back: no core dump, and no
/// `/proc/<pid>/mem` or `ptrace` access by other processes of the same
/// user (MUI-050 item 6). It cannot be undone and is inherited by no one,
/// since the host spawns no process.
///
/// # Errors
///
/// `prctl` failed, or the read-back is not 0.
#[allow(unsafe_code)]
pub fn not_dumpable() -> io::Result<()> {
    let zero: libc::c_ulong = 0;
    // SAFETY: PR_SET_DUMPABLE takes its argument by value; the trailing
    // arguments are unused and passed as zero, as prctl(2) asks.
    let rc = unsafe { libc::prctl(libc::PR_SET_DUMPABLE, zero, zero, zero, zero) };
    if rc < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: PR_GET_DUMPABLE reads nothing and returns the flag.
    let read = unsafe { libc::prctl(libc::PR_GET_DUMPABLE, zero, zero, zero, zero) };
    match read {
        0 => Ok(()),
        rc if rc < 0 => Err(io::Error::last_os_error()),
        _ => Err(io::Error::other("still dumpable")),
    }
}

#[allow(unsafe_code)]
fn page_size() -> io::Result<usize> {
    // SAFETY: sysconf reads a system value and touches no memory of ours.
    let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
    usize::try_from(page)
        .ok()
        .filter(|page| page.is_power_of_two())
        .ok_or_else(|| io::Error::other("no page size"))
}

#[allow(unsafe_code)]
fn mlock(address: usize, length: usize) -> io::Result<()> {
    // SAFETY: see the module documentation: mlock reads and writes no
    // memory of ours; an unmapped range fails with ENOMEM.
    let rc = unsafe { libc::mlock(address as *const libc::c_void, length) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

#[allow(unsafe_code)]
fn munlock(address: usize, length: usize) -> io::Result<()> {
    // SAFETY: as for mlock.
    let rc = unsafe { libc::munlock(address as *const libc::c_void, length) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

/// `madvise` with one of the four advices that only set or clear
/// `VM_DONTCOPY` or `VM_DONTDUMP`; any other advice is refused here, since
/// some (`MADV_DONTNEED`, `MADV_FREE`) change the memory's contents.
#[allow(unsafe_code)]
fn advise(address: usize, length: usize, advice: libc::c_int) -> io::Result<()> {
    if ![
        libc::MADV_DONTFORK,
        libc::MADV_DOFORK,
        libc::MADV_DONTDUMP,
        libc::MADV_DODUMP,
    ]
    .contains(&advice)
    {
        return Err(io::Error::new(io::ErrorKind::InvalidInput, "advice"));
    }
    // SAFETY: these four advices change only the VMA flags VM_DONTCOPY and
    // VM_DONTDUMP; no memory is read, written or released.
    let rc = unsafe { libc::madvise(address as *mut libc::c_void, length, advice) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

#[cfg(test)]
mod memory_tests {
    use super::*;

    /// The `/proc/self/smaps` entry of the mapping that holds `address`:
    /// its `Locked:` size in kB and its `VmFlags`.
    fn smaps_entry(address: usize) -> (u64, Vec<String>) {
        let smaps = std::fs::read_to_string("/proc/self/smaps").unwrap_or_default();
        let mut inside = false;
        let mut locked = 0;
        let mut flags = Vec::new();
        for line in smaps.lines() {
            let first = line.split_whitespace().next().unwrap_or("");
            // A field line starts with its name and a colon; a header line
            // with the mapping's range, "start-end" in hexadecimal.
            if !first.ends_with(':') {
                let Some((start, end)) = first.split_once('-') else {
                    continue;
                };
                let (Ok(start), Ok(end)) = (
                    usize::from_str_radix(start, 16),
                    usize::from_str_radix(end, 16),
                ) else {
                    continue;
                };
                if inside {
                    break;
                }
                inside = (start..end).contains(&address);
                continue;
            }
            if !inside {
                continue;
            }
            if let Some(rest) = line.strip_prefix("Locked:") {
                locked = rest
                    .trim()
                    .trim_end_matches("kB")
                    .trim()
                    .parse()
                    .unwrap_or(0);
            }
            if let Some(rest) = line.strip_prefix("VmFlags:") {
                flags = rest.split_whitespace().map(str::to_owned).collect();
            }
        }
        (locked, flags)
    }

    /// Two whole pages inside a vector of their own, as `PrivateFrame`
    /// lays them out.
    fn pages(store: &mut Vec<u8>) -> (*const u8, usize) {
        let page = page_size().unwrap_or(4096);
        store.resize(3 * page, 0);
        let offset = store.as_ptr().align_offset(page);
        assert!(offset < page);
        (store[offset..].as_ptr(), 2 * page)
    }

    #[test]
    fn a_pinned_range_is_locked_unforked_and_undumped_until_unpinned() {
        let mut store = Vec::new();
        let (address, length) = pages(&mut store);
        let pinned = match Pinned::pin(address, length) {
            Ok(pinned) => pinned,
            // A test sandbox with RLIMIT_MEMLOCK at 0 cannot lock anything.
            Err(error) if error.raw_os_error() == Some(libc::EPERM) => return,
            Err(error) => panic!("pin: {error}"),
        };
        let (locked, flags) = smaps_entry(address as usize);
        assert!(locked >= (length / 1024) as u64, "Locked: {locked} kB");
        for flag in ["lo", "dc", "dd"] {
            assert!(flags.iter().any(|f| f == flag), "{flag} in {flags:?}");
        }
        assert!(pinned.unpin().is_ok());
        let (locked, flags) = smaps_entry(address as usize);
        assert_eq!(locked, 0);
        for flag in ["lo", "dc", "dd"] {
            assert!(!flags.iter().any(|f| f == flag), "{flag} in {flags:?}");
        }
    }

    #[test]
    fn dropping_a_pinned_range_unpins_it() {
        let mut store = Vec::new();
        let (address, length) = pages(&mut store);
        let Ok(pinned) = Pinned::pin(address, length) else {
            return;
        };
        drop(pinned);
        let (locked, flags) = smaps_entry(address as usize);
        assert_eq!(locked, 0);
        assert!(!flags.iter().any(|f| f == "lo" || f == "dc" || f == "dd"));
    }

    #[test]
    fn only_whole_pages_are_pinned() {
        let mut store = Vec::new();
        let (address, length) = pages(&mut store);
        let kind = |result: io::Result<Pinned>| result.err().map(|error| error.kind());
        assert_eq!(
            kind(Pinned::pin(address.wrapping_add(1), length)),
            Some(io::ErrorKind::InvalidInput)
        );
        assert_eq!(
            kind(Pinned::pin(address, length - 1)),
            Some(io::ErrorKind::InvalidInput)
        );
        assert_eq!(
            kind(Pinned::pin(address, 0)),
            Some(io::ErrorKind::InvalidInput)
        );
    }

    #[test]
    fn only_flag_advices_are_given() {
        assert_eq!(
            advise(0, 0, libc::MADV_DONTNEED)
                .err()
                .map(|error| error.kind()),
            Some(io::ErrorKind::InvalidInput)
        );
    }
}
