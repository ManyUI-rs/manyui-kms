//! One DRM output, double-buffered XRGB8888.
//!
//! [`Display::open`] takes a DRM card the caller opened, becomes its master,
//! picks one connected output and allocates two dumb buffers of its mode.
//! The host draws into [`Display::back`], then [`Display::present`]s it:
//! the first frame, and the first after master was regained, is set on the
//! CRTC synchronously; later frames are page flips whose completion
//! [`Display::complete`] reads from the card's events.
//!
//! [`Display::master`] gives the console owner a [`Master`] handle that
//! shares the display's quarantine: once the display is quarantined, master
//! is neither taken nor dropped through it (an error the owner classifies
//! as unknown). The owner takes DRM master in its acquisition, drops it while the console
//! is away and takes it back on return; the next present then sets the
//! CRTC again. The display does not take master at open. One lock
//! serialises master changes with every mapping, mode set, flip and event
//! read, so master never changes in the middle of one. A [`Frame`] holds
//! that lock while mapped: the host drops each frame before it calls into
//! the console owner, or the owner's release would wait for it; a flip already
//! accepted still completes in the kernel and is read as usual.
//!
//! Buffer lifetime. Each buffer is in exactly one role: *back* (the host
//! may map and write it), *in flight* (a page flip to it was accepted and
//! its completion not read) or *front* (scanned out). Only the back buffer
//! is ever mapped, written or wiped. A buffer leaves the front only when a
//! flip to the other one completes, or when the CRTC was restored or
//! disabled successfully at drop.
//!
//! Flip correlation. drm 0.15 puts the CRTC id in the flip's user data, so
//! an event names its CRTC and nothing more. This display therefore keeps
//! at most one flip outstanding in the kernel, never forgets one, and is
//! the only reader of its card's events: the one `PageFlip` event for its
//! CRTC is the completion of that one flip. A flip outstanding when master
//! is dropped still completes in the kernel and its event is still read;
//! the CRTC is set again only once it was. If it never arrives within
//! [`FLIP_TIMEOUT`], the display is quarantined: nothing more is drawn,
//! wiped, restored or destroyed, and closing the card releases the rest.
//!
//! Limits, stated rather than hidden:
//!
//! * one output: the connected connector its CRTC already drives (with any
//!   clones on that CRTC), else the first connected connector on a CRTC no
//!   other connector uses; no hotplug handling: a connector or mode that
//!   changes makes later calls fail with the kernel's error, and the host
//!   must treat that as a loss of the display;
//! * legacy mode setting: the primary plane only; overlay or cursor planes
//!   another client left enabled are not touched;
//! * a successful `set_crtc` or flip completion is the kernel's report, not
//!   proof that a person sees the frame; per-driver behaviour is to be
//!   qualified;
//! * the safe `map_dumb_buffer` maps through the kernel's dumb-buffer
//!   mmap; it establishes neither CPU/DMA exclusivity nor cleanup after an
//!   unknown outcome;
//! * the buffers are CPU-mapped dumb buffers for public pixels; [`Display::wipe`]
//!   zeroes them, but no claim is made about copies the driver or the
//!   scanout hardware may keep;
//! * a page flip accepted by the kernel is only a request; the frame counts
//!   as presented once its completion event is read;
//! * at drop, the previous CRTC state is restored, else the CRTC disabled;
//!   only after one of them succeeded are the buffers wiped and destroyed.
//!   The previous framebuffer id is an observation from open: it may no
//!   longer exist, in which case the CRTC is disabled. If neither
//!   succeeds, nothing is wiped or destroyed (quarantine).
//!
//! # Private screens (MUI-050)
//!
//! A host that shows on-screen-only content (Installer's recovery key and
//! its QR code) calls [`Display::enter_private`] before drawing it and
//! [`Display::leave_private`] when the screen is left. Between the two:
//!
//! * every mapping of a dumb buffer is kept out of forks and core dumps
//!   (`MADV_DONTFORK`, `MADV_DONTDUMP`) until it is unmapped;
//! * a console loss wipes at once, in the console owner's release, before
//!   master is dropped: both dumb buffers are overwritten, then a full mode
//!   set puts a blank buffer on the CRTC, confirmed when it returns, so
//!   that the scanout and the copies the display path keeps (a shadow
//!   buffer, the firmware framebuffer, a virtio host resource) are blank
//!   before another client may take the card. Any failure there is an
//!   unknown outcome: the display is quarantined and the release fails,
//!   which the owner reports as unknown (the host exits). After such a
//!   wipe nothing more is drawn or presented until the host has called
//!   [`Display::leave_private`]: the private screen is never redrawn by
//!   the platform, and the host decides what to show on the return.
//!
//! The host keeps its own copies (the private frame, the view) and wipes
//! them on [`Leave`] and on the owner's loss event; [`crate::sys::Pinned`]
//! locks the private frame's pages. Nothing here hands out a GEM handle, a
//! dumb-buffer handle or the card's descriptor, and no PRIME or flink
//! ioctl is called (a test scans the sources for them).

use std::fs::File;
use std::io;
use std::os::fd::{AsFd, BorrowedFd};
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering::SeqCst};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use drm::buffer::DrmFourcc;
use drm::control::dumbbuffer::{DumbBuffer, DumbMapping};
use drm::control::{
    connector, crtc, framebuffer, Device as ControlDevice, Event as DrmEvent, Mode, ModeTypeFlags,
    PageFlipFlags,
};
use drm::Device as BasicDevice;

use zeroize::Zeroize;

use crate::console::MasterOps;

/// Bits per pixel of XRGB8888.
const BPP: u32 = 32;
/// How long a flip may stay outstanding before the display is quarantined.
pub const FLIP_TIMEOUT: Duration = Duration::from_secs(1);

/// No private screen: the display's state at open.
const PUBLIC: u8 = 0;
/// A private screen may be in the buffers ([`Display::enter_private`]).
const PRIVATE: u8 = 1;
/// A console loss wiped a private screen: nothing is drawn or presented
/// until [`Display::leave_private`].
const WIPED_ON_LOSS: u8 = 2;

/// How leaving a private screen ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub enum Leave {
    /// A blank frame was confirmed on the CRTC (a page flip's completion
    /// read, or a mode set returned) and then both dumb buffers were
    /// overwritten; or a console loss already did the same.
    Wiped,
    /// A step failed or its outcome is unknown: the host overwrites what
    /// it still holds, shows nothing more, reports its failure and exits.
    /// It never retries on this card.
    Unknown,
}

/// What the console owner's release needs to wipe a private screen with
/// the card alone: the buffers, a blank framebuffer and how to set it.
#[derive(Clone)]
struct Blank {
    dumbs: Vec<DumbBuffer>,
    framebuffer: framebuffer::Handle,
    crtc: crtc::Handle,
    connectors: Vec<connector::Handle>,
    mode: Mode,
}

/// The card, shared by the display and its master handle. Every operation
/// on it (mapping, mode set, flip, event read, master set or drop) holds
/// `lock`, so the console owner never drops master in the middle of one.
///
/// `invalid` is the quarantine of the whole context, shared with the master
/// handle: once set, no mapping, mode set, flip, event read, restoration,
/// destruction or master change is attempted again through this card.
#[derive(Clone)]
struct Card(Arc<File>, Arc<Mutex<()>>, Arc<AtomicBool>);

impl Card {
    /// Serialises one operation on the card. Refused once the context is
    /// quarantined, and a lock poisoned by a panic during an operation
    /// quarantines it: that operation's outcome is unknown.
    fn hold(&self) -> io::Result<MutexGuard<'_, ()>> {
        if self.invalid() {
            return Err(io::Error::other("display quarantined"));
        }
        let guard = self.1.lock().map_err(|_| {
            self.invalidate();
            io::Error::other("display quarantined after a panic")
        })?;
        // Checked again under the lock: an operation that held it may have
        // quarantined the card while this caller waited.
        if self.invalid() {
            return Err(io::Error::other("display quarantined"));
        }
        Ok(guard)
    }

    fn invalid(&self) -> bool {
        self.2.load(SeqCst)
    }

    fn invalidate(&self) {
        self.2.store(true, SeqCst);
    }
}

impl AsFd for Card {
    fn as_fd(&self) -> BorrowedFd<'_> {
        self.0.as_fd()
    }
}

impl BasicDevice for Card {}
impl ControlDevice for Card {}

/// The CRTC state found at open, restored at drop.
struct Saved {
    framebuffer: Option<framebuffer::Handle>,
    position: (u32, u32),
    mode: Option<Mode>,
}

/// One dumb buffer and its framebuffer.
struct Buffer {
    dumb: Option<DumbBuffer>,
    framebuffer: Option<framebuffer::Handle>,
}

/// One frame to draw: an XRGB8888 little-endian mapping of the back buffer.
///
/// The mapping is released when the frame is dropped.
pub struct Frame<'a> {
    mapping: DumbMapping<'a>,
    /// Master is not dropped while the frame is mapped.
    _hold: MutexGuard<'a, ()>,
    /// Bytes from one row to the next, at least `width * 4`.
    pub pitch: usize,
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
}

impl Frame<'_> {
    /// The whole mapping, rows of `pitch` bytes; padding included.
    pub fn pixels(&mut self) -> &mut [u8] {
        &mut self.mapping
    }
}

/// DRM master of the display's card, for the console owner.
#[derive(Clone)]
pub struct Master {
    card: Card,
    /// Set when master was regained: the next present sets the CRTC.
    regained: Arc<AtomicBool>,
    /// The display's private state, shared.
    private: Arc<AtomicU8>,
    /// How to blank the CRTC; `None` once the buffers are released.
    blank: Option<Blank>,
}

impl MasterOps for Master {
    fn acquire(&self) -> io::Result<()> {
        let _hold = self.card.hold()?;
        self.card.acquire_master_lock()?;
        self.regained.store(true, SeqCst);
        Ok(())
    }

    /// Drops master; while a private screen may be up, wipes it first (see
    /// the module documentation). The card's lock is held throughout, so
    /// no frame is mapped and nothing is presented in between.
    fn release(&self) -> io::Result<()> {
        let _hold = self.card.hold()?;
        if self.private.load(SeqCst) == PRIVATE {
            self.wipe_for_loss()
                .inspect_err(|_| self.card.invalidate())?;
            self.private.store(WIPED_ON_LOSS, SeqCst);
        }
        self.card.release_master_lock()
    }
}

impl Master {
    /// Overwrites both dumb buffers, then sets one of them, now blank, on
    /// the CRTC with a full mode set. Which buffer is front is the
    /// display's to know, not this handle's: both are overwritten first,
    /// the front one possibly while it is scanned out, which shows blank.
    /// A flip in flight completes before the mode set applies (the kernel
    /// serialises commits on a CRTC); its event is read by the display as
    /// usual.
    fn wipe_for_loss(&self) -> io::Result<()> {
        let blank = self
            .blank
            .as_ref()
            .ok_or_else(|| io::Error::other("buffers released"))?;
        for dumb in &blank.dumbs {
            let mut dumb = *dumb;
            self.card.map_dumb_buffer(&mut dumb)?.as_mut().zeroize();
        }
        self.card.set_crtc(
            blank.crtc,
            Some(blank.framebuffer),
            (0, 0),
            &blank.connectors,
            Some(blank.mode),
        )
    }
}

/// One DRM output with two buffers.
pub struct Display {
    card: Card,
    /// The connectors the CRTC drives: the chosen one and its clones.
    connectors: Vec<connector::Handle>,
    crtc: crtc::Handle,
    mode: Mode,
    width: u32,
    height: u32,
    /// The chosen connector's physical size in millimetres, when known.
    physical_mm: Option<(u32, u32)>,
    buffers: [Buffer; 2],
    /// Index of the buffer to draw into; the other one is front or in
    /// flight.
    back: usize,
    /// A page flip to the back buffer was accepted and its completion not
    /// yet read: the back buffer is in flight and may not be touched.
    pending: bool,
    /// Since when `pending` was set.
    pending_since: Option<Instant>,
    /// Our buffer `1 - back` is scanned out (set after the first present).
    showing: bool,
    /// The teardown ran (by `close` or at drop).
    closed: bool,
    /// The next present must set the CRTC (first frame, master regained).
    regained: Arc<AtomicBool>,
    /// [`PUBLIC`], [`PRIVATE`] or [`WIPED_ON_LOSS`], shared with
    /// [`Master`].
    private: Arc<AtomicU8>,
    saved: Saved,
}

impl Display {
    /// Opens the card at `path` (for example `/dev/dri/card0`) on a new
    /// descriptor of its own and prepares one connected output.
    ///
    /// Opening a primary node may make this descriptor DRM master at once
    /// when the card has none (Linux `drm_master_open`). Nothing is shown
    /// before the console owner's acquisition sets master explicitly and
    /// the first present; a failure of `open` closes the descriptor, which
    /// drops that implicit master.
    ///
    /// The descriptor is opened here, read-write, `O_CLOEXEC` and
    /// non-blocking, never duplicated, never handed out for reading (see
    /// [`Display::poll`]) and closed only with the display: this display is
    /// the only submitter of flips on it and the only reader of its events.
    /// Events already queued on it at open are read and discarded. These
    /// are properties of this code within one process that does not fork;
    /// nothing here proves that no other process holds the card.
    ///
    /// # Errors
    ///
    /// Any DRM error, an incomplete snapshot of the outputs, no connected
    /// connector, no usable CRTC or no mode.
    pub fn open(path: &std::path::Path) -> io::Result<Self> {
        use std::os::unix::fs::OpenOptionsExt;
        let card: File = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
            .open(path)?;
        // Master is not taken here: the console owner takes it in its
        // acquisition, after its console is in graphics mode. Reading
        // resources and allocating dumb buffers need no master.
        let card = Card(
            Arc::new(card),
            Arc::new(Mutex::new(())),
            Arc::new(AtomicBool::new(false)),
        );
        // Nothing queued before this display existed is taken as its own.
        loop {
            match card.receive_events() {
                Ok(events) => events.for_each(drop),
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => break,
                Err(error) => return Err(error),
            }
        }
        let resources = card.resource_handles()?;
        // Every connector, with the CRTC it is on now.
        let mut all = Vec::new();
        for handle in resources.connectors() {
            let info = card.get_connector(*handle, false)?;
            // A snapshot that cannot be read whole is refused: a CRTC that
            // looks free might drive another output.
            let on = match info.current_encoder() {
                Some(encoder) => card.get_encoder(encoder)?.crtc(),
                None => None,
            };
            all.push((info, on));
        }
        let usable = |info: &connector::Info| {
            info.state() == connector::State::Connected && !info.modes().is_empty()
        };
        // A connected connector already lit, else the first connected one.
        let index = all
            .iter()
            .position(|(info, on)| usable(info) && on.is_some())
            .or_else(|| all.iter().position(|(info, _)| usable(info)))
            .ok_or_else(|| not_found("no connected output"))?;
        let (connector, current) = &all[index];
        let mut possible = Vec::new();
        for encoder in connector.encoders() {
            possible.extend(resources.filter_crtcs(card.get_encoder(*encoder)?.possible_crtcs()));
        }
        let used: Vec<crtc::Handle> = all.iter().filter_map(|(_, on)| *on).collect();
        let crtc = pick_crtc(*current, &possible, &used)
            .ok_or_else(|| not_found("no CRTC free for this output"))?;
        // The CRTC keeps driving the clones it already drove.
        let mut connectors = vec![connector.handle()];
        connectors.extend(
            all.iter()
                .filter(|(info, on)| *on == Some(crtc) && info.handle() != connector.handle())
                .map(|(info, _)| info.handle()),
        );
        let connector = connector.clone();
        let info = card.get_crtc(crtc)?;
        let preferred: Vec<bool> = connector
            .modes()
            .iter()
            .map(|mode| mode.mode_type().contains(ModeTypeFlags::PREFERRED))
            .collect();
        let mode = match info.mode() {
            Some(mode) => mode,
            None => pick_mode(&preferred)
                .and_then(|index| connector.modes().get(index).copied())
                .ok_or_else(|| not_found("no mode"))?,
        };
        let (width, height) = mode.size();
        let (width, height) = (u32::from(width), u32::from(height));
        let physical_mm = physical(connector.size());
        let saved = Saved {
            framebuffer: info.framebuffer(),
            position: info.position(),
            mode: info.mode(),
        };
        let mut display = Self {
            card,
            connectors,
            crtc,
            mode,
            width,
            height,
            physical_mm,
            buffers: [Buffer::empty(), Buffer::empty()],
            back: 0,
            pending: false,
            pending_since: None,
            showing: false,
            closed: false,
            regained: Arc::new(AtomicBool::new(true)),
            private: Arc::new(AtomicU8::new(PUBLIC)),
            saved,
        };
        // On error, Drop destroys what was made: nothing was shown yet;
        // an allocation of unknown outcome quarantines instead.
        for index in 0..2 {
            display.buffers[index] = display.allocate()?;
        }
        // Fresh buffers: neither is front nor in flight yet. A zeroing that
        // fails leaves a mapping of unknown outcome: quarantine.
        for buffer in &mut display.buffers {
            buffer
                .zero(&display.card)
                .inspect_err(|_| display.card.invalidate())?;
        }
        Ok(display)
    }

    fn allocate(&mut self) -> io::Result<Buffer> {
        // An allocation that fails has an unknown outcome: a buffer may
        // exist that this display cannot name.
        let mut dumb = self
            .card
            .create_dumb_buffer((self.width, self.height), DrmFourcc::Xrgb8888, BPP)
            .inspect_err(|_| self.card.invalidate())?;
        // ADDFB2 with the buffer's explicit fourcc (XRGB8888), not the
        // legacy depth and bpp pair.
        let framebuffer = match self
            .card
            .add_planar_framebuffer(&Planar(&dumb), drm::control::FbCmd2Flags::empty())
        {
            Ok(framebuffer) => framebuffer,
            Err(error) => {
                // A refusal before any effect leaves only the dumb buffer;
                // anything else may have made a framebuffer of it.
                if !refused_before_handler(&error) || self.card.destroy_dumb_buffer(dumb).is_err() {
                    self.card.invalidate();
                }
                return Err(error);
            }
        };
        let pitch = pitch_of(&dumb);
        let checked = self
            .card
            .map_dumb_buffer(&mut dumb)
            .map(|mapping| frame_fits(mapping.len(), pitch, self.width, self.height));
        let buffer = Buffer {
            dumb: Some(dumb),
            framebuffer: Some(framebuffer),
        };
        match checked {
            Ok(true) => Ok(buffer),
            Ok(false) => {
                // Mapped and unmapped cleanly: the buffer is ours to destroy.
                if buffer.destroy(&self.card).is_err() {
                    self.card.invalidate();
                }
                Err(io::Error::other(
                    "the driver's buffer is smaller than its mode",
                ))
            }
            Err(error) => {
                // A mapping of unknown outcome: nothing is destroyed.
                self.card.invalidate();
                Err(error)
            }
        }
    }

    /// The output's size in pixels.
    pub const fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// The chosen connector's physical size in millimetres (width, height),
    /// as the driver reports it at open (from EDID); `None` when it reports
    /// none or a zero dimension, as virtual displays do (QEMU). Read once:
    /// no hotplug handling, as for the mode.
    pub const fn physical_size_mm(&self) -> Option<(u32, u32)> {
        self.physical_mm
    }

    /// The buffer to draw into next.
    ///
    /// # Errors
    ///
    /// The mapping failed.
    pub fn back(&mut self) -> io::Result<Frame<'_>> {
        self.usable()?;
        self.drawable()?;
        if self.pending {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "the back buffer is in flight",
            ));
        }
        let (width, height) = (self.width, self.height);
        let card = &self.card;
        let hold = card.hold()?;
        let dumb = self.buffers[self.back]
            .dumb
            .as_mut()
            .ok_or_else(|| io::Error::other("buffer released"))?;
        let pitch = pitch_of(dumb);
        let mut mapping = card.map_dumb_buffer(dumb)?;
        // Read under the lock: a release that wiped a private screen
        // changes it only while holding the lock.
        match self.private.load(SeqCst) {
            PUBLIC => {}
            PRIVATE => crate::sys::exclude(mapping.as_mut())?,
            _ => return Err(wiped_on_loss()),
        }
        Ok(Frame {
            mapping,
            _hold: hold,
            pitch,
            width,
            height,
        })
    }

    /// Shows the back buffer.
    ///
    /// The first frame, and the first after master was regained, is set on
    /// the CRTC at once and is complete when this returns. Any other frame
    /// is a page flip: complete only once [`Display::complete`] says so.
    ///
    /// # Errors
    ///
    /// A flip is still pending (`WouldBlock`), or the kernel refused, for
    /// example `EACCES` while master is dropped: the host then waits for
    /// the console's return.
    pub fn present(&mut self) -> io::Result<()> {
        self.drawable()?;
        self.show_back(false)
    }

    /// [`Display::present`]; `blank` lets [`Display::leave_private`] show
    /// its blank frame after a console loss wiped the private screen.
    fn show_back(&mut self, blank: bool) -> io::Result<()> {
        self.usable()?;
        if self.pending {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "a flip is pending",
            ));
        }
        let framebuffer = self.buffers[self.back]
            .framebuffer
            .ok_or_else(|| io::Error::other("buffer released"))?;
        let card = self.card.clone();
        let _hold = card.hold()?;
        // Checked under the lock, as in `back`.
        if !blank && self.private.load(SeqCst) == WIPED_ON_LOSS {
            return Err(wiped_on_loss());
        }
        if self.regained.load(SeqCst) {
            // A full mode set replaces the scanout at once: the previous
            // front is retired when this returns. A refusal proved to have
            // had no effect changes nothing; any other error may have put
            // this buffer on screen, so the display is quarantined.
            if let Err(error) = self.card.set_crtc(
                self.crtc,
                Some(framebuffer),
                (0, 0),
                &self.connectors,
                Some(self.mode),
            ) {
                if !refused_before_handler(&error) {
                    self.card.invalidate();
                }
                return Err(error);
            }
            self.regained.store(false, SeqCst);
            self.showing = true;
            self.back ^= 1;
            return Ok(());
        }
        // The buffer is in flight from before the request: nothing may
        // touch it whatever the request's outcome, unless the kernel proved
        // it refused without effect.
        self.pending = true;
        self.pending_since = Some(Instant::now());
        if let Err(error) = self
            .card
            .page_flip(self.crtc, framebuffer, PageFlipFlags::EVENT, None)
        {
            if refused_before_handler(&error) || error.raw_os_error() == Some(libc::EBUSY) {
                self.pending = false;
                self.pending_since = None;
            } else {
                self.card.invalidate();
            }
            return Err(error);
        }
        Ok(())
    }

    /// A page flip was requested and its completion not yet read.
    pub const fn pending(&self) -> bool {
        self.pending
    }

    /// Waits at most `timeout` for the card's events to be readable; then
    /// [`Display::complete`] reads them. The descriptor itself is never
    /// handed out.
    ///
    /// # Errors
    ///
    /// The poll failed.
    pub fn poll(&self, timeout: Duration) -> io::Result<bool> {
        let fd = self.card.as_fd();
        let mut fds = [rustix::event::PollFd::new(
            &fd,
            rustix::event::PollFlags::IN,
        )];
        let wait = rustix::event::Timespec {
            tv_sec: i64::try_from(timeout.as_secs()).unwrap_or(i64::MAX),
            tv_nsec: i64::from(timeout.subsec_nanos()),
        };
        match rustix::event::poll(&mut fds, Some(&wait)) {
            Ok(_) | Err(rustix::io::Errno::INTR) => Ok(!fds[0].revents().is_empty()),
            Err(error) => Err(error.into()),
        }
    }

    /// Reads the card's events. `true` once the pending flip completed;
    /// the buffers then swap. Nothing ready gives `Ok(false)`.
    ///
    /// # Errors
    ///
    /// Reading the events failed.
    pub fn complete(&mut self) -> io::Result<bool> {
        self.usable()?;
        if self.pending
            && self
                .pending_since
                .is_some_and(|since| since.elapsed() > FLIP_TIMEOUT)
        {
            self.card.invalidate();
            return Err(io::Error::other("a page flip never completed"));
        }
        let card = self.card.clone();
        let _hold = card.hold()?;
        let events = match card.receive_events() {
            Ok(events) => events,
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(false),
            Err(error) => return Err(error),
        };
        // drm 0.15 names only the CRTC of a flip. With one flip
        // outstanding and this display the only submitter and reader, the
        // one event for this CRTC is that flip's. A second one, or one with
        // nothing outstanding, makes the correlation ambiguous: quarantine.
        let mut matched = 0_u32;
        for event in events {
            if let DrmEvent::PageFlip(flip) = event {
                if flip.crtc == self.crtc {
                    matched += 1;
                }
            }
        }
        let done = match (matched, self.pending) {
            (0, _) => false,
            (1, true) => true,
            _ => {
                self.card.invalidate();
                return Err(io::Error::other("a page flip event that is not ours"));
            }
        };
        if done {
            // The flipped-to buffer is front; the previous front is retired
            // and becomes the back buffer.
            self.pending = false;
            self.pending_since = None;
            self.showing = true;
            self.back ^= 1;
        }
        Ok(done)
    }

    /// The handle the console owner uses to drop and regain DRM master.
    ///
    /// The handle records the display's buffers when it is made, to wipe
    /// them on a console loss: take it after [`Display::open`] returned,
    /// once. Buffers are never recreated today; if they were, an older
    /// handle would be stale.
    pub fn master(&self) -> Master {
        let dumbs: Option<Vec<DumbBuffer>> =
            self.buffers.iter().map(|buffer| buffer.dumb).collect();
        let blank = match (dumbs, self.buffers[0].framebuffer) {
            (Some(dumbs), Some(framebuffer)) => Some(Blank {
                dumbs,
                framebuffer,
                crtc: self.crtc,
                connectors: self.connectors.clone(),
                mode: self.mode,
            }),
            _ => None,
        };
        Master {
            card: self.card.clone(),
            regained: Arc::clone(&self.regained),
            private: Arc::clone(&self.private),
            blank,
        }
    }

    /// Marks the buffers as holding a private screen from now on, until
    /// [`Display::leave_private`]: mappings are kept out of forks and core
    /// dumps, and a console loss wipes them before master is dropped.
    ///
    /// The dumb buffers of shmem-backed drivers are swappable, so a private
    /// screen is refused while any swap is active (`/proc/swaps` lists a
    /// device): the medium's own assertion covers its configuration, this
    /// check what was turned on since (MUI-050 item 6).
    ///
    /// # Errors
    ///
    /// The display is quarantined; a console loss wiped a private screen
    /// that the host has not left yet; swap is active (`ResourceBusy`,
    /// "swap active"), or `/proc/swaps` cannot be read.
    pub fn enter_private(&mut self) -> io::Result<()> {
        self.usable()?;
        if swap_active(&std::fs::read_to_string("/proc/swaps")?) {
            return Err(io::Error::new(
                io::ErrorKind::ResourceBusy,
                "swap active",
            ));
        }
        let card = self.card.clone();
        let _hold = card.hold()?;
        match self.private.load(SeqCst) {
            WIPED_ON_LOSS => Err(wiped_on_loss()),
            _ => {
                self.private.store(PRIVATE, SeqCst);
                Ok(())
            }
        }
    }

    /// Leaves a private screen, in this order: any flip outstanding
    /// completes; the back buffer is overwritten; it is presented, blank,
    /// and that is confirmed (a mode set returned, or the flip's
    /// completion read within [`FLIP_TIMEOUT`]); then the other buffer,
    /// the former front, is overwritten. Overwrites are volatile
    /// (`zeroize`) through a fresh mapping, unmapped after.
    ///
    /// If a console loss already wiped the screen, [`Leave::Wiped`] is
    /// reported whatever the steps above gave while master was away.
    ///
    /// The host then wipes its private frame, drops its view, repaints its
    /// public renderer whole, and only then draws the next public frame.
    pub fn leave_private(&mut self) -> Leave {
        let left = self.blank_and_wipe();
        // Read after the steps: a release may have run between them.
        let lost = self.private.load(SeqCst) == WIPED_ON_LOSS;
        match left {
            Ok(()) => {}
            Err(_) if lost && !self.quarantined() => {}
            Err(_) => return Leave::Unknown,
        }
        self.private.store(PUBLIC, SeqCst);
        Leave::Wiped
    }

    fn blank_and_wipe(&mut self) -> io::Result<()> {
        self.settle()?;
        self.wipe()?;
        self.show_back(true)?;
        self.settle()?;
        self.wipe()
    }

    /// Refuses drawing and presenting after a console loss wiped a private
    /// screen the host has not left yet.
    fn drawable(&self) -> io::Result<()> {
        if self.private.load(SeqCst) == WIPED_ON_LOSS {
            return Err(wiped_on_loss());
        }
        Ok(())
    }

    /// Whether nothing more may be done: a flip never completed or the
    /// display could not be given back.
    pub fn quarantined(&self) -> bool {
        self.card.invalid()
    }

    fn usable(&self) -> io::Result<()> {
        if self.card.invalid() {
            return Err(io::Error::other("display quarantined"));
        }
        Ok(())
    }

    /// Zeroes the back buffer, never the front or one in flight.
    ///
    /// # Errors
    ///
    /// A flip is pending, the display is quarantined or the mapping failed.
    pub fn wipe(&mut self) -> io::Result<()> {
        self.usable()?;
        if self.pending {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "the back buffer is in flight",
            ));
        }
        let card = self.card.clone();
        let _hold = card.hold()?;
        self.buffers[self.back].zero(&card)
    }

    /// Waits for an outstanding flip's completion, at most until
    /// [`FLIP_TIMEOUT`] after it was submitted; quarantines otherwise.
    fn settle(&mut self) -> io::Result<()> {
        while self.pending {
            if let Err(error) = self.poll(Duration::from_millis(10)) {
                self.card.invalidate();
                return Err(error);
            }
            self.complete()?;
        }
        Ok(())
    }
}

impl Display {
    /// Gives the output back and frees the buffers, reporting how it went.
    ///
    /// In order: any outstanding flip completes; the saved CRTC state is
    /// set again, or, if the kernel proved it refused that without effect
    /// (the saved framebuffer may be gone), the CRTC is disabled; only then
    /// are the buffers wiped and destroyed, each framebuffer removed before
    /// its dumb buffer. A step of unknown outcome stops everything after
    /// it (quarantine): what remains is released when the card's
    /// descriptor closes, as far as the kernel does.
    ///
    /// # Errors
    ///
    /// The first step that failed; the display is then quarantined.
    pub fn close(mut self) -> io::Result<()> {
        self.teardown()
    }

    fn teardown(&mut self) -> io::Result<()> {
        if self.closed {
            return Ok(());
        }
        self.closed = true;
        self.usable()?;
        self.settle()?;
        let card = self.card.clone();
        let _hold = card.hold()?;
        if self.showing {
            let restored = card.set_crtc(
                self.crtc,
                self.saved.framebuffer,
                self.saved.position,
                &self.connectors,
                self.saved.mode,
            );
            let off = match restored {
                Ok(()) => Ok(()),
                Err(error) if refused_before_handler(&error) => {
                    card.set_crtc(self.crtc, None, (0, 0), &[], None)
                }
                Err(error) => Err(error),
            };
            if let Err(error) = off {
                self.card.invalidate();
                return Err(error);
            }
            self.showing = false;
        }
        for index in 0..2 {
            let buffer = std::mem::replace(&mut self.buffers[index], Buffer::empty());
            let mut buffer = buffer;
            let zeroed = buffer.zero(&card);
            if let Err(error) = zeroed.and_then(|()| buffer.destroy(&card)) {
                self.card.invalidate();
                return Err(error);
            }
        }
        // Nothing private is left, and the master handles' buffers are
        // gone: their release has nothing more to wipe.
        self.private.store(PUBLIC, SeqCst);
        Ok(())
    }
}

impl Drop for Display {
    fn drop(&mut self) {
        // Nothing to report to: `close` is the reporting path.
        let _ = self.teardown();
    }
}

impl Buffer {
    const fn empty() -> Self {
        Self {
            dumb: None,
            framebuffer: None,
        }
    }

    /// Zeroes this buffer through a fresh mapping. Only for a buffer that
    /// is neither front nor in flight.
    fn zero(&mut self, card: &Card) -> io::Result<()> {
        if let Some(dumb) = self.dumb.as_mut() {
            // Volatile writes (`zeroize`): a `fill(0)` just before the
            // unmapping could be dropped by the compiler.
            card.map_dumb_buffer(dumb)?.as_mut().zeroize();
        }
        Ok(())
    }

    /// Removes the framebuffer, then destroys the dumb buffer; a
    /// framebuffer that cannot be removed keeps its dumb buffer, untouched.
    fn destroy(self, card: &Card) -> io::Result<()> {
        if let Some(framebuffer) = self.framebuffer {
            card.destroy_framebuffer(framebuffer)?;
        }
        if let Some(dumb) = self.dumb {
            card.destroy_dumb_buffer(dumb)?;
        }
        Ok(())
    }
}

/// A dumb buffer as ADDFB2 takes it: one plane, XRGB8888, no modifier.
struct Planar<'a>(&'a DumbBuffer);

impl drm::buffer::PlanarBuffer for Planar<'_> {
    fn size(&self) -> (u32, u32) {
        drm::buffer::Buffer::size(self.0)
    }

    fn format(&self) -> DrmFourcc {
        DrmFourcc::Xrgb8888
    }

    fn modifier(&self) -> Option<drm::buffer::DrmModifier> {
        None
    }

    fn pitches(&self) -> [u32; 4] {
        [drm::buffer::Buffer::pitch(self.0), 0, 0, 0]
    }

    fn handles(&self) -> [Option<drm::buffer::Handle>; 4] {
        [Some(drm::buffer::Buffer::handle(self.0)), None, None, None]
    }

    fn offsets(&self) -> [u32; 4] {
        [0; 4]
    }
}

fn pitch_of(dumb: &DumbBuffer) -> usize {
    use drm::buffer::Buffer as _;
    usize::try_from(dumb.pitch()).unwrap_or(usize::MAX)
}

/// Whether the kernel refused the ioctl before its handler ran: `drm_ioctl`
/// checks the caller's rights (`DRM_MASTER`, authentication) and returns
/// `EACCES` or `EPERM` before calling the handler (Linux v6.12
/// `drm_ioctl_permit`). Every other error, `EINVAL` included, is taken as
/// an unknown outcome. A page flip also counts `EBUSY` (a flip already
/// queued on the CRTC) as no effect; both are to be qualified on the pinned
/// kernel and driver.
fn refused_before_handler(error: &io::Error) -> bool {
    matches!(error.raw_os_error(), Some(libc::EACCES | libc::EPERM))
}

/// Whether `/proc/swaps` lists a swap device: any line after its header.
fn swap_active(swaps: &str) -> bool {
    swaps.lines().skip(1).any(|line| !line.trim().is_empty())
}

fn wiped_on_loss() -> io::Error {
    io::Error::new(
        io::ErrorKind::PermissionDenied,
        "a console loss wiped the private screen: leave it first",
    )
}

fn not_found(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::NotFound, what)
}

/// The CRTC to use: the one already driving the connector, else the first
/// the connector's encoders can drive that no other connector is on.
fn pick_crtc<T: Copy + PartialEq>(current: Option<T>, possible: &[T], used: &[T]) -> Option<T> {
    current.or_else(|| possible.iter().copied().find(|crtc| !used.contains(crtc)))
}

/// A connector's physical size, kept only when both dimensions are known.
fn physical(size: Option<(u32, u32)>) -> Option<(u32, u32)> {
    size.filter(|(width, height)| *width > 0 && *height > 0)
}

/// Which of the connector's modes to set when its CRTC has none: the
/// preferred one, else the first.
fn pick_mode(preferred: &[bool]) -> Option<usize> {
    preferred
        .iter()
        .position(|p| *p)
        .or_else(|| (!preferred.is_empty()).then_some(0))
}

/// Whether a mapping of `len` bytes holds `height` rows of `pitch` bytes,
/// each with room for `width` XRGB8888 pixels.
fn frame_fits(len: usize, pitch: usize, width: u32, height: u32) -> bool {
    let (Ok(width), Ok(height)) = (usize::try_from(width), usize::try_from(height)) else {
        return false;
    };
    let Some(row) = width.checked_mul(4) else {
        return false;
    };
    pitch >= row && pitch.checked_mul(height).is_some_and(|total| total <= len)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_crtc_driving_the_connector_is_kept() {
        assert_eq!(pick_crtc(Some(7), &[3, 4], &[7]), Some(7));
        assert_eq!(pick_crtc(None, &[3, 4], &[]), Some(3));
        assert_eq!(
            pick_crtc(None, &[3, 4], &[3]),
            Some(4),
            "3 drives another output"
        );
        assert_eq!(pick_crtc(None, &[3], &[3]), None);
        assert_eq!(pick_crtc::<u32>(None, &[], &[]), None);
    }

    #[test]
    fn a_physical_size_is_kept_only_when_both_dimensions_are_known() {
        assert_eq!(physical(Some((344, 194))), Some((344, 194)));
        assert_eq!(physical(Some((0, 0))), None);
        assert_eq!(physical(Some((344, 0))), None);
        assert_eq!(physical(None), None);
    }

    #[test]
    fn any_listed_swap_device_is_active_swap() {
        let header = "Filename\t\t\t\tType\t\tSize\t\tUsed\t\tPriority\n";
        assert!(!swap_active(header));
        assert!(!swap_active(""));
        assert!(swap_active(&format!(
            "{header}/dev/zram0                              partition\t8388604\t\t0\t\t100\n"
        )));
        assert!(swap_active(&format!(
            "{header}/swapfile                               file\t\t1048572\t\t0\t\t-2\n"
        )));
    }

    #[test]
    fn the_preferred_mode_comes_first_then_the_first_mode() {
        assert_eq!(pick_mode(&[false, true, true]), Some(1));
        assert_eq!(pick_mode(&[false, false]), Some(0));
        assert_eq!(pick_mode(&[]), None);
    }

    #[test]
    fn a_mapping_must_hold_every_row() {
        assert!(frame_fits(4096 * 768, 4096, 1024, 768));
        assert!(!frame_fits(4096 * 768 - 1, 4096, 1024, 768));
        assert!(
            !frame_fits(usize::MAX, 4000, 1024, 768),
            "pitch below a row"
        );
        assert!(
            !frame_fits(usize::MAX, usize::MAX, 2, 2),
            "overflow refused"
        );
        assert!(frame_fits(0, 0, 0, 0));
    }
}
