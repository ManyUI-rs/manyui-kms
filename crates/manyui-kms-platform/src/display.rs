//! One DRM output, double-buffered XRGB8888.
//!
//! [`Display::open`] takes a DRM card the caller opened, becomes its master,
//! picks one connected output and allocates two dumb buffers of its mode.
//! The host draws into [`Display::back`], then [`Display::present`]s it:
//! the first frame, and the first after master was regained, is set on the
//! CRTC synchronously; later frames are page flips whose completion
//! [`Display::complete`] reads from the card's events.
//!
//! [`Display::master`] gives the console owner a [`Master`] handle: the
//! owner takes DRM master in its acquisition, drops it while the console
//! is away and takes it back on return; the next present then sets the
//! CRTC again. The display does not take master at open. One lock
//! serialises master changes with every mapping, mode set, flip and event
//! read, so master never changes in the middle of one; a flip already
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

use std::fs::File;
use std::io;
use std::os::fd::{AsFd, BorrowedFd};
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

use drm::buffer::DrmFourcc;
use drm::control::dumbbuffer::{DumbBuffer, DumbMapping};
use drm::control::{
    connector, crtc, framebuffer, Device as ControlDevice, Event as DrmEvent, Mode, ModeTypeFlags,
    PageFlipFlags,
};
use drm::Device as BasicDevice;

use crate::console::MasterOps;

/// Bits per pixel of XRGB8888.
const BPP: u32 = 32;
/// How long a flip may stay outstanding before the display is quarantined.
pub const FLIP_TIMEOUT: Duration = Duration::from_secs(1);

/// The card, shared by the display and its master handle. Every operation
/// on it (mapping, mode set, flip, event read, master set or drop) holds
/// `lock`, so the console owner never drops master in the middle of one.
#[derive(Clone)]
struct Card(Arc<File>, Arc<Mutex<()>>);

impl Card {
    /// Serialises one operation on the card. A poisoned lock still
    /// serialises: the guard is taken from the poison.
    fn hold(&self) -> MutexGuard<'_, ()> {
        self.1
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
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
}

impl MasterOps for Master {
    fn acquire(&self) -> io::Result<()> {
        let _hold = self.card.hold();
        self.card.acquire_master_lock()?;
        self.regained.store(true, SeqCst);
        Ok(())
    }

    fn release(&self) -> io::Result<()> {
        let _hold = self.card.hold();
        self.card.release_master_lock()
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
    /// A flip never completed, or a restoration failed: nothing more.
    quarantined: bool,
    /// The next present must set the CRTC (first frame, master regained).
    regained: Arc<AtomicBool>,
    saved: Saved,
}

impl Display {
    /// Takes the card, which the caller opened read-write with
    /// `O_CLOEXEC` (for example `/dev/dri/card0`), becomes its master and
    /// prepares the first connected output.
    ///
    /// # Errors
    ///
    /// Any DRM error, no connected connector, no usable CRTC or no mode.
    pub fn open(card: File) -> io::Result<Self> {
        // Events are read only when ready; a read with nothing ready
        // returns `WouldBlock` instead of waiting.
        let flags = rustix::fs::fcntl_getfl(&card)?;
        rustix::fs::fcntl_setfl(&card, flags | rustix::fs::OFlags::NONBLOCK)?;
        // Master is not taken here: the console owner takes it in its
        // acquisition, after its console is in graphics mode. Reading
        // resources and allocating dumb buffers need no master.
        let card = Card(Arc::new(card), Arc::new(Mutex::new(())));
        let resources = card.resource_handles()?;
        // Every connector, with the CRTC it is on now.
        let mut all = Vec::new();
        for handle in resources.connectors() {
            let info = card.get_connector(*handle, false)?;
            let on = info
                .current_encoder()
                .and_then(|encoder| card.get_encoder(encoder).ok())
                .and_then(|encoder| encoder.crtc());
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
            buffers: [Buffer::empty(), Buffer::empty()],
            back: 0,
            pending: false,
            pending_since: None,
            showing: false,
            quarantined: false,
            regained: Arc::new(AtomicBool::new(true)),
            saved,
        };
        // On error, Drop destroys what was made: nothing was shown yet.
        for index in 0..2 {
            display.buffers[index] = display.allocate()?;
        }
        // Fresh buffers: neither is front nor in flight yet.
        for buffer in &mut display.buffers {
            buffer.zero(&display.card)?;
        }
        Ok(display)
    }

    fn allocate(&self) -> io::Result<Buffer> {
        let mut dumb =
            self.card
                .create_dumb_buffer((self.width, self.height), DrmFourcc::Xrgb8888, BPP)?;
        // ADDFB2 with the buffer's explicit fourcc (XRGB8888), not the
        // legacy depth and bpp pair.
        let framebuffer = match self
            .card
            .add_planar_framebuffer(&dumb, drm::control::FbCmd2Flags::empty())
        {
            Ok(framebuffer) => framebuffer,
            Err(error) => {
                let _ = self.card.destroy_dumb_buffer(dumb);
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
                buffer.destroy(&self.card);
                Err(io::Error::other(
                    "the driver's buffer is smaller than its mode",
                ))
            }
            Err(error) => {
                buffer.destroy(&self.card);
                Err(error)
            }
        }
    }

    /// The output's size in pixels.
    pub const fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    /// The buffer to draw into next.
    ///
    /// # Errors
    ///
    /// The mapping failed.
    pub fn back(&mut self) -> io::Result<Frame<'_>> {
        self.usable()?;
        if self.pending {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "the back buffer is in flight",
            ));
        }
        let (width, height) = (self.width, self.height);
        let card = &self.card;
        let hold = card.hold();
        let dumb = self.buffers[self.back]
            .dumb
            .as_mut()
            .ok_or_else(|| io::Error::other("buffer released"))?;
        let pitch = pitch_of(dumb);
        let mapping = card.map_dumb_buffer(dumb)?;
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
        let _hold = card.hold();
        if self.regained.load(SeqCst) {
            // A full mode set replaces the scanout at once: the previous
            // front is retired when this returns.
            self.card.set_crtc(
                self.crtc,
                Some(framebuffer),
                (0, 0),
                &self.connectors,
                Some(self.mode),
            )?;
            self.regained.store(false, SeqCst);
            self.showing = true;
            self.back ^= 1;
            return Ok(());
        }
        self.card
            .page_flip(self.crtc, framebuffer, PageFlipFlags::EVENT, None)?;
        self.pending = true;
        self.pending_since = Some(Instant::now());
        Ok(())
    }

    /// A page flip was requested and its completion not yet read.
    pub const fn pending(&self) -> bool {
        self.pending
    }

    /// The card's descriptor, to poll for readability before
    /// [`Display::complete`].
    pub fn fd(&self) -> BorrowedFd<'_> {
        self.card.as_fd()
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
            self.quarantined = true;
            return Err(io::Error::other("a page flip never completed"));
        }
        let card = self.card.clone();
        let _hold = card.hold();
        let events = match card.receive_events() {
            Ok(events) => events,
            Err(error) if error.kind() == io::ErrorKind::WouldBlock => return Ok(false),
            Err(error) => return Err(error),
        };
        let mut done = false;
        for event in events {
            if let DrmEvent::PageFlip(flip) = event {
                if flip.crtc == self.crtc && self.pending {
                    done = true;
                }
            }
        }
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
    pub fn master(&self) -> Master {
        Master {
            card: self.card.clone(),
            regained: Arc::clone(&self.regained),
        }
    }

    /// Whether nothing more may be done: a flip never completed or the
    /// display could not be given back.
    pub const fn quarantined(&self) -> bool {
        self.quarantined
    }

    fn usable(&self) -> io::Result<()> {
        if self.quarantined {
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
        let _hold = card.hold();
        self.buffers[self.back].zero(&card)
    }

    /// Waits for an outstanding flip's completion, at most until
    /// [`FLIP_TIMEOUT`] after it was submitted; quarantines otherwise.
    fn settle(&mut self) -> io::Result<()> {
        while self.pending {
            let fd = self.card.as_fd();
            let mut fds = [rustix::event::PollFd::new(
                &fd,
                rustix::event::PollFlags::IN,
            )];
            let wait = rustix::event::Timespec {
                tv_sec: 0,
                tv_nsec: 10_000_000,
            };
            match rustix::event::poll(&mut fds, Some(&wait)) {
                Ok(_) | Err(rustix::io::Errno::INTR) => {}
                Err(error) => {
                    self.quarantined = true;
                    return Err(error.into());
                }
            }
            self.complete()?;
        }
        Ok(())
    }
}

impl Drop for Display {
    fn drop(&mut self) {
        // No flip may be outstanding while the scanout is changed.
        if self.settle().is_err() || self.quarantined {
            return;
        }
        let card = self.card.clone();
        let _hold = card.hold();
        if self.showing {
            // The previous state, else the CRTC off; only then is none of
            // our buffers scanned out.
            let restored = self
                .card
                .set_crtc(
                    self.crtc,
                    self.saved.framebuffer,
                    self.saved.position,
                    &self.connectors,
                    self.saved.mode,
                )
                .or_else(|_| self.card.set_crtc(self.crtc, None, (0, 0), &[], None));
            if restored.is_err() {
                self.quarantined = true;
                return;
            }
        }
        for buffer in &mut self.buffers {
            let _ = buffer.zero(&card);
            std::mem::replace(buffer, Buffer::empty()).destroy(&card);
        }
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
            card.map_dumb_buffer(dumb)?.fill(0);
        }
        Ok(())
    }

    fn destroy(self, card: &Card) {
        if let Some(framebuffer) = self.framebuffer {
            let _ = card.destroy_framebuffer(framebuffer);
        }
        if let Some(dumb) = self.dumb {
            let _ = card.destroy_dumb_buffer(dumb);
        }
    }
}

fn pitch_of(dumb: &DumbBuffer) -> usize {
    use drm::buffer::Buffer as _;
    usize::try_from(dumb.pitch()).unwrap_or(usize::MAX)
}

fn not_found(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::NotFound, what)
}

/// The CRTC to use: the one already driving the connector, else the first
/// the connector's encoders can drive that no other connector is on.
fn pick_crtc<T: Copy + PartialEq>(current: Option<T>, possible: &[T], used: &[T]) -> Option<T> {
    current.or_else(|| possible.iter().copied().find(|crtc| !used.contains(crtc)))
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
