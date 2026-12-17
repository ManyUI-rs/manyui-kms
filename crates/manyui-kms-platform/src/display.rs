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
//! drops DRM master while the console is away and takes it back on return;
//! the next present then sets the CRTC again.
//!
//! Limits, stated rather than hidden:
//!
//! * one output only: the first connected connector, no hotplug handling;
//!   a connector or mode that changes makes later calls fail with the
//!   kernel's error, and the host must treat that as a loss of the display;
//! * the buffers are CPU-mapped dumb buffers for public pixels; [`Display::wipe`]
//!   zeroes them, but no claim is made about copies the driver or the
//!   scanout hardware may keep;
//! * a page flip accepted by the kernel is only a request; the frame counts
//!   as presented once its completion event is read;
//! * restoring the previous CRTC at drop is attempted, never guaranteed.

use std::fs::File;
use std::io;
use std::os::fd::{AsFd, BorrowedFd};
use std::sync::atomic::{AtomicBool, Ordering::SeqCst};
use std::sync::Arc;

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
/// Colour depth of XRGB8888, as `ADDFB` expects it.
const DEPTH: u32 = 24;

/// The card, shared by the display and its master handle.
#[derive(Clone)]
struct Card(Arc<File>);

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
        self.card.acquire_master_lock()?;
        self.regained.store(true, SeqCst);
        Ok(())
    }

    fn release(&self) -> io::Result<()> {
        self.card.release_master_lock()
    }
}

/// One DRM output with two buffers.
pub struct Display {
    card: Card,
    connector: connector::Handle,
    crtc: crtc::Handle,
    mode: Mode,
    width: u32,
    height: u32,
    buffers: [Buffer; 2],
    /// Index of the buffer to draw into.
    back: usize,
    /// A page flip was requested and its completion not yet read.
    pending: bool,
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
        let card = Card(Arc::new(card));
        card.acquire_master_lock()?;
        let resources = card.resource_handles()?;
        let mut chosen = None;
        for handle in resources.connectors() {
            let info = card.get_connector(*handle, false)?;
            if info.state() == connector::State::Connected && !info.modes().is_empty() {
                chosen = Some(info);
                break;
            }
        }
        let connector = chosen.ok_or_else(|| not_found("no connected output"))?;
        let current = connector
            .current_encoder()
            .and_then(|encoder| card.get_encoder(encoder).ok())
            .and_then(|encoder| encoder.crtc());
        let mut possible = Vec::new();
        for encoder in connector.encoders() {
            possible.extend(resources.filter_crtcs(card.get_encoder(*encoder)?.possible_crtcs()));
        }
        let crtc = pick_crtc(current, &possible).ok_or_else(|| not_found("no usable CRTC"))?;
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
            connector: connector.handle(),
            crtc,
            mode,
            width,
            height,
            buffers: [Buffer::empty(), Buffer::empty()],
            back: 0,
            pending: false,
            regained: Arc::new(AtomicBool::new(true)),
            saved,
        };
        // On error, Drop destroys what was made and restores the CRTC.
        for index in 0..2 {
            display.buffers[index] = display.allocate()?;
        }
        display.wipe()?;
        Ok(display)
    }

    fn allocate(&self) -> io::Result<Buffer> {
        let mut dumb =
            self.card
                .create_dumb_buffer((self.width, self.height), DrmFourcc::Xrgb8888, BPP)?;
        let framebuffer = match self.card.add_framebuffer(&dumb, DEPTH, BPP) {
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
        let (width, height) = (self.width, self.height);
        let card = self.card.clone();
        let dumb = self.buffers[self.back]
            .dumb
            .as_mut()
            .ok_or_else(|| io::Error::other("buffer released"))?;
        let pitch = pitch_of(dumb);
        let mapping = card.map_dumb_buffer(dumb)?;
        Ok(Frame {
            mapping,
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
        if self.pending {
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                "a flip is pending",
            ));
        }
        let framebuffer = self.buffers[self.back]
            .framebuffer
            .ok_or_else(|| io::Error::other("buffer released"))?;
        if self.regained.load(SeqCst) {
            self.card.set_crtc(
                self.crtc,
                Some(framebuffer),
                (0, 0),
                &[self.connector],
                Some(self.mode),
            )?;
            self.regained.store(false, SeqCst);
            self.back ^= 1;
            return Ok(());
        }
        self.card
            .page_flip(self.crtc, framebuffer, PageFlipFlags::EVENT, None)?;
        self.pending = true;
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
        let events = match self.card.receive_events() {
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
            self.pending = false;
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

    /// Forgets a pending flip whose completion will never be read, after
    /// master was dropped: the host redraws once the console is back.
    pub fn forget_pending(&mut self) {
        self.pending = false;
    }

    /// Zeroes both buffers.
    ///
    /// # Errors
    ///
    /// A buffer could not be mapped; the others are still zeroed.
    pub fn wipe(&mut self) -> io::Result<()> {
        let card = self.card.clone();
        let mut result = Ok(());
        for buffer in &mut self.buffers {
            if let Some(dumb) = buffer.dumb.as_mut() {
                match card.map_dumb_buffer(dumb) {
                    Ok(mut mapping) => mapping.fill(0),
                    Err(error) => result = Err(error),
                }
            }
        }
        result
    }
}

impl Drop for Display {
    fn drop(&mut self) {
        let _ = self.wipe();
        // Attempted, never guaranteed: master may be gone, or the previous
        // framebuffer may no longer exist.
        let _ = self.card.set_crtc(
            self.crtc,
            self.saved.framebuffer,
            self.saved.position,
            &[self.connector],
            self.saved.mode,
        );
        for buffer in &mut self.buffers {
            std::mem::replace(buffer, Buffer::empty()).destroy(&self.card);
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
/// the connector's encoders can drive.
fn pick_crtc<T: Copy + PartialEq>(current: Option<T>, possible: &[T]) -> Option<T> {
    current.or_else(|| possible.first().copied())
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
        assert_eq!(pick_crtc(Some(7), &[3, 4]), Some(7));
        assert_eq!(pick_crtc(None, &[3, 4]), Some(3));
        assert_eq!(pick_crtc::<u32>(None, &[]), None);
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
