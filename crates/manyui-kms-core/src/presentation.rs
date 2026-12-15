//! Bookkeeping for a future public renderer; this does not present pixels.
//!
//! The backend must call `presented` only after a real presentation has
//! completed. Surface, seat, display or focus loss must invalidate the gate.
//! This bookkeeping alone proves neither visibility nor input safety.

use std::sync::atomic::{AtomicU64, Ordering};

// Generations from different gates in this process must never compare equal.
// Tokens are in-memory only; they do not establish device or seat identity.
static NEXT_GATE: AtomicU64 = AtomicU64::new(1);

/// A frame's visibility, measured by the renderer before presentation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Visibility {
    pub whole: bool,
    pub focus_visible: bool,
}

/// Opaque identifier for one presentation attempt or captured event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Generation {
    gate: u64,
    frame: u64,
}

/// A failed prepare, including exhaustion of the generation counter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    DoesNotFit,
    Exhausted,
}

/// Tracks prepared and actually presented public frames, never their pixels.
pub struct PresentationGate {
    gate: u64,
    generation: u64,
    pending: Option<(Generation, Visibility)>,
    visible: Option<(Generation, Visibility)>,
}

impl PresentationGate {
    /// Create an isolated gate. Exhaustion is reported rather than reusing an
    /// identity. Its tokens must not cross a process restart or fork.
    pub fn new() -> Result<Self, Refusal> {
        let mut candidate = NEXT_GATE.load(Ordering::Relaxed);
        let gate = loop {
            let next = candidate.checked_add(1).ok_or(Refusal::Exhausted)?;
            match NEXT_GATE.compare_exchange_weak(
                candidate,
                next,
                Ordering::Relaxed,
                Ordering::Relaxed,
            ) {
                Ok(_) => break candidate,
                Err(actual) => candidate = actual,
            }
        };
        Ok(Self {
            gate,
            generation: 0,
            pending: None,
            visible: None,
        })
    }

    /// Begin a new frame. Previously presented content immediately becomes
    /// ineligible for input; the caller must clear the physical surface when
    /// required by its renderer contract.
    pub fn prepare(
        &mut self,
        visibility: Visibility,
        whole_required: bool,
    ) -> Result<Generation, Refusal> {
        self.pending = None;
        self.visible = None;
        let next = self.generation.checked_add(1).ok_or(Refusal::Exhausted)?;
        self.generation = next;
        if whole_required && !visibility.whole {
            return Err(Refusal::DoesNotFit);
        }
        let generation = Generation {
            gate: self.gate,
            frame: next,
        };
        self.pending = Some((generation, visibility));
        Ok(generation)
    }

    /// Record a completed presentation. Returns false for an old or
    /// invalidated completion, including an acknowledgement received twice.
    pub fn presented(&mut self, generation: Generation) -> bool {
        match self.pending {
            Some((expected, visibility)) if expected == generation => {
                self.pending = None;
                self.visible = Some((expected, visibility));
                true
            }
            _ => false,
        }
    }

    /// Invalidate before clearing or whenever the surface/seat/focus changes.
    pub fn invalidate(&mut self) {
        self.pending = None;
        self.visible = None;
    }

    /// The current completed presentation, if still valid.
    pub fn current(&self) -> Option<(Generation, Visibility)> {
        self.visible
    }

    /// A captured event may be considered only while its frame is current.
    /// This does not classify keys, track releases or authorize an action.
    pub fn event_is_current(&self, generation: Generation) -> bool {
        self.visible
            .is_some_and(|(current, _)| current == generation)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WHOLE: Visibility = Visibility {
        whole: true,
        focus_visible: true,
    };

    #[test]
    fn no_frame_is_current_until_its_completion() {
        let mut gate = PresentationGate::new().unwrap();
        let first = gate.prepare(WHOLE, true).unwrap();
        assert_eq!(gate.current(), None);
        assert!(!gate.event_is_current(first));
        assert!(gate.presented(first));
        assert_eq!(gate.current(), Some((first, WHOLE)));
        assert!(!gate.presented(first));
    }

    #[test]
    fn resize_or_new_frame_invalidates_events_and_late_completions() {
        let mut gate = PresentationGate::new().unwrap();
        let first = gate.prepare(WHOLE, true).unwrap();
        assert!(gate.presented(first));
        let second = gate.prepare(WHOLE, true).unwrap();
        assert!(!gate.event_is_current(first));
        gate.invalidate();
        assert!(!gate.presented(second));
        let third = gate.prepare(WHOLE, true).unwrap();
        assert!(!gate.presented(second));
        assert!(gate.presented(third));
        assert!(!gate.event_is_current(first));
    }

    #[test]
    fn late_acknowledgement_does_not_consume_new_pending_frame() {
        let mut gate = PresentationGate::new().unwrap();
        let first = gate.prepare(WHOLE, true).unwrap();
        let second = gate.prepare(WHOLE, true).unwrap();
        assert!(!gate.presented(first));
        assert_eq!(gate.current(), None);
        assert!(gate.presented(second));
        assert_eq!(gate.current(), Some((second, WHOLE)));
    }

    #[test]
    fn incomplete_required_frame_is_refused_and_revokes_old_frame() {
        let mut gate = PresentationGate::new().unwrap();
        let first = gate.prepare(WHOLE, true).unwrap();
        assert!(gate.presented(first));
        assert_eq!(
            gate.prepare(
                Visibility {
                    whole: false,
                    focus_visible: false
                },
                true
            ),
            Err(Refusal::DoesNotFit)
        );
        assert_eq!(gate.current(), None);
        assert!(!gate.event_is_current(first));
    }

    #[test]
    fn generation_exhaustion_fails_closed() {
        let mut gate = PresentationGate {
            gate: 1,
            generation: u64::MAX,
            pending: None,
            visible: None,
        };
        assert_eq!(gate.prepare(WHOLE, true), Err(Refusal::Exhausted));
        assert_eq!(gate.current(), None);
    }

    #[test]
    fn a_different_gate_never_accepts_an_old_gate_generation() {
        let mut old = PresentationGate::new().unwrap();
        let first = old.prepare(WHOLE, true).unwrap();
        assert!(old.presented(first));
        let mut replacement = PresentationGate::new().unwrap();
        let second = replacement.prepare(WHOLE, true).unwrap();
        assert_ne!(first, second);
        assert!(!replacement.presented(first));
        assert!(replacement.presented(second));
        assert!(!replacement.event_is_current(first));
    }
}
