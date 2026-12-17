//! A KMS platform for ManyUI hosts on Linux: DRM output, ownership of one
//! virtual console and grabbed keyboards decoded with XKB.
//!
//! Contract: Installer `architecture/kms-input.md` (UI-013). The platform
//! reports acquisition, loss, return and errors; the host keeps every
//! secret value and decides when secret input reopens.
//!
//! * [`display`]: one DRM output, double-buffered XRGB8888 dumb buffers,
//!   flips with completion events, master dropped while the console is away.
//! * [`console`]: the virtual-console owner: `VT_PROCESS`, `KD_GRAPHICS`,
//!   `K_OFF`, grabs, ordered restoration and the input word's generations.
//! * [`keyboard`]: evdev keyboards grabbed exclusively, hotplug, XKB
//!   decoding with the exact tuple given, dead keys and composition.
//!
//! Unsafe code is denied except in `sys`, which holds the console ioctls.

pub mod console;
pub mod display;
pub mod keyboard;
pub mod sys;

pub use manyui_kms_core::input::{
    Event, Generation, InputWord, Key, LossReason, Outcome, SendEnd, Stage, State, Step, StepReport,
};
