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
//! * private screens (MUI-050): [`display::Display::enter_private`] and
//!   [`display::Display::leave_private`], a wipe at console loss, and
//!   [`sys::Pinned`] for the host's private frame.
//!
//! Unsafe code is denied except in `sys`, which holds the console ioctls
//! and the memory calls (`mlock`, `madvise`, `prctl`).
//!
//! No export: the public API hands out no GEM handle, no dumb-buffer handle
//! and no card descriptor, and nothing here calls the PRIME or flink
//! ioctls; a test scans these sources for them.

pub mod console;
pub mod display;
pub mod keyboard;
pub mod pointer;
pub mod sys;

pub use manyui_kms_core::input::{
    Event, Generation, InputWord, Key, LossReason, Outcome, Pointer, SendEnd, Stage, State, Step,
    StepReport,
};

#[cfg(test)]
mod no_export {
    /// Every source file of this crate, tests included.
    const SOURCES: [(&str, &str); 7] = [
        ("lib.rs", include_str!("lib.rs")),
        ("console.rs", include_str!("console.rs")),
        ("console/tests.rs", include_str!("console/tests.rs")),
        ("display.rs", include_str!("display.rs")),
        ("keyboard.rs", include_str!("keyboard.rs")),
        ("pointer.rs", include_str!("pointer.rs")),
        ("sys.rs", include_str!("sys.rs")),
    ];

    #[test]
    fn no_source_calls_an_export_or_import() {
        // The drm 0.15 calls that export a buffer to a PRIME descriptor or
        // import one, the call that opens a buffer by its flink name, the
        // raw ioctl wrappers and the flink name type. Spelt in pieces, so
        // that this file does not match itself.
        let forbidden = [
            ["prime", "_fd"].concat(),
            ["to", "_prime"].concat(),
            ["open", "_buffer"].concat(),
            ["flink", "("].concat(),
            ["gem", "::"].concat(),
            ["drm", "_ffi"].concat(),
            ["buffer::", "name"].concat(),
        ];
        for (name, source) in SOURCES {
            let source = source.to_lowercase();
            for word in &forbidden {
                assert!(!source.contains(word.as_str()), "{name} names {word}");
            }
        }
    }
}
