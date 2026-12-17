//! Grabbed evdev keyboards decoded with XKB.
//!
//! Implements [`KeyboardSet`](crate::console::KeyboardSet).

/// The exact XKB tuple the engine gives (I18N-003): no fallback.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct XkbTuple {
    pub rules: String,
    pub model: String,
    pub layout: String,
    pub variant: String,
    pub options: String,
}
