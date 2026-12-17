//! Platform-independent display discovery types and port.
//!
//! This crate neither opens devices nor asserts that a screen can be shown.
//! In particular, a discovery snapshot is not a seat or a display lease.
#![forbid(unsafe_code)]

pub mod input;
pub mod presentation;
pub mod surface;

/// A connector's reported connection state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Connection {
    Connected,
    Disconnected,
    Unknown,
}

/// Descriptive dimensions and refresh information, not a modesetting token.
/// Distinct hardware modes can have the same dimensions and refresh rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModeSummary {
    pub width: u16,
    pub height: u16,
    pub refresh_hz: u32,
}

/// An observation scoped to the adapter and the instant it was taken.
/// The ID must not be reused across devices, sessions or later snapshots as
/// proof of identity. Hotplug or seat changes can invalidate all observations.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConnectorSummary {
    pub id: u32,
    pub connection: Connection,
    pub modes: Vec<ModeSummary>,
}

/// Query the currently reported connector descriptions without changing a mode.
/// An error means the entire snapshot is unavailable, not an empty list.
pub trait ConnectorDiscovery {
    type Error;

    fn snapshot(&self) -> Result<Vec<ConnectorSummary>, Self::Error>;
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Fake(Result<Vec<ConnectorSummary>, &'static str>);

    impl ConnectorDiscovery for Fake {
        type Error = &'static str;

        fn snapshot(&self) -> Result<Vec<ConnectorSummary>, Self::Error> {
            self.0.clone()
        }
    }

    // A consumer can distinguish an unavailable snapshot from a valid
    // empty observation without using DRM or opening a device.
    fn connected_count<D: ConnectorDiscovery>(discovery: &D) -> Result<usize, D::Error> {
        Ok(discovery
            .snapshot()?
            .iter()
            .filter(|c| c.connection == Connection::Connected)
            .count())
    }

    #[test]
    fn consumer_can_use_fake_and_handle_unavailable_separately_from_empty() {
        assert_eq!(connected_count(&Fake(Ok(Vec::new()))), Ok(0));
        assert_eq!(
            connected_count(&Fake(Err("unavailable"))),
            Err("unavailable")
        );
        let output = ConnectorSummary {
            id: 7,
            connection: Connection::Connected,
            modes: vec![],
        };
        assert_eq!(connected_count(&Fake(Ok(vec![output]))), Ok(1));
    }
}
