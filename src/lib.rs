//! Initial DRM/KMS discovery through a caller-supplied device descriptor.
//!
//! This is not yet a display backend: it cannot set a mode, allocate or
//! present a framebuffer, manage a seat, handle input, or clear secrets.
#![forbid(unsafe_code)]

use std::fs::File;
use std::io;
use std::os::fd::{AsFd, BorrowedFd};

use drm::control::{connector, Device as ControlDevice, Mode};
use manyui_kms_core::{Connection, ConnectorDiscovery, ConnectorSummary, ModeSummary};

/// A DRM card owned by the caller's platform session.
///
/// The caller opens the descriptor and must supply a DRM primary node with
/// access suitable for its environment. No device discovery or privilege
/// acquisition is performed by this constructor.
pub struct Card(File);

impl AsFd for Card {
    fn as_fd(&self) -> BorrowedFd<'_> {
        self.0.as_fd()
    }
}

impl drm::Device for Card {}
impl ControlDevice for Card {}

/// A connector and its cached kernel-reported modes at one point in time.
///
/// This information can become stale on hotplug or seat changes. A snapshot
/// is not a reservation and does not prove that a mode can be presented.
pub struct Connector {
    pub handle: connector::Handle,
    pub state: connector::State,
    pub modes: Vec<Mode>,
}

impl Card {
    /// Take ownership of an already-open descriptor. Validation happens when
    /// the first DRM query is made; errors are returned to the caller.
    pub fn from_file(file: File) -> Self {
        Self(file)
    }

    /// Query connectors without forcing a probe or modifying display state.
    ///
    /// An error querying any connector fails the entire snapshot so callers
    /// do not mistake an incomplete list for a usable configuration.
    pub fn connectors(&self) -> io::Result<Vec<Connector>> {
        let resources = self.resource_handles()?;
        resources
            .connectors()
            .iter()
            .map(|&handle| {
                let info = self.get_connector(handle, false)?;
                Ok(Connector {
                    handle,
                    state: info.state(),
                    modes: info.modes().to_vec(),
                })
            })
            .collect()
    }
}

impl ConnectorDiscovery for Card {
    type Error = io::Error;

    fn snapshot(&self) -> io::Result<Vec<ConnectorSummary>> {
        Ok(self
            .connectors()?
            .into_iter()
            .map(|connector| ConnectorSummary {
                id: connector.handle.into(),
                connection: match connector.state {
                    connector::State::Connected => Connection::Connected,
                    connector::State::Disconnected => Connection::Disconnected,
                    connector::State::Unknown => Connection::Unknown,
                },
                modes: connector
                    .modes
                    .iter()
                    .map(|mode| {
                        let (width, height) = mode.size();
                        ModeSummary {
                            width,
                            height,
                            refresh_hz: mode.vrefresh(),
                        }
                    })
                    .collect(),
            })
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_a_non_drm_descriptor_without_fabricating_a_snapshot() {
        let card = Card::from_file(File::open("/dev/null").unwrap());
        assert!(card.connectors().is_err());
        assert!(card.snapshot().is_err());
    }
}
