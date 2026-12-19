# manyui-kms — experimental Rust platform

This is the beginning of a ManyUI-owned KMS platform, separate from the
`gui-fbui` experiment. It currently accepts a caller-supplied open file and
queries DRM connector state and cached modes without forcing a probe. It does
not open devices implicitly, acquire DRM master, change modes or present a
frame. Errors fail the entire query rather than reporting a partial snapshot.

The first dependency is the Rust `drm` crate 0.15.0. It wraps Linux DRM
ioctls and contains unsafe code internally; `manyui-kms` itself forbids unsafe
code. The caller retains responsibility for seat permissions and lifecycle.

`manyui-kms-core` has no dependencies and defines `ConnectorDiscovery` and
platform-independent snapshot types. `manyui-kms::Card` implements the port;
its existing DRM-native `connectors()` API remains available. Snapshot IDs
are scoped observations, not stable device identities or mode-setting
tokens. Discovery fails as a whole on errors. This first port says nothing
about seat, presentation, input or rendering, which need separate contracts.

The core also provides an experimental `presentation::PresentationGate` for
prepared and acknowledged frame generations. A generation belongs to one
gate instance, so an event from a replaced gate cannot match a new one. The
backend must only acknowledge actual presentation, capture the generation at
event arrival, and invalidate on surface, seat or focus loss. The gate does
not itself display or clear pixels, authenticate event provenance, track key
releases, accept secrets, or prove a hardware acknowledgement. Tokens must
not cross a process restart or fork.

`manyui_kms_core::surface` is a bounded off-screen buffer for **public**
logical RGB pixels with checked rectangle drawing. It does not render text,
measure or present views, or negotiate hardware byte formats. It is
not suitable for secrets: its memory and copies are not zeroized.

For a host that has independently established little-endian XRGB8888,
`Surface::copy_xrgb8888_le` copies public pixels into a caller-provided byte
slice with an explicit row pitch. It checks all bounds before writing and
leaves row padding untouched. It does not negotiate a DRM format, allocate or
map a framebuffer, prove scanout, or clear private content.
`Surface::copy_rect_xrgb8888_le` copies one rectangle the same way, in
place, so that a renderer renews only the damaged part of a back buffer.

The platform's `Display::physical_size_mm` reports the chosen connector's
physical size, as the driver gives it at open, or none when it is unknown
(a zero dimension, as under QEMU).

Private screens (MUI-050, `architecture/private-notice-kms.md` in the
specification): `Display::enter_private` and `Display::leave_private`
(blank frame confirmed on the CRTC, then both dumb buffers overwritten with
volatile writes), a wipe in the console owner's release before master is
dropped, and `sys::Pinned`, which locks a private frame's whole pages and
keeps them out of forks and core dumps. The platform calls no PRIME or flink
ioctl and hands out no buffer handle or card descriptor; a test scans the
sources. Unqualified: per-driver scanout copies are a point of hardware
qualification.

It is **not an Installer renderer**. Required work includes session and VT
ownership, mode/CRTC selection, buffers and completed presentation, resize
and hotplug invalidation, input and exact XKB with dead/Compose detection,
secret and private-QR handling, software drawing, desktop support, and
qualification in disposable VMs and on hardware. The existing GUI and its
product pins remain unchanged.

No device has been opened or modified while preparing this code. Tests and
builds belong on the agreed the build machine or MacBook execution hosts; DRM hardware,
VT and VM tests require a separately coordinated slot.
