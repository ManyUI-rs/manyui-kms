# manyui-kms — experimental Rust platform

This is the beginning of a ManyUI-owned KMS platform, separate from the
`gui-fbui` experiment. It currently accepts a caller-supplied open file and
queries DRM connector state and cached modes without forcing a probe. It does
not open devices implicitly, acquire DRM master, change modes or present a
frame. Errors fail the entire query rather than reporting a partial snapshot.

The first dependency is the Rust `drm` crate 0.15.0. It wraps Linux DRM
ioctls and contains unsafe code internally; `manyui-kms` itself forbids unsafe
code. The caller retains responsibility for seat permissions and lifecycle.

It is **not an Installer renderer**. Required work includes session and VT
ownership, mode/CRTC selection, buffers and completed presentation, resize
and hotplug invalidation, input and exact XKB with dead/Compose detection,
secret and private-QR handling, software drawing, desktop support, and
qualification in disposable VMs and on hardware. The existing GUI and its
product pins remain unchanged.

No device has been opened or modified while preparing this code. Tests and
builds belong on the agreed the build machine or MacBook execution hosts; DRM hardware,
VT and VM tests require a separately coordinated slot.
