//! Class drivers over the core: HID boot keyboards and mice
//! (`drivers/hid/usbhid/usbkbd.c`, `usbmouse.c`) and mass storage over
//! the Bulk-Only Transport (`drivers/usb/storage/transport.c`). The hub
//! class driver is [`crate::hub`].
//!
//! Each binds to a parsed [`Configuration`](crate::config::Configuration)
//! with a `probe` that returns the interface it would claim, runs its
//! control-path setup as `async fn`s over a
//! [`HostController`](crate::host::HostController), and keeps its data
//! path synchronous.

#[cfg(feature = "hid")]
pub mod hid;
#[cfg(feature = "storage")]
pub mod storage;
