//! HID boot-protocol keyboards and mice (`drivers/hid/usbhid/usbkbd.c`,
//! `usbmouse.c`, and the boot-interface parts of `hid-core.c`).
//!
//! Probe and start are control-path (`async`); the report path is sync:
//! the caller keeps one interrupt IN transfer queued with
//! [`BootInterface::submit`], and on its completion feeds the report bytes
//! to [`Keyboard::report`] or [`MouseReport::parse`](crate::wire::hid::MouseReport::parse) and resubmits
//! ([`resubmit_after`] says whether to).
//!
//! Start sends SET_PROTOCOL(boot) and SET_IDLE(0). Linux's `usbkbd`
//! sends neither and `usbhid` sends only SET_IDLE: both parse whatever
//! the device sends after reset, which is the *report* protocol (HID
//! 1.11 7.2.6); a driver that only understands the boot layout must ask
//! for it, as firmware does. A stall on either request is ignored
//! (`hid_set_idle`'s result is ignored in Linux too).

use hw::{Barrier, ByteSource, Diag, Segment, Sleep, log};

use crate::config::Configuration;
use crate::ctrl::Config;
use crate::enumerate::{Device, control_msg};
use crate::error::{ErrorExt, Result, Wait};
use crate::host::{HostController, Transfer, TransferError};
use crate::wire::ch9::{EndpointDescriptor, class};
use crate::wire::hid::{self as hidwire, KeyEvents, KeyboardReport, boot};

/// What a boot interface is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BootKind {
    /// `USB_INTERFACE_PROTOCOL_KEYBOARD`.
    Keyboard,
    /// `USB_INTERFACE_PROTOCOL_MOUSE`.
    Mouse,
}

/// A bound boot-protocol interface (`struct usb_kbd` / `struct usb_mouse`
/// without the input device).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootInterface {
    /// Interface number.
    pub interface: u8,
    /// Keyboard or mouse.
    pub kind: BootKind,
    /// The interrupt IN endpoint.
    pub endpoint: EndpointDescriptor,
    /// Bytes per report transfer: `min(maxp, 8)` (`usb_kbd_probe`,
    /// `usb_mouse_probe`).
    pub report_len: u32,
}

impl BootInterface {
    /// `usb_kbd_probe` / `usb_mouse_probe` over altsetting 0 of every
    /// interface: class HID, subclass boot, protocol keyboard or mouse,
    /// exactly one endpoint and it interrupt IN. The `n`th match (0 =
    /// first), so a composite keyboard+mouse device yields both.
    #[must_use]
    pub fn probe<const I: usize, const E: usize, const R: usize>(
        config: &Configuration<I, E, R>,
        n: usize,
    ) -> Option<Self> {
        config
            .interfaces()
            .iter()
            .filter_map(|i| {
                let d = i.desc;
                if d.alternate_setting != 0
                    || d.class != class::HID
                    || d.sub_class != boot::SUBCLASS_BOOT
                {
                    return None;
                }
                let kind = match d.protocol {
                    boot::PROTOCOL_KEYBOARD => BootKind::Keyboard,
                    boot::PROTOCOL_MOUSE => BootKind::Mouse,
                    _ => return None,
                };
                if d.num_endpoints != 1 || i.endpoints != 1 {
                    return None;
                }
                let ep = config.endpoints_of(d.interface_number, 0).next()?.desc;
                if !ep.is_int_in() {
                    return None;
                }
                Some(Self {
                    interface: d.interface_number,
                    kind,
                    endpoint: ep,
                    report_len: u32::from(ep.maxp().min(8)),
                })
            })
            .nth(n)
    }

    /// Ask for the boot protocol and an idle rate of 0 (report only on
    /// change). Stalls are ignored; a vanished device is an error.
    pub async fn start<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
    ) -> Result<()> {
        for setup in [
            hidwire::set_protocol(self.interface, true),
            hidwire::set_idle(self.interface, 0, 0),
        ] {
            match control_msg(
                host,
                hal,
                cfg,
                dev,
                setup,
                None,
                cfg.timeouts.ctrl_set,
                Wait::ClassRequest,
            )
            .await
            {
                Err(e) if e.is_gone() => return Err(e),
                Err(e) => log!(
                    hal,
                    Debug,
                    "interface {} request {:#x}: {e}",
                    self.interface,
                    setup.request
                ),
                Ok(_) => {}
            }
        }
        Ok(())
    }

    /// Queue the report transfer into `buf` (at least `report_len`
    /// bytes): `usb_submit_urb(kbd->irq)`. Sync; never waits.
    #[inline]
    pub fn submit<HC: HostController, H: Sleep + Barrier + Diag>(
        &self,
        host: &mut HC,
        hal: &H,
        dev: &Device,
        buf: Segment,
        token: u32,
    ) -> core::result::Result<(), TransferError> {
        host.submit(
            hal,
            dev.handle,
            Transfer::new(
                self.endpoint.address,
                Segment::new(buf.addr, buf.len.min(self.report_len)),
                token,
            ),
        )
    }

    /// Set the keyboard LEDs (`usb_kbd_event` → SET_REPORT(output));
    /// `leds` is a [`hidwire::led`] mask written to `iobuf[0]`.
    pub async fn set_leds<HC: HostController, H: Sleep + Barrier + Diag, D: hw::DmaBuffer>(
        &self,
        host: &mut HC,
        hal: &H,
        cfg: &Config,
        dev: &Device,
        iobuf: &mut D,
        leds: u8,
    ) -> Result<()> {
        iobuf.write_u8(0, leds);
        iobuf.sync_for_device(0, 1);
        control_msg(
            host,
            hal,
            cfg,
            dev,
            hidwire::set_leds(self.interface),
            Some(Segment::new(iobuf.bus_addr(), 1)),
            cfg.timeouts.ctrl_set,
            Wait::ClassRequest,
        )
        .await
        .map(|_| ())
    }
}

/// What to do with a completed report transfer (`usb_kbd_irq`'s status
/// switch): `Some(true)` process the report and resubmit, `Some(false)`
/// resubmit without processing (an error; Linux notes "-EPIPE: should
/// clear the halt" and does not), `None` stop (unlinked or gone).
#[must_use]
pub const fn resubmit_after(status: &core::result::Result<(), TransferError>) -> Option<bool> {
    match status {
        Ok(()) => Some(true),
        Err(
            TransferError::Cancelled | TransferError::Disconnected | TransferError::ControllerGone,
        ) => None,
        Err(_) => Some(false),
    }
}

/// Boot keyboard state: the previous report (`kbd->old`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Keyboard {
    old: KeyboardReport,
}

impl Keyboard {
    /// Nothing pressed.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            old: KeyboardReport {
                modifiers: 0,
                keys: [0; 6],
            },
        }
    }

    /// The last report seen.
    #[must_use]
    pub const fn state(&self) -> &KeyboardReport {
        &self.old
    }

    /// `usb_kbd_irq` for a successful transfer: the transitions from the
    /// previous report, which becomes `bytes`. Sync, no allocation.
    #[inline]
    pub fn report<B: ByteSource + ?Sized>(&mut self, bytes: &B) -> KeyEvents {
        let new = KeyboardReport::parse(bytes);
        let ev = KeyEvents::diff(&self.old, &new);
        self.old = new;
        ev
    }

    /// Release everything (the device went away): the events that bring
    /// the state back to nothing pressed.
    pub fn release_all(&mut self) -> KeyEvents {
        let ev = KeyEvents::diff(&self.old, &KeyboardReport::default());
        self.old = KeyboardReport::default();
        ev
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keyboard_tracks_reports() {
        let mut k = Keyboard::new();
        let ev = k.report(&[0u8, 0, 4, 0, 0, 0, 0, 0][..]);
        assert_eq!(ev.len(), 1);
        assert!(ev.as_slice()[0].pressed);
        assert_eq!(k.state().keys[0], 4);
        let ev = k.release_all();
        assert_eq!(ev.len(), 1);
        assert!(!ev.as_slice()[0].pressed);
        assert_eq!(resubmit_after(&Ok(())), Some(true));
        assert_eq!(resubmit_after(&Err(TransferError::Stall)), Some(false));
        assert_eq!(resubmit_after(&Err(TransferError::Disconnected)), None);
    }
}
