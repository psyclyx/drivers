//! # pure-btusb
//!
//! A pure, `no_std`, allocation-free reimplementation of Linux's
//! Bluetooth USB transport (`drivers/bluetooth/btusb.c`, now
//! `btusb_main.c`): which devices it binds and with which quirks, where
//! commands, events and ACL data travel, how events and ACL packets are
//! reassembled from USB transfers, and the generic setup hooks. It sits
//! between `pure-usb` (the USB core and its [`HostController`]) and
//! `pure-bt-hci` (the HCI core), implementing the latter's
//! [`Transport`](bt_hci::Transport).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`quirks`] | `BTUSB_*` flags (`hw::flags!`), `btusb_table[]` (32 rows) and `quirks_table[]` (376 rows) with `usb_match_one_id`, the flag → `HCI_QUIRK_*`/request/setup mapping of `btusb_probe`, the module parameters. |
//! | [`reasm`] | [`Reassembler`]: `btusb_recv_intr`/`_bulk`/`_isoc` as a pure state machine over a frame buffer. |
//! | [`bind`](mod@bind) | Interface choice, endpoint [`Layout`], the SCO interface and its altsetting policy (`btusb_work`). |
//! | [`transport`] | [`BtUsb`]: the transport over a host controller. |
//! | [`setup`] | `btusb_setup_csr` (CSR clone detection) and `btusb_setup_bcm92035`; firmware setups are reported, not run. |
//! | [`ctrl`] | [`Config`]/[`Timeouts`]. |
//! | [`error`] | [`Error`] (`hw::errors!`): [`Wait`], [`Invalid`], [`Unsupported`], [`Fault`]. |
//!
//! ## Who owns what
//!
//! * [`BtUsb<HC, D>`](BtUsb) owns the host controller handle `HC` (an
//!   owned host, or the caller's shared handle implementing
//!   [`HostController`]), the enumerated [`usb::Device`], its
//!   [`Layout`] and [`Binding`], two caller DMA buffers (receive:
//!   [`transport::RX_BUFFER`] bytes for the interrupt and two bulk
//!   transfers; command: [`transport::CMD_BUFFER`]) and the reassembly
//!   state. It is the transport `X` the caller hands `bt_hci`'s
//!   [`Data::send`](bt_hci::Data::send), [`Demux::poll`](bt_hci::Demux::poll)
//!   and, inside a [`Link`](bt_hci::Link), the `async` [`Control`](bt_hci::Control)
//!   methods; [`BtUsb::into_parts`] gives the host and buffers back. A
//!   caller that keeps its host for other devices passes `&mut host` as
//!   `HC` (`usb` implements [`HostController`] for `&mut HC`).
//! * Outbound ACL payload stays in the caller's memory; inbound packets
//!   are copied once, from the transfer's DMA buffer into the frame
//!   buffer, as Linux's `skb_put_data`.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. Linux runs the completion
//! handlers in interrupt context under `data->rxlock`/`txlock`; here
//! every method takes `&mut self` and the caller serialises.
//!
//! ## Waiting
//!
//! [`Transport::recv`](bt_hci::Transport::recv),
//! [`send_data`](bt_hci::Transport::send_data) and
//! [`take_sent`](bt_hci::Transport::take_sent) never wait. Commands
//! (`send_command`), `open`, `close`, [`identify`] and the setup hooks are
//! `async`, bounded by [`Timeouts`] or the HCI core's.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`identify`] (match the tables, read endpoints, the ATH3012 ROM check), [`BtUsb::new`] (no I/O) | `btusb_probe` |
//! | handoff | [`setup::run`] between `Control::open` and `init` (the HCI core's handoff stage) | `hdev->setup` |
//! | reset | HCI Reset in `bt_hci::Control::init` (`RESET_ON_CLOSE` moves it to close) | `hci_reset_sync`; the `reset` parameter |
//! | configure | [`BtUsb::select_isoc_alt`] | `btusb_work` |
//! | start | `Transport::open` ([`State::Open`]) (one interrupt and two bulk transfers in flight) | `btusb_open` |
//! | stop | `Transport::close` ([`State::Closed`]) (cancel every transfer, drop partial packets) | `btusb_close`, `btusb_flush` |
//! | recover | a failed receive transfer is counted and resubmitted (an endpoint the host halted after a Stall is not cleared, as Linux does not: the resubmit fails and `recv` reports it); a corrupt packet is dropped and counted; USB reset of the device is the caller's (`usb::enumerate::port_init` with `existing`) | `btusb_intr_complete`, `btusb_reset` → `usb_queue_reset_device` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! after pure-usb enumerated and configured the device (config = its Configuration):
//!   (layout, binding) = btusb::identify(&mut host, hal, &usb_cfg, &dev, &config, &mut scratch).await?
//!   xport = BtUsb::new(host, dev, layout, binding, rx_dma, cmd_dma, btusb::Config::LINUX)?
//!   ctl   = bt_hci::Control::new(bt_hci::Config::with_quirks(binding.quirks)); data = bt_hci::Data::<8>::new()
//!   ctl.open(hal, &mut xport).await?
//!   link  = bt_hci::Link::new(&mut xport, &mut data, deliver)
//!   btusb::setup::run(&mut ctl, &mut link, hal, binding.setup, dev.descriptor.device_version).await?
//!   info  = ctl.init(hal, &mut link).await?
//!   then bt_hci's data path: Demux::new(&mut ctl, &mut data).poll(hal, &mut xport), data.send(..)
//! ```
//!
//! ## Not implemented
//!
//! SCO over isochronous transfers (the altsetting is selected, packets
//! are not moved), Bulk Serialization (H:4) mode (detected; the legacy
//! protocol is used, Linux's fallback), the vendor firmware downloaders
//! (Intel, Broadcom, Realtek, MediaTek, Qualcomm/Atheros), the Broadcom
//! diagnostic interface, autosuspend, remote wakeup, out-of-band wake,
//! the `force_poll_sync` mode, Marvell/Intel/Realtek/QCA vendor event
//! filters, `btusb_reset` (a USB device reset is the caller's), the DMI
//! reset-resume table. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "btusb";

#[cfg(test)]
extern crate std;

pub mod bind;
pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod reasm;
pub mod setup;
pub mod transport;

#[cfg(kani)]
mod proofs;

use hw::{Barrier, Diag, DmaBuffer, Segment, Sleep, log};
use usb::wire::ch9::SetupPacket;
use usb::{Configuration, Device, HostController};

pub use bind::{AirMode, Ep, Layout, isoc_alt};
pub use ctrl::{Config, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use quirks::{Binding, BtUsbFlags, Decline, DeviceIds, InterfaceIds, Params, Setup};
pub use reasm::{Fed, Reassembler};
pub use transport::{BtUsb, State};

/// `QCA_GET_TARGET_VERSION`.
pub const QCA_GET_TARGET_VERSION: u8 = 0x09;
/// `sizeof(struct qca_version)`.
pub const QCA_VERSION_SIZE: usize = 20;

/// `btusb_probe` for a configured device (it reads the device: D8.7
/// `identify`): pick the interface and its
/// flags, run the `ATH3012` ROM check (a `QCA_GET_TARGET_VERSION` vendor
/// request into `scratch`, at least 20 bytes), derive the [`Binding`] and
/// read the endpoint [`Layout`]. Bulk Serialization Mode is detected and
/// logged; the legacy protocol is used.
pub async fn identify<
    HC: HostController,
    H: Sleep + Barrier + Diag,
    D: DmaBuffer,
    const I: usize,
    const E: usize,
    const R: usize,
>(
    host: &mut HC,
    hal: &H,
    cfg: &Config,
    dev: &Device,
    config: &Configuration<I, E, R>,
    scratch: &mut D,
) -> Result<(Layout, Binding)> {
    let (intf, flags) =
        bind::find_interface(config, &dev.descriptor).map_err(Unsupported::Declined)?;
    let ids = DeviceIds::from_descriptor(&dev.descriptor);
    if flags.contains(BtUsbFlags::ATH3012) && ids.bcd_device <= 0x0001 {
        if scratch.len() < QCA_VERSION_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: QCA_VERSION_SIZE,
                have: scratch.len(),
            }
            .into());
        }
        let setup = SetupPacket::new(0xc0, QCA_GET_TARGET_VERSION, 0, 0, QCA_VERSION_SIZE as u16);
        let seg = Segment::new(scratch.bus_addr(), QCA_VERSION_SIZE as u32);
        let rom = match host
            .control(hal, dev.handle, setup, Some(seg), cfg.timeouts.vendor)
            .await
        {
            Ok(n) if n as usize >= 4 => {
                scratch.sync_for_cpu(0, 4);
                Some(scratch.read_u32_le(0))
            }
            Ok(_) => None,
            Err(e) => {
                let e = error::transfer(Wait::VendorRequest, e);
                if e == Error::Gone {
                    return Err(e);
                }
                None
            }
        };
        if !quirks::ath3012_binds(ids.bcd_device, rom) {
            return Err(Unsupported::Ath3012Firmware.into());
        }
    }
    let binding = quirks::binding(flags, &ids, &cfg.params);
    let layout = bind::layout(config, intf.number, &binding).ok_or(Unsupported::Endpoints)?;
    if layout.h4_alt {
        log!(
            hal,
            Info,
            "interface {} offers Bulk Serialization Mode; using the legacy protocol",
            intf.number
        );
    }
    log!(
        hal,
        Info,
        "{:04x}:{:04x} interface {} flags {:?}",
        ids.vendor,
        ids.product,
        intf.number,
        flags
    );
    Ok((layout, binding))
}

impl<HC: HostController, D: DmaBuffer> BtUsb<HC, D> {
    /// `__set_isoc_interface`: select altsetting `alt` of the SCO
    /// interface (reconfiguring the host's endpoints through
    /// `usb::enumerate::set_interface`). `current_alts` is the
    /// caller's per-interface altsetting record. Choose `alt` with
    /// [`isoc_alt`].
    pub async fn select_isoc_alt<H: Sleep + Barrier + Diag, const I: usize, const E: usize>(
        &mut self,
        hal: &H,
        usb_cfg: &usb::Config,
        config: &Configuration<I, E>,
        current_alts: &mut [u8; 32],
        alt: u8,
    ) -> Result<()> {
        let n = self.layout().isoc_ifnum.ok_or(Unsupported::Isoc)?;
        if alt >= 8 || self.layout().isoc_alts & (1 << alt) == 0 {
            return Err(Invalid::Altsetting(alt).into());
        }
        let dev = *self.device();
        usb::enumerate::set_interface(
            self.host_mut(),
            hal,
            usb_cfg,
            &dev,
            config,
            current_alts,
            n,
            alt,
        )
        .await
        .map_err(|e| match e {
            usb::Error::Device(usb::Fault::Transfer { error, .. }) => {
                error::transfer(Wait::SetInterface, error)
            }
            usb::Error::Gone => Error::Gone,
            _ => Error::Invalid(Invalid::Altsetting(alt)),
        })
    }
}
