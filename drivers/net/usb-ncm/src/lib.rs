//! # halos-usb-ncm
//!
//! A pure, `no_std`, allocation-free reimplementation of the Linux CDC-NCM
//! host driver (`drivers/net/usb/cdc_ncm.c`, with the parts of
//! `cdc_ether.c`, `usbnet.c` and `drivers/usb/core/message.c` it uses)
//! over the USB core in [`usb`].
//!
//! NCM moves Ethernet frames in NCM Transfer Blocks: one bulk transfer
//! carries a header (NTH), a datagram pointer table (NDP) and many
//! frames. The driver negotiates the block format and sizes with the
//! function, packs outgoing frames into NTBs and finds incoming frames
//! inside received NTBs.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | NTH16/NTH32, NDP16/NDP32 and their entries, the NTB parameter structure, CDC functional descriptors and `cdc_parse_cdc_header`, class requests, notifications, the MAC string. Pure, usable alone. |
//! | [`negotiate`] | The arithmetic of `cdc_ncm_init`/`cdc_ncm_setup`: rx/tx size clamps, the pad byte, `min_tx_pkt`, `cdc_ncm_fix_modulus`, datagram size; [`Limits`] with Linux's constants. |
//! | [`quirks`] | `cdc_devs[]` and the `driver_info` / `CDC_NCM_FLAG_*` flag sets. |
//! | [`ncm`] | [`Binding::detect`] (descriptors, from `Configuration::raw`), [`Ncm::bind`] (Linux's request sequence), MTU and packet filter, and the data-path calls that queue transfers. |
//! | [`tx`] | [`TxAggregator`]: `cdc_ncm_fill_tx_frame` into a caller-owned buffer. |
//! | [`rx`] | [`RxParser`]: `cdc_ncm_rx_fixup` yielding `(offset, len)` of each datagram. |
//! | [`status`] | [`LinkState`]: `cdc_ncm_status` (carrier, speed). |
//! | [`ctrl`] | [`Config`] with [`Timeouts::LINUX`], the limits, the table's flags, and [`Params`]: what those flags select, resolved at bind. |
//! | [`error`] | [`Error`]: `hw::Error` with this crate's vocabulary ([`Wait`], [`Invalid`], [`Unsupported`], [`Fault`], [`Bind`]). |
//!
//! ## Who owns what
//!
//! The caller owns every value and hands it in by reference.
//!
//! * The host controller (`HC: usb::HostController`) and the
//!   enumerated [`usb::Device`], as for every class driver.
//! * The [`Ncm`] (plain `Copy` data: interfaces, endpoints, MAC, the
//!   negotiated sizes). Only the control path changes it.
//! * One [`TxAggregator`] for the transmit side and several NTB buffers
//!   of `tx_max` bytes (DMA memory): one fills while the others are on the
//!   bus. Frames are copied in, as Linux copies skbs into the NTB.
//! * One [`RxParser`] for the receive side and several receive buffers of
//!   `rx_max` bytes. Datagrams are reported as offsets into the buffer;
//!   nothing is copied.
//! * One [`LinkState`] and a notification buffer of the interrupt
//!   endpoint's max packet size.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. The tx aggregator, the rx
//! parser and the link state are independent values: transmit, receive
//! and notification handling may run on different CPUs as long as each
//! value has one owner and the host is reachable from each (the
//! submission calls take `&mut HC`). Linux's `ctx->mtx` serialises the tx
//! path against its timer; here the caller's tx owner runs both.
//!
//! The function has no interrupt registers of its own (its interrupts are
//! the host controller's completions), so there is no `IrqHandle`: the
//! notification endpoint is read by [`Ncm::submit_status`] and decoded by
//! [`LinkState::receive`].
//!
//! ## Waiting
//!
//! The data path ([`TxAggregator::push`]/[`finish`](TxAggregator::finish),
//! [`RxParser::receive`], [`LinkState::receive`], [`Ncm::transmit`],
//! [`Ncm::submit_rx`], [`Ncm::submit_status`]) is synchronous and never
//! waits. The control path ([`Ncm::bind`], [`Ncm::update_rxtx_max`],
//! [`Ncm::change_mtu`], [`Ncm::set_packet_filter`], [`Ncm::clear_halt`], [`Ncm::recover`],
//! [`Ncm::stop`], [`Ncm::unbind`]) is `async`; its only `Pending` comes
//! from [`Sleep::sleep`](hw::Sleep::sleep), and every bound and delay is
//! a field of [`Timeouts`] with Linux's value. Linux's 400 µs tx
//! coalescing timer is the caller's: [`Timeouts::tx_timer`] holds the
//! interval and [`TxAggregator::timer_rearms`] its re-arm rule.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Config::for_usb`] (the `cdc_devs[]` lookup), [`Binding::detect`] (descriptors only; touches nothing) | `usbnet_probe` → `cdc_ncm_bind` → `cdc_parse_cdc_header` |
//! | handoff | — (the function has no firmware state to take over) | — |
//! | reset | inside [`Ncm::bind`]: SET_INTERFACE(data, 1) then (data, 0) | `cdc_ncm_bind_common`: "Toggle the altsetting to force a reset" |
//! | configure | [`Ncm::bind`] (GET_NTB_PARAMETERS, CRC mode, NTB format, data altsetting 1, MAC, NTB input size, max datagram size); [`Ncm::update_rxtx_max`], [`Ncm::change_mtu`], [`Ncm::set_packet_filter`] | `cdc_ncm_init`, `cdc_ncm_setup`, `cdc_ncm_update_rxtx_max`, `cdc_ncm_change_mtu`, `cdc_ncm_update_filter` |
//! | start | [`Ncm::submit_status`], [`Ncm::submit_rx`], [`Ncm::transmit`] with [`TxAggregator`]/[`RxParser`]/[`LinkState`] | `usbnet_open`, `usbnet_start_xmit` → `cdc_ncm_tx_fixup`, `rx_complete` → `cdc_ncm_rx_fixup`, `intr_complete` → `cdc_ncm_status` |
//! | stop | [`Ncm::stop`] (cancel), [`TxAggregator::reset`], [`Ncm::unbind`] (data altsetting 0) | `usbnet_stop`, `cdc_ncm_unbind`, `usb_driver_release_interface` |
//! | recover | [`After::from_status`] → [`Ncm::recover`]: [`Ncm::clear_halt`] (stall), [`Timeouts::throttle`] + [`Ncm::reset_endpoint`] (bus error), [`Ncm::reset_endpoint`] (babble), per `usb`'s halt-on-error rule | `EVENT_RX_HALT`/`EVENT_TX_HALT` → `usb_clear_halt`; "rx throttle" (`THROTTLE_JIFFIES`); the HCD's own endpoint reset |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! after usb::enumerate::configure(.., &mut dev, &mut scratch) -> config:
//!   cfg     = Config::for_usb(vid, pid, &intf)?            // cdc_devs[]
//!   binding = Binding::detect(&cfg, &config)?                 // config.raw(): no scratch kept
//!   ncm     = Ncm::bind(&mut host, hal, &cfg, &mut dev, &config, &binding, &mut alts, &mut scratch).await?
//!   ncm.set_packet_filter(.., Ncm::packet_filter(false, false)).await?
//!   tx = ncm.tx_aggregator(&cfg)?; rx = ncm.rx_parser(&cfg); link = ncm.link_state();
//!   ncm.submit_status(.., notify_buf, T_STATUS); for b in rx_bufs { ncm.submit_rx(.., b, T_RX) }
//!
//! transmit (one owner):
//!   match tx.push(&mut ntb_buf[i], frame) {
//!     Queued { ready: false } => arm the Timeouts::tx_timer if not armed,
//!     Queued { ready: true } | timer fired => if let Some(ntb) = tx.finish(&mut ntb_buf[i]) {
//!         ncm.transmit(.., &ntb, i)?; i = next free buffer }
//!     Full => finish + transmit as above, then push the frame again,
//!     Dropped => count tx_dropped,
//!   }
//!
//! completions (host.poll(hal), then take_completion until None; on
//! Polled::Backpressure the host stopped reading events until its queue
//! drains: take every endpoint's completions and poll again):
//!   bulk IN:   for d in rx.receive(hal, &rx_buf, c.transferred)? { deliver rx_buf[d.offset..][..d.len] }
//!              then a = After::from_status(&c.status): Stop => stop; else ncm.recover(.., ep, a).await?; resubmit
//!   int IN:    if let Some(ev) = link.receive(hal, &notify_buf, c.transferred) { carrier / speed }
//!   bulk OUT:  the NTB buffer is free again
//! ```
//!
//! ## Not implemented
//!
//! MBIM (`cdc_mbim.c`) and the Huawei front-end (which would set
//! `NDP_TO_END`; the flag itself is implemented), CRC-appended
//! datagrams, the 8-byte SET_NTB_INPUT_SIZE form, multicast filter lists,
//! suspend/resume. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "usb-ncm";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod ncm;
pub mod negotiate;
pub mod quirks;
pub mod rx;
pub mod status;
pub mod tx;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Params, Timeouts};
pub use error::{Bind, DISCONNECTED, Error, ErrorExt, Fault, Invalid, Result, Unsupported, Wait};
pub use ncm::{After, Binding, Ncm};
pub use negotiate::{Limits, TxAlignment};
pub use quirks::{DriverInfo, FilterPolicy, InfoFlags, NcmFlags};
pub use rx::{Datagram, Datagrams, RxError, RxParser, RxStats};
pub use status::{LinkEvent, LinkState};
pub use tx::{Ntb, Push, TxAggregator, TxParams, TxStats};
pub use wire::NtbFormat;
