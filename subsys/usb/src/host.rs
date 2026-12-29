//! The host-controller boundary: what the USB core needs from an HCD
//! (Linux `struct hc_driver` plus the URB primitives), as a trait the
//! controller driver implements. `xhci::hcd::XhciHost` (in `halos-xhci`,
//! feature `usb`) implements it over an xHCI controller; a UHCI/EHCI/OHCI
//! port would implement it the same way.
//!
//! The split follows Linux: the core owns addresses, descriptors, hubs
//! and policy; the HCD owns slots/queue heads, rings and the wire. The
//! core never sees DMA memory contents: it hands the HCD a
//! [`Segment`] for every data stage and reads the
//! results through the caller's [`DmaBuffer`](hw::DmaBuffer).

use core::time::Duration;
use hw::Hal;

use hw::{Barrier, Segment, Timeout};

mod offload;
pub use offload::{IsochOffload, IsochRing};

use crate::error::Wait;
use crate::wire::ch9::{EndpointDescriptor, SetupPacket, Speed, SsEndpointCompanion};
use crate::wire::hub::{PortChange, PortStatus};

/// The HCD's handle for an addressed device (an xHCI Slot ID; a UHCI
/// address). `0` is never a valid handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DeviceHandle(pub u8);

/// Where a new device sits in the topology, what Linux keeps in
/// `udev->route`, `udev->parent`, `udev->tt`/`ttport` and the HCD turns
/// into a Slot Context (`xhci_setup_addressable_virt_dev`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Topology {
    /// Root hub port, 1-based.
    pub root_port: u8,
    /// Route string: 4 bits per tier below the root hub (USB 3.2 8.9).
    pub route_string: u32,
    /// Depth: 0 for a device on a root port (`udev->level - 1`).
    pub depth: u8,
    /// The parent hub's handle when it is an external hub.
    pub parent: Option<DeviceHandle>,
    /// Parent hub's port, 1-based.
    pub parent_port: u8,
    /// Transaction translator for a LS/FS device behind a HS hub:
    /// `(hub handle, hub port, multi-TT)` (Linux `udev->tt`, `ttport`).
    pub tt: Option<(DeviceHandle, u8, bool)>,
}

impl Topology {
    /// Five external hubs can intervene before the device tier.
    /// linux: MAX_TOPO_LEVEL minus the device itself, USB 3.2 `8.9`.
    pub const MAX_DEPTH: u8 = 5;

    /// Validate a complete twenty-bit USB route, immediate parent and TT
    /// references before exposing it to the controller.
    #[must_use]
    pub const fn valid(self) -> bool {
        if self.root_port == 0 || self.depth > Self::MAX_DEPTH {
            return false;
        }
        if self.depth == 0 {
            return self.route_string == 0
                && self.parent.is_none()
                && self.parent_port == 0
                && self.tt.is_none();
        }
        if matches!(self.parent, None | Some(DeviceHandle(0)))
            || self.parent_port == 0
            || self.parent_port > 31
            || matches!(self.tt, Some((DeviceHandle(0), _, _) | (_, 0 | 32.., _)))
        {
            return false;
        }
        let mut route = self.route_string;
        let mut left = self.depth;
        while left > 1 {
            if route.trailing_zeros() >= 4 {
                return false;
            }
            route >>= 4;
            left -= 1;
        }
        let last = if self.parent_port > 15 {
            15
        } else {
            self.parent_port
        };
        route == last as u32
    }
    /// Route and transaction translator for an external hub's child.
    /// `translator` is the hub's TT mode (single or multi) if high-speed.
    /// An intervening full-speed hub inherits its upstream translator.
    #[must_use]
    pub const fn child(
        self,
        hub: DeviceHandle,
        port: u8,
        speed: Speed,
        translator: Option<bool>,
    ) -> Self {
        let tt = match (speed, self.tt, translator) {
            (Speed::Full | Speed::Low, Some(upstream), _) => Some(upstream),
            (Speed::Full | Speed::Low, None, Some(multi)) => Some((hub, port, multi)),
            _ => None,
        };
        Self {
            root_port: self.root_port,
            route_string: self.child_route(port),
            depth: self.depth.saturating_add(1),
            parent: Some(hub),
            parent_port: port,
            tt,
        }
    }

    /// A device directly on root port `port`.
    #[must_use]
    pub const fn root(port: u8) -> Self {
        Self {
            root_port: port,
            route_string: 0,
            depth: 0,
            parent: None,
            parent_port: 0,
            tt: None,
        }
    }
    /// The route string for a device on `port` of a hub at `self`
    /// Return the original route at the last tier. Such a child fails
    /// [`Self::valid`] and must never be enabled.
    /// (Linux `usb_alloc_dev`: `route |= min(port1, 15) << (depth * 4)`;
    /// a hub at depth `d` places its ports in nibble `d`).
    #[must_use]
    pub const fn child_route(&self, port: u8) -> u32 {
        let p = if port > 15 { 15 } else { port } as u32;
        if self.depth < Self::MAX_DEPTH {
            self.route_string | (p << (self.depth * 4))
        } else {
            self.route_string
        }
    }
}

/// Check a control request before publishing its TRBs. The data stage
/// spans exactly `wLength` bytes. A larger scratch segment is fine,
/// a missing or wrapping range cannot describe that DMA operation.
#[must_use]
pub const fn control_fits(setup: SetupPacket, data: Option<Segment>) -> bool {
    let len = setup.length as u32;
    if len == 0 {
        return true;
    }
    match data {
        Some(s) => len <= s.len && s.addr.0.checked_add((len - 1) as u64).is_some(),
        None => false,
    }
}

/// How a transfer ended badly: the URB status vocabulary. Linux keeps it
/// in `urb->status` as an errno; each variant names the Linux codes it
/// stands for, for cross-reference only.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferError {
    /// The endpoint stalled (Linux `-EPIPE`). The endpoint is halted: see
    /// [the halt rule](HostController#halted-endpoints).
    Stall,
    /// CRC, bit stuffing or a missing handshake on the wire after the
    /// hardware's retries (`-EPROTO`, `-EILSEQ`, `-ETIME`). Halts the
    /// endpoint like a stall.
    TransactionError,
    /// The device sent more than asked (`-EOVERFLOW`). Halts the endpoint
    /// like a stall.
    Babble,
    /// The caller's bound elapsed (`-ETIMEDOUT`); the transfer may still
    /// be in flight and must be cancelled by the caller.
    Timeout(Timeout),
    /// Cancelled by the caller (`-ECONNRESET`, `-ENOENT`).
    Cancelled,
    /// The device is gone (`-ENODEV`, `-ESHUTDOWN`).
    Disconnected,
    /// The host controller is gone (its registers read all ones).
    ControllerGone,
    /// The HCD has no room (ring full). Retry after taking completions.
    Busy,
    /// A host-specific failure the core cannot interpret: the HCD's own
    /// code (an xHCI completion code).
    Host(u8),
    /// The HCD does not implement the operation (streams, isochronous
    /// transfers or per-transfer cancel on a host without them).
    Unsupported,
}

impl core::fmt::Display for TransferError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Stall => f.write_str("endpoint stalled"),
            Self::TransactionError => f.write_str("transaction error"),
            Self::Babble => f.write_str("babble"),
            Self::Timeout(t) => write!(f, "transfer {t}"),
            Self::Cancelled => f.write_str("cancelled"),
            Self::Disconnected => f.write_str("device disconnected"),
            Self::ControllerGone => f.write_str("host controller gone"),
            Self::Busy => f.write_str("host queue full"),
            Self::Host(c) => write!(f, "host completion code {c}"),
            Self::Unsupported => f.write_str("not supported by this host"),
        }
    }
}

impl TransferError {
    /// Does this status leave a bulk or interrupt endpoint halted on the
    /// host (Stall, TransactionError, Babble)? See
    /// [the halt rule](HostController#halted-endpoints).
    #[inline]
    #[must_use]
    pub const fn halts(&self) -> bool {
        matches!(self, Self::Stall | Self::TransactionError | Self::Babble)
    }

    /// The shared [`hw::Kind`] of this status, as [`TransferError::during`]
    /// classifies it: `Gone` for a dead controller, `Timeout`, and
    /// `Device` for everything else (a departed device included).
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> hw::Kind {
        match self {
            Self::ControllerGone => hw::Kind::Gone,
            Self::Timeout(_) => hw::Kind::Timeout,
            _ => hw::Kind::Device,
        }
    }
}

hw::flags! {
    /// Per-transfer flags, bit-compatible with Linux `urb->transfer_flags`.
    pub struct TransferFlags(u32) {
        /// On a bulk or interrupt OUT transfer whose length is a non-zero
        /// multiple of the endpoint's max packet size, end it with a
        /// zero-length packet so the device sees where it ends. Ignored
        /// on IN endpoints, as in Linux.
        ZERO_PACKET = 6, "URB_ZERO_PACKET";
    }
}

/// What [`HostController::poll`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Polled {
    /// Nothing new.
    Idle,
    /// Events arrived and were routed (completions queued, port changes
    /// recorded).
    Progress,
    /// The host's completion queue is full and events remain unread on
    /// the controller. Nothing was lost: take completions
    /// ([`take_completion`](HostController::take_completion),
    /// [`take_any_completion`](HostController::take_any_completion)),
    /// then poll again.
    Backpressure,
}

impl Polled {
    /// Did anything arrive?
    #[inline]
    #[must_use]
    pub const fn any(self) -> bool {
        !matches!(self, Self::Idle)
    }
}

/// When an isochronous packet runs (Linux `URB_ISO_ASAP` versus
/// `urb->start_frame`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum IsochStart {
    /// One service interval after the endpoint's last queued packet, or
    /// the earliest the host can schedule when none is queued.
    Asap,
    /// In this 1 ms frame, modulo the host's frame counter wrap (2048 on
    /// xHCI: `MFINDEX >> 3`).
    Frame(u16),
}

/// What the core wants a hub-port operation to do, in ch11 terms. The
/// root hub implementation maps these onto its registers
/// (`xhci_hub_control`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PortOp {
    /// SET_FEATURE(selector).
    Set(u16),
    /// CLEAR_FEATURE(selector).
    Clear(u16),
    /// SET_FEATURE(PORT_LINK_STATE) with a `USB_SS_PORT_LS_*` value.
    LinkState(u16),
}

/// A bulk or interrupt transfer request (an URB without the completion
/// callback).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Transfer {
    /// Endpoint address (number | direction bit).
    pub endpoint: u8,
    /// Payload.
    pub data: Segment,
    /// Caller's cookie, returned in the completion. Tokens of transfers in
    /// flight on one endpoint should differ: per-transfer cancel and
    /// [`transfer_msg`] match on them.
    pub token: u32,
    /// `URB_*` flags.
    pub flags: TransferFlags,
}

impl Transfer {
    /// A transfer of `data` on `endpoint` with no flags.
    #[inline]
    #[must_use]
    pub const fn new(endpoint: u8, data: Segment, token: u32) -> Self {
        Self {
            endpoint,
            data,
            token,
            flags: TransferFlags::NONE,
        }
    }
    /// The same transfer with `flags`.
    #[inline]
    #[must_use]
    pub const fn with_flags(self, flags: TransferFlags) -> Self {
        Self { flags, ..self }
    }
    /// Does this transfer need a trailing zero-length packet on an
    /// endpoint of `max_packet` (Linux `xhci_queue_bulk_tx`'s
    /// `need_zero_pkt`: `URB_ZERO_PACKET`, OUT, a non-zero length that is
    /// a multiple of the max packet size)?
    #[inline]
    #[must_use]
    pub const fn needs_zero_packet(&self, max_packet: u16) -> bool {
        self.flags.contains(TransferFlags::ZERO_PACKET)
            && self.endpoint & 0x80 == 0
            && self.data.len != 0
            && max_packet != 0
            && self.data.len.is_multiple_of(max_packet as u32)
    }
}

/// A finished transfer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// Device.
    pub device: DeviceHandle,
    /// Endpoint address.
    pub endpoint: u8,
    /// The request's token.
    pub token: u32,
    /// Bytes moved (`urb->actual_length`).
    pub transferred: u32,
    /// `Ok` for success and short packets; the error otherwise.
    pub status: Result<(), TransferError>,
}

/// One endpoint to configure on the host, with what the Endpoint Context
/// needs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EndpointInfo {
    /// The (fixed-up) descriptor.
    pub desc: EndpointDescriptor,
    /// SuperSpeed companion, if any.
    pub companion: Option<SsEndpointCompanion>,
}

/// What `update_hub_device` tells the HCD about a hub device
/// (`xhci_update_hub_device`: Hub, Number of Ports, TT Think Time, MTT).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HubInfo {
    /// `bNbrPorts`.
    pub num_ports: u8,
    /// Multi-TT.
    pub multi_tt: bool,
    /// TT think time in nanoseconds (0 for USB 3 hubs).
    pub tt_think_time_ns: u16,
}

/// The host controller as the USB core sees it.
///
/// Control-path methods are `async` and bounded by the `timeout` they are
/// given; the only `Pending` they produce comes from
/// [`Sleep::sleep`](hw::Sleep::sleep), and they take
/// `H: Hal` (they wait, publish memory to the
/// controller and report). The data path ([`submit`](Self::submit),
/// [`poll`](Self::poll), [`take_completion`](Self::take_completion)) is
/// synchronous, never waits and takes only a [`Barrier`].
///
/// `&mut HC` is a `HostController` too, so a class driver can hold a
/// borrow of the caller's host instead of owning it.
///
/// # Completions are never dropped
///
/// The HCD keeps completions until they are taken. When its queue is full
/// it stops reading the controller's events and [`poll`](Self::poll)
/// reports [`Polled::Backpressure`]; the caller takes completions and polls
/// again. A transfer's completion is reported exactly once, unless the
/// transfer is cancelled ([`cancel`](Self::cancel),
/// [`cancel_transfer`](Self::cancel_transfer)) first.
///
/// # Halted endpoints
///
/// Linux's rule (`usb_clear_halt`, `xhci_endpoint_reset`), which every
/// implementation follows:
///
/// * A bulk or interrupt transfer that completes with
///   [`Stall`](TransferError::Stall),
///   [`TransactionError`](TransferError::TransactionError) or
///   [`Babble`](TransferError::Babble) ([`TransferError::halts`]) leaves
///   its endpoint **halted on the host**. Transfers queued behind it stay
///   queued but do not run, and [`submit`](Self::submit) on the endpoint
///   says `Stall` until the halt is cleared.
/// * The **owner of the endpoint** (the class driver) clears it: after a
///   `Stall`, with `enumerate::clear_halt` (CLEAR_FEATURE(ENDPOINT_HALT)
///   to the device, then [`reset_endpoint`](Self::reset_endpoint)); after
///   a `TransactionError` or `Babble`, the device has not halted, so
///   [`reset_endpoint`](Self::reset_endpoint) alone. Either way the queued
///   transfers then resume. Cancelling them first is the caller's choice.
/// * Endpoint 0 is recovered by the HCD before [`control`](Self::control)
///   returns its error: a control transfer never leaves EP0 halted.
/// * Isochronous endpoints never halt: an error is that packet's status.
pub trait HostController {
    /// Root hub ports (USB 2 and USB 3 ports together, 1-based ids).
    fn root_ports(&self) -> u8;
    /// Is root port `port` a USB 3 (SuperSpeed) port?
    fn root_port_is_usb3(&self, port: u8) -> bool;
    /// The root port's status and change words in ch11 terms
    /// (`xhci_get_port_status`). `None` when the controller is gone.
    fn root_port_status(&self, port: u8) -> Option<(PortStatus, PortChange)>;
    /// A SET/CLEAR_FEATURE on a root port (`xhci_hub_control`).
    fn root_port_op(&mut self, port: u8, op: PortOp) -> Result<(), TransferError>;

    /// Allocate the HCD's representation of a device at `topology` running
    /// at `speed`: xHCI Enable Slot and the slot/EP0 contexts for it (Linux
    /// `usb_alloc_dev` -> `xhci_alloc_dev`). The device is not addressed.
    fn enable_device<H: Hal>(
        &mut self,
        hal: &H,
        topology: Topology,
        speed: Speed,
        timeout: Duration,
    ) -> impl Future<Output = Result<DeviceHandle, TransferError>>;

    /// Put the device in the Default state without assigning an address:
    /// xHCI Address Device with BSR (`hub_enable_device` -> `xhci_enable_device`,
    /// the "new scheme"). A no-op on HCDs without the concept.
    fn address_device_bsr<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Give the device its address (xHCI Address Device without BSR; other
    /// HCDs send SET_ADDRESS). Returns the address assigned.
    fn address_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<u8, TransferError>>;

    /// Endpoint 0's max packet size changed (`xhci_check_ep0_maxpacket`).
    fn set_ep0_max_packet<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        max_packet: u16,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// A control transfer on endpoint 0; `data` is the data stage buffer
    /// when `setup.length != 0`. Returns the bytes moved in the data
    /// stage (`usb_control_msg`). Check [`control_fits`] before issuing
    /// a transaction. EP0 is never left halted.
    fn control<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        setup: SetupPacket,
        data: Option<Segment>,
        timeout: Duration,
    ) -> impl Future<Output = Result<u32, TransferError>>;

    /// Configure the device's non-control endpoints to exactly `endpoints`
    /// (xHCI Configure Endpoint; `usb_hcd_alloc_bandwidth` with the add
    /// and drop lists). An empty list deconfigures.
    fn configure_endpoints<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[EndpointInfo],
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Tell the HCD this device is a hub (`update_hub_device`).
    fn update_hub_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        info: HubInfo,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// The device was reset on its port; return the HCD's state for it to
    /// Default (xHCI Reset Device, `xhci_discover_or_reset_device`).
    fn reset_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Release the device (xHCI Disable Slot, `xhci_free_dev`).
    fn disable_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Host-side half of clearing a halt on `endpoint` (xHCI Reset
    /// Endpoint + Set TR Dequeue Pointer, `xhci_endpoint_reset`): the
    /// endpoint leaves the halted state and its queued transfers resume.
    /// After a stall the caller sends CLEAR_FEATURE(ENDPOINT_HALT) first
    /// (`enumerate::clear_halt` does both). Does nothing on an endpoint
    /// that is not halted.
    fn reset_endpoint<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Queue a bulk or interrupt transfer (`usb_submit_urb`); fenced and
    /// rung by the HCD. `Busy` when the endpoint's ring is full, `Stall`
    /// while the endpoint is halted.
    fn submit<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
    ) -> Result<(), TransferError>;

    /// Service the controller: route its pending events into the
    /// completion queue and the port-change set. Never drops a completion:
    /// with the queue full it stops and says
    /// [`Polled::Backpressure`].
    fn poll<B: Barrier>(&mut self, hal: &B) -> Polled;

    /// The oldest completion for `(dev, endpoint)`, if one is queued.
    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion>;

    /// Any completion, oldest first.
    fn take_any_completion(&mut self) -> Option<Completion>;

    /// Cancel every transfer queued on `endpoint` (`usb_kill_urb` on each);
    /// their completions are dropped, not reported.
    fn cancel<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Cancel the one transfer with `token` on `endpoint` (Linux
    /// `usb_unlink_urb` on one URB); the endpoint's other transfers keep
    /// running in order. `Ok(true)`: it was in flight and is gone, no
    /// completion will be reported. `Ok(false)`: it was not in flight
    /// (already completed: its completion is queued or taken, as when
    /// Linux's unlink loses the race). The default says
    /// [`TransferError::Unsupported`].
    fn cancel_transfer<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        token: u32,
        timeout: Duration,
    ) -> impl Future<Output = Result<bool, TransferError>> {
        let _ = (hal, dev, endpoint, token, timeout);
        async { Err(TransferError::Unsupported) }
    }

    /// Take and clear the set of root ports that reported a status change
    /// since the last call (bit `n` = port `n`, 1-based).
    fn take_port_changes(&mut self) -> u64;

    /// Give the bulk `endpoints` (configured, SuperSpeed, with a companion
    /// whose `MaxStreams` is non-zero) up to `streams` stream IDs each
    /// (Linux `usb_alloc_streams` -> `xhci_alloc_streams`). Returns how
    /// many were allocated: stream IDs `1..=n` are usable (stream 0 is the
    /// host's). Every endpoint gets the same count, the smallest that the
    /// request, the companions and the host allow. The default says
    /// [`TransferError::Unsupported`].
    fn alloc_streams<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        streams: u16,
        timeout: Duration,
    ) -> impl Future<Output = Result<u16, TransferError>> {
        let _ = (hal, dev, endpoints, streams, timeout);
        async { Err(TransferError::Unsupported) }
    }

    /// Return `endpoints` to plain (stream-less) operation
    /// (`usb_free_streams` -> `xhci_free_streams`). Transfers queued on
    /// them must have been cancelled first.
    fn free_streams<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        let _ = (hal, dev, endpoints, timeout);
        async { Err(TransferError::Unsupported) }
    }

    /// [`submit`](Self::submit) on stream `stream` (`1..=n` from
    /// [`alloc_streams`](Self::alloc_streams); Linux `urb->stream_id`).
    /// Transfers on different streams of one endpoint complete in the
    /// order the device serves them; the completion carries the token.
    /// [`cancel`](Self::cancel) on the endpoint cancels every stream.
    fn submit_stream<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        stream: u16,
    ) -> Result<(), TransferError> {
        let _ = (hal, dev, xfer, stream);
        Err(TransferError::Unsupported)
    }

    /// Queue one isochronous packet on a configured isochronous endpoint:
    /// one service interval's worth, an entry of Linux's
    /// `urb->iso_frame_desc[]` and one xHCI Isoch TD. Each packet
    /// completes on its own; a lost or short packet is a completion with
    /// fewer bytes (or a transfer error) and never halts the endpoint.
    fn submit_isoch<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        start: IsochStart,
    ) -> Result<(), TransferError> {
        let _ = (hal, dev, xfer, start);
        Err(TransferError::Unsupported)
    }

    /// The current 1 ms frame number (`usb_get_current_frame_number`),
    /// wrapping at the host's modulus (2048 on xHCI); `None` when the
    /// host cannot say.
    fn frame_number(&self) -> Option<u16> {
        None
    }
}

/// A borrowed host is a host: a class driver can hold `&mut HC` for as
/// long as it is bound and leave the host with its owner.
impl<HC: HostController + ?Sized> HostController for &mut HC {
    #[inline]
    fn root_ports(&self) -> u8 {
        (**self).root_ports()
    }
    #[inline]
    fn root_port_is_usb3(&self, port: u8) -> bool {
        (**self).root_port_is_usb3(port)
    }
    #[inline]
    fn root_port_status(&self, port: u8) -> Option<(PortStatus, PortChange)> {
        (**self).root_port_status(port)
    }
    #[inline]
    fn root_port_op(&mut self, port: u8, op: PortOp) -> Result<(), TransferError> {
        (**self).root_port_op(port, op)
    }
    #[inline]
    fn enable_device<H: Hal>(
        &mut self,
        hal: &H,
        topology: Topology,
        speed: Speed,
        timeout: Duration,
    ) -> impl Future<Output = Result<DeviceHandle, TransferError>> {
        (**self).enable_device(hal, topology, speed, timeout)
    }
    #[inline]
    fn address_device_bsr<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).address_device_bsr(hal, dev, timeout)
    }
    #[inline]
    fn address_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<u8, TransferError>> {
        (**self).address_device(hal, dev, timeout)
    }
    #[inline]
    fn set_ep0_max_packet<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        max_packet: u16,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).set_ep0_max_packet(hal, dev, max_packet, timeout)
    }
    #[inline]
    fn control<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        setup: SetupPacket,
        data: Option<Segment>,
        timeout: Duration,
    ) -> impl Future<Output = Result<u32, TransferError>> {
        (**self).control(hal, dev, setup, data, timeout)
    }
    #[inline]
    fn configure_endpoints<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[EndpointInfo],
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).configure_endpoints(hal, dev, endpoints, timeout)
    }
    #[inline]
    fn update_hub_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        info: HubInfo,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).update_hub_device(hal, dev, info, timeout)
    }
    #[inline]
    fn reset_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).reset_device(hal, dev, timeout)
    }
    #[inline]
    fn disable_device<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).disable_device(hal, dev, timeout)
    }
    #[inline]
    fn reset_endpoint<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).reset_endpoint(hal, dev, endpoint, timeout)
    }
    #[inline]
    fn submit<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
    ) -> Result<(), TransferError> {
        (**self).submit(hal, dev, xfer)
    }
    #[inline]
    fn poll<B: Barrier>(&mut self, hal: &B) -> Polled {
        (**self).poll(hal)
    }
    #[inline]
    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion> {
        (**self).take_completion(dev, endpoint)
    }
    #[inline]
    fn take_any_completion(&mut self) -> Option<Completion> {
        (**self).take_any_completion()
    }
    #[inline]
    fn cancel<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).cancel(hal, dev, endpoint, timeout)
    }
    #[inline]
    fn cancel_transfer<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        token: u32,
        timeout: Duration,
    ) -> impl Future<Output = Result<bool, TransferError>> {
        (**self).cancel_transfer(hal, dev, endpoint, token, timeout)
    }
    #[inline]
    fn take_port_changes(&mut self) -> u64 {
        (**self).take_port_changes()
    }
    #[inline]
    fn alloc_streams<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        streams: u16,
        timeout: Duration,
    ) -> impl Future<Output = Result<u16, TransferError>> {
        (**self).alloc_streams(hal, dev, endpoints, streams, timeout)
    }
    #[inline]
    fn free_streams<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoints: &[u8],
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>> {
        (**self).free_streams(hal, dev, endpoints, timeout)
    }
    #[inline]
    fn submit_stream<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        stream: u16,
    ) -> Result<(), TransferError> {
        (**self).submit_stream(hal, dev, xfer, stream)
    }
    #[inline]
    fn submit_isoch<B: Barrier>(
        &mut self,
        hal: &B,
        dev: DeviceHandle,
        xfer: Transfer,
        start: IsochStart,
    ) -> Result<(), TransferError> {
        (**self).submit_isoch(hal, dev, xfer, start)
    }
    #[inline]
    fn frame_number(&self) -> Option<u16> {
        (**self).frame_number()
    }
}

/// Linux `usb_bulk_msg` / `usb_interrupt_msg`: submit one transfer and
/// wait for its completion, polling the host every `poll` for at most
/// `timeout`. On timeout the transfer is cancelled before returning.
/// Completions of other transfers on the endpoint taken meanwhile are
/// discarded (Linux's caller owns the endpoint for the call).
pub async fn transfer_msg<HC: HostController, H: Hal>(
    host: &mut HC,
    hal: &H,
    dev: DeviceHandle,
    xfer: Transfer,
    timeout: Duration,
    poll: Duration,
) -> Result<u32, TransferError> {
    host.submit(hal, dev, xfer)?;
    let ep = xfer.endpoint;
    let token = xfer.token;
    let r = hw::wait::until(hal, Wait::Transfer, hw::Bound::new(timeout, poll), || {
        if let Some(c) = take_token(host, dev, ep, token) {
            return Some(c);
        }
        // A backpressured poll means other endpoints' completions fill the
        // queue; they are their owners' to take, and ours arrives once
        // they have.
        host.poll(hal);
        take_token(host, dev, ep, token)
    })
    .await;
    match r {
        Ok(c) => c.status.map(|()| c.transferred),
        Err(w) => {
            // linux: usb_start_wait_urb() kills the URB on timeout and turns
            // only the kill's -ENOENT into -ETIMEDOUT: a URB given back
            // because the host died (-ESHUTDOWN) or the device went away
            // reports that instead.
            let r = host.cancel(hal, dev, ep, timeout).await;
            if let Err(e @ (TransferError::ControllerGone | TransferError::Disconnected)) = r {
                return Err(e);
            }
            hw::ignore(hal, Wait::Cancel, r);
            Err(TransferError::Timeout(match w {
                hw::wait::Waited::TimedOut { timeout, .. } => timeout,
                hw::wait::Waited::Gone { .. } => Timeout::new(timeout),
            }))
        }
    }
}

/// The completion of `token` on `(dev, ep)`, discarding older ones on the
/// endpoint.
fn take_token<HC: HostController>(
    host: &mut HC,
    dev: DeviceHandle,
    ep: u8,
    token: u32,
) -> Option<Completion> {
    while let Some(c) = host.take_completion(dev, ep) {
        if c.token == token {
            return Some(c);
        }
    }
    None
}
