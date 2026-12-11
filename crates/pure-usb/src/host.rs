//! The host-controller boundary: what the USB core needs from an HCD
//! (Linux `struct hc_driver` plus the URB primitives), as a trait the
//! controller driver implements. `xhci::XhciHost` (feature `xhci`) implements it
//! over `pure-xhci`; a UHCI/EHCI/OHCI port would implement it the same way.
//!
//! The split follows Linux: the core owns addresses, descriptors, hubs
//! and policy; the HCD owns slots/queue heads, rings and the wire. The
//! core never sees DMA memory contents: it hands the HCD a
//! [`Segment`] for every data stage and reads the
//! results through the caller's [`DmaBuffer`](pure_hw::DmaBuffer).

use core::time::Duration;

use pure_hw::{Hal, Segment, Timeout};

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
    /// (Linux `usb_alloc_dev`: `route |= min(port1, 15) << (depth * 4)`;
    /// a hub at depth `d` places its ports in nibble `d`).
    #[must_use]
    pub const fn child_route(&self, port: u8) -> u32 {
        let p = if port > 15 { 15 } else { port } as u32;
        self.route_string | (p << (self.depth * 4))
    }
}

/// Why a transfer failed, in URB status terms (`include/linux/errno.h`
/// as `usb_submit_urb` and the HCDs use them).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferError {
    /// The endpoint stalled (`-EPIPE`).
    Stall,
    /// CRC/bitstuff/timeout on the wire, three times (`-EPROTO`, `-EILSEQ`,
    /// `-ETIME`).
    TransactionError,
    /// The device sent more than asked (`-EOVERFLOW`, babble).
    Babble,
    /// The caller's bound elapsed (`-ETIMEDOUT`); the transfer may still
    /// be in flight and must be cancelled by the caller.
    Timeout(Timeout),
    /// Cancelled by the caller (`-ECONNRESET`, `-ENOENT`).
    Cancelled,
    /// The device is gone (`-ENODEV`, `-ESHUTDOWN`).
    Disconnected,
    /// The host controller is gone.
    ControllerGone,
    /// The HCD has no room (ring full; `-ENOSPC`/`-ENOMEM` in Linux). Retry
    /// after reaping completions.
    Busy,
    /// A host-specific failure the core cannot interpret; the HCD's own
    /// code (an xHCI completion code).
    Host(u8),
    /// The HCD does not implement the operation (streams or isochronous
    /// transfers on a host without them; Linux `-ENOSYS`/`-EINVAL` from
    /// `usb_alloc_streams`, `-ENOSPC` scheduling an isochronous URB).
    Unsupported,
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
    /// Caller's cookie, returned in the completion.
    pub token: u32,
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
/// given; the only `Pending` they produce comes from `Hal::sleep`. The
/// data path ([`submit`](Self::submit), [`poll`](Self::poll),
/// [`take_completion`](Self::take_completion)) is synchronous and never
/// waits.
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
    /// stage (`usb_control_msg`).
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
    /// Endpoint + Set TR Dequeue Pointer, `xhci_endpoint_reset`); the
    /// core sends CLEAR_FEATURE(ENDPOINT_HALT) itself.
    fn reset_endpoint<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

    /// Queue a bulk or interrupt transfer (`usb_submit_urb`); fenced and
    /// rung by the HCD. `Busy` when the endpoint's ring is full.
    fn submit<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        xfer: Transfer,
    ) -> Result<(), TransferError>;

    /// Service the controller: drain its event source into the completion
    /// queue and the port-change set. Returns `true` if anything arrived.
    fn poll<H: Hal>(&mut self, hal: &H) -> bool;

    /// The oldest completion for `(dev, endpoint)`, if one is queued.
    fn take_completion(&mut self, dev: DeviceHandle, endpoint: u8) -> Option<Completion>;

    /// Any completion, oldest first.
    fn take_any_completion(&mut self) -> Option<Completion>;

    /// Cancel every transfer queued on `endpoint` (`usb_kill_urb`); the
    /// completions are dropped, not reported.
    fn cancel<H: Hal>(
        &mut self,
        hal: &H,
        dev: DeviceHandle,
        endpoint: u8,
        timeout: Duration,
    ) -> impl Future<Output = Result<(), TransferError>>;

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
    fn submit_stream<H: Hal>(
        &mut self,
        hal: &H,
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
    fn submit_isoch<H: Hal>(
        &mut self,
        hal: &H,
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

/// Linux `usb_bulk_msg` / `usb_interrupt_msg`: submit one transfer and
/// wait for its completion, polling the host every `poll` for at most
/// `timeout`. On timeout the transfer is cancelled before returning.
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
    let r = pure_hw::wait::wait_for(hal, timeout, poll, || {
        host.poll(hal);
        while let Some(c) = host.take_completion(dev, ep) {
            if c.token == token {
                return Some(c);
            }
        }
        None
    })
    .await;
    match r {
        Ok(c) => c.status.map(|()| c.transferred),
        Err(t) => {
            let _ = host.cancel(hal, dev, ep, timeout).await;
            Err(TransferError::Timeout(t))
        }
    }
}
