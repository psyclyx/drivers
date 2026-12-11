//! The transport boundary: what the HCI core needs from a bus driver
//! (Linux `hdev->open`/`close`/`flush`/`send` plus `hci_recv_frame`), as a
//! trait the transport implements. `pure-btusb` implements it over a USB
//! host controller; `pure-bt-hci-model` over a software controller; a
//! UART (H:4), SDIO or virtio transport would implement it the same way.
//!
//! Commands travel as bytes the core lays out (they are a few dozen bytes
//! and the transport usually has to copy them into its own DMA memory
//! anyway, as `btusb`'s control URB does). Outgoing data packets do not
//! pass through the core: the caller lays out header and payload in its
//! memory and the core hands the transport a [`Segment`] after taking the
//! flow-control credit. Incoming packets come back as a borrowed
//! [`Packet`] of reassembled bytes, valid until the next call into the
//! transport.
//!
//! Who calls what: [`Transport::recv`] is pulled by whoever runs the
//! receive side at the moment — the caller's loop through
//! [`Demux::poll`](crate::Demux::poll), or a control-path wait through its
//! [`Link`](crate::Link) — and every packet goes through
//! [`Demux::push`](crate::Demux::push) exactly once either way, so the
//! transport needs no idea of who is waiting for what. The only
//! `async` transport call a control method holds across an `await` is
//! [`send_command`](Transport::send_command).

use core::future::Future;

use hw::{Barrier, Diag, Segment, Sleep};

use crate::wire::PacketType;

/// One complete inbound packet (type and bytes, header included).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Packet<'a> {
    /// What it is.
    pub kind: PacketType,
    /// The packet, header first.
    pub bytes: &'a [u8],
}

/// Why the transport could not do what was asked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum XportError {
    /// No room right now (a full queue); try again after
    /// [`Transport::recv`] has run.
    Busy,
    /// The device is gone (unplugged, `-ENODEV`).
    Gone,
    /// The transfer failed on the bus (`-EPIPE`, `-EPROTO`, ..).
    Io,
    /// The transport has no endpoint for this packet type (`-ENODEV` for
    /// SCO without an isochronous interface).
    NoEndpoint,
    /// The device sent a packet longer than the transport's frame buffer
    /// or with a bad header (`-EILSEQ`, "corrupted event packet"). The
    /// partial packet was dropped.
    Corrupt,
    /// The transport is not open.
    NotOpen,
    /// The transport's own bound elapsed.
    Timeout,
}

impl core::fmt::Display for XportError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Busy => "queue full",
            Self::Gone => "device gone",
            Self::Io => "bus error",
            Self::NoEndpoint => "no endpoint for this packet type",
            Self::Corrupt => "corrupt packet",
            Self::NotOpen => "not open",
            Self::Timeout => "transport timeout",
        })
    }
}

/// The bus under an HCI controller.
///
/// Control-path methods are `async` and bounded by the transport itself;
/// their only `Pending` comes from [`Sleep::sleep`]. The data path
/// ([`send_data`](Self::send_data), [`recv`](Self::recv),
/// [`take_sent`](Self::take_sent)) never waits.
pub trait Transport {
    /// Start the receive path (`btusb_open`: submit the interrupt and bulk
    /// URBs).
    fn open<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> impl Future<Output = Result<(), XportError>>;

    /// Stop all traffic and drop any partial packet (`btusb_close` /
    /// `btusb_flush`).
    fn close<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> impl Future<Output = Result<(), XportError>>;

    /// Hand one command packet to the controller (`hdev->send` for
    /// `HCI_COMMAND_PKT`; a USB control transfer for btusb). Resolves when
    /// the transport has accepted it, not when the controller answers.
    fn send_command<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        packet: &[u8],
    ) -> impl Future<Output = Result<(), XportError>>;

    /// Queue one outbound data packet (`hdev->send` for ACL/SCO/ISO): the
    /// header and payload are at `packet` in the caller's memory. `token`
    /// comes back from [`take_sent`](Self::take_sent). Never waits;
    /// [`XportError::Busy`] when the transport's queue is full.
    fn send_data<H: Barrier>(
        &mut self,
        hal: &H,
        kind: PacketType,
        packet: Segment,
        token: u32,
    ) -> Result<(), XportError>;

    /// Service the transport and return the next complete inbound packet,
    /// if one is ready (`btusb_recv_intr`/`btusb_recv_bulk` reassembly up
    /// to `hci_recv_frame`). The packet borrows the transport until the
    /// next call. Never waits.
    fn recv<H: Barrier>(&mut self, hal: &H) -> Result<Option<Packet<'_>>, XportError>;

    /// The next outbound data packet the transport finished with
    /// (`btusb_tx_complete`), as `(token, result)`.
    fn take_sent(&mut self) -> Option<(u32, Result<(), XportError>)>;
}

impl<T: Transport + ?Sized> Transport for &mut T {
    fn open<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> impl Future<Output = Result<(), XportError>> {
        (**self).open(hal)
    }
    fn close<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> impl Future<Output = Result<(), XportError>> {
        (**self).close(hal)
    }
    fn send_command<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        packet: &[u8],
    ) -> impl Future<Output = Result<(), XportError>> {
        (**self).send_command(hal, packet)
    }
    #[inline]
    fn send_data<H: Barrier>(
        &mut self,
        hal: &H,
        kind: PacketType,
        packet: Segment,
        token: u32,
    ) -> Result<(), XportError> {
        (**self).send_data(hal, kind, packet, token)
    }
    #[inline]
    fn recv<H: Barrier>(&mut self, hal: &H) -> Result<Option<Packet<'_>>, XportError> {
        (**self).recv(hal)
    }
    #[inline]
    fn take_sent(&mut self) -> Option<(u32, Result<(), XportError>)> {
        (**self).take_sent()
    }
}
