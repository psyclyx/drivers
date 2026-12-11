//! [`BtUsb`]: the HCI transport over a USB host controller (`btusb_open`,
//! `btusb_close`, `btusb_send_frame`, the URB completion handlers and
//! the reassembly of `btusb_recv_intr`/`btusb_recv_bulk`).
//!
//! | Packet | Endpoint | Linux |
//! |--------|----------|-------|
//! | command | control, `bmRequestType` `cmdreq_type`, `bRequest` `cmdreq` | `alloc_ctrl_urb` |
//! | event | interrupt IN, one transfer of `HCI_MAX_EVENT_SIZE` in flight | `btusb_submit_intr_urb`, `btusb_recv_intr` |
//! | ACL in | bulk IN, two transfers of `HCI_MAX_FRAME_SIZE` in flight | `btusb_submit_bulk_urb` ×2, `btusb_recv_bulk` |
//! | ACL/ISO out | bulk OUT, the caller's segment | `alloc_bulk_urb` |
//! | SCO | isochronous (not implemented) | `alloc_isoc_urb`, `btusb_recv_isoc` |
//!
//! Receive transfers land in one caller DMA buffer ([`RX_BUFFER`] bytes:
//! the interrupt transfer, then the two bulk transfers); commands go
//! through a second one ([`CMD_BUFFER`] bytes). Outbound data never
//! passes through: [`Transport::send_data`] submits the caller's
//! segment.

use bt_hci::transport::{Packet, Transport, XportError};
use bt_hci::wire::{MAX_EVENT_SIZE, MAX_FRAME_SIZE, PacketType};
use hw::{Barrier, Diag, DmaBuffer, DmaBytes, Segment, Sleep, lifecycle};
use usb::wire::ch9::SetupPacket;
use usb::{Device, HostController, Polled, Transfer, TransferError};

use crate::bind::Layout;
use crate::ctrl::Config;
use crate::error::{Invalid, Result, Wait};
use crate::quirks::Binding;
use crate::reasm::{Fed, Reassembler};

/// Bytes of the receive buffer: one interrupt and two bulk transfers.
pub const RX_BUFFER: usize = MAX_EVENT_SIZE + 2 * MAX_FRAME_SIZE;
/// Bytes of the command buffer: the largest command packet.
pub const CMD_BUFFER: usize = 3 + 255;

/// Token tag of the receive transfers (the low two bits are the slot).
const RX_TOKEN: u32 = 0xb7b7_0000;
const SLOTS: usize = 3;

/// Receive transfer slots: 0 interrupt, 1 and 2 bulk.
const fn slot_range(slot: usize) -> (usize, usize) {
    match slot {
        0 => (0, MAX_EVENT_SIZE),
        1 => (MAX_EVENT_SIZE, MAX_FRAME_SIZE),
        _ => (MAX_EVENT_SIZE + MAX_FRAME_SIZE, MAX_FRAME_SIZE),
    }
}

/// Counters (`hdev->stat` as btusb fills it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Stats {
    /// Events delivered.
    pub evt_rx: u32,
    /// ACL packets delivered.
    pub acl_rx: u32,
    /// Bytes received.
    pub byte_rx: u64,
    /// Corrupt packets and failed receive transfers (`err_rx`).
    pub err_rx: u32,
    /// Commands sent.
    pub cmd_tx: u32,
    /// Data packets submitted.
    pub data_tx: u32,
}

/// Whether the receive path runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// No transfers in flight (after [`BtUsb::new`] or `close`).
    Closed,
    /// The interrupt and bulk receive transfers are in flight (`btusb_open`).
    Open,
}

hw::staged! {
    State {
        Closed => Stopped,
        Open => Running,
    }
}

/// A bound Bluetooth USB controller: the host controller it talks
/// through, the device, its layout and binding, the receive and command
/// DMA buffers and the reassembly state.
#[derive(Debug)]
pub struct BtUsb<HC, D> {
    host: HC,
    dev: Device,
    layout: Layout,
    binding: Binding,
    cfg: Config,
    rx: D,
    cmd: D,
    evt: Reassembler<MAX_EVENT_SIZE>,
    acl: Reassembler<MAX_FRAME_SIZE>,
    /// Unconsumed bytes of a completed receive transfer: `start..end`
    /// within the slot's region. `Some` while the transfer is not
    /// resubmitted.
    pend: [Option<(usize, usize)>; SLOTS],
    /// Completed bulk slots, oldest first (the bulk transfers complete in
    /// order and must be reassembled in order).
    bulk_order: [u8; 2],
    bulk_n: u8,
    /// Which reassembler holds the packet `recv` returned last.
    current: Option<PacketType>,
    state: State,
    /// Receive endpoints (interrupt, bulk IN) the host halted, with the
    /// error that halted them.
    halted: [Option<TransferError>; 2],
    stats: Stats,
}

/// Map a USB transfer error onto the HCI transport's.
#[must_use]
pub const fn xport_error(e: TransferError) -> XportError {
    match e {
        TransferError::Disconnected | TransferError::ControllerGone => XportError::Gone,
        TransferError::Busy => XportError::Busy,
        TransferError::Timeout(_) => XportError::Timeout,
        _ => XportError::Io,
    }
}

impl<HC: HostController, D: DmaBuffer> BtUsb<HC, D> {
    /// Attach to a configured device: keep everything; touch nothing.
    /// `rx` needs [`RX_BUFFER`] bytes, `cmd` [`CMD_BUFFER`].
    pub fn new(
        host: HC,
        dev: Device,
        layout: Layout,
        binding: Binding,
        rx: D,
        cmd: D,
        cfg: Config,
    ) -> Result<Self> {
        if rx.len() < RX_BUFFER {
            return Err(Invalid::BufferTooSmall {
                need: RX_BUFFER,
                have: rx.len(),
            }
            .into());
        }
        if cmd.len() < CMD_BUFFER {
            return Err(Invalid::BufferTooSmall {
                need: CMD_BUFFER,
                have: cmd.len(),
            }
            .into());
        }
        Ok(Self {
            host,
            dev,
            layout,
            binding,
            cfg,
            rx,
            cmd,
            evt: Reassembler::new(PacketType::Event),
            acl: Reassembler::new(PacketType::Acl),
            pend: [None; SLOTS],
            bulk_order: [0; 2],
            bulk_n: 0,
            current: None,
            state: State::Closed,
            halted: [None; 2],
            stats: Stats::default(),
        })
    }

    /// The layout.
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }
    /// The binding.
    pub const fn binding(&self) -> &Binding {
        &self.binding
    }
    /// The device.
    pub const fn device(&self) -> &Device {
        &self.dev
    }
    /// The configuration.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Counters.
    pub const fn stats(&self) -> &Stats {
        &self.stats
    }
    /// Whether the receive path runs.
    pub const fn state(&self) -> State {
        self.state
    }
    /// The host controller.
    pub const fn host(&self) -> &HC {
        &self.host
    }
    /// The host controller, mutably (for the caller's other devices).
    pub fn host_mut(&mut self) -> &mut HC {
        &mut self.host
    }
    /// Give the host controller and buffers back.
    pub fn into_parts(self) -> (HC, D, D) {
        (self.host, self.rx, self.cmd)
    }

    /// The interrupt transfer size: `HCI_MAX_EVENT_SIZE`, or the
    /// endpoint's max packet for the fake CSR 0a12:0001 ("Fake CSR devices
    /// don't seem to support sort-transter").
    #[must_use]
    pub fn intr_size(&self) -> u32 {
        let d = &self.dev.descriptor;
        if d.vendor_id == 0x0a12 && d.product_id == 0x0001 {
            u32::from(self.layout.intr_in.max_packet).clamp(1, MAX_EVENT_SIZE as u32)
        } else {
            MAX_EVENT_SIZE as u32
        }
    }

    fn submit_rx<B: Barrier>(
        &mut self,
        hal: &B,
        slot: usize,
    ) -> core::result::Result<(), XportError> {
        let (off, len) = slot_range(slot);
        let (ep, len) = if slot == 0 {
            (self.layout.intr_in.address, self.intr_size())
        } else {
            (self.layout.bulk_in.address, len as u32)
        };
        self.pend[slot] = None;
        let x = Transfer::new(
            ep,
            Segment::new(self.rx.bus_addr_at(off), len),
            RX_TOKEN | slot as u32,
        );
        self.host
            .submit(hal, self.dev.handle, x)
            .map_err(xport_error)
    }

    /// The receive endpoints the host halted (interrupt, bulk IN), with
    /// the error that halted each; `open` clears them.
    pub const fn halted(&self) -> [Option<TransferError>; 2] {
        self.halted
    }

    /// Clear the halts reception left (usb's halt rule): after a STALL,
    /// CLEAR_FEATURE(ENDPOINT_HALT) to the device and then the host's
    /// `reset_endpoint` (`usb_clear_halt`); after a transaction error or
    /// babble, the device has not halted, so `reset_endpoint` alone (what
    /// Linux's xHCI driver does by itself for those). Linux's btusb never
    /// clears a halt: its resubmit fails and reception stops until the
    /// device is reset.
    async fn clear_halts<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> core::result::Result<(), XportError> {
        let t = self.cfg.timeouts.vendor;
        let eps = [self.layout.intr_in.address, self.layout.bulk_in.address];
        for (i, ep) in eps.into_iter().enumerate() {
            let Some(e) = self.halted[i] else { continue };
            if e == TransferError::Stall {
                let setup = SetupPacket::clear_endpoint_halt(ep);
                self.host
                    .control(hal, self.dev.handle, setup, None, t)
                    .await
                    .map_err(xport_error)?;
            }
            self.host
                .reset_endpoint(hal, self.dev.handle, ep, t)
                .await
                .map_err(xport_error)?;
            self.halted[i] = None;
        }
        Ok(())
    }

    /// Take the receive completions the host has, in order.
    fn collect<B: Barrier>(&mut self, hal: &B) -> core::result::Result<bool, XportError> {
        let mut any = false;
        for ep in [self.layout.intr_in.address, self.layout.bulk_in.address] {
            while let Some(c) = self.host.take_completion(self.dev.handle, ep) {
                if c.token & !3 != RX_TOKEN {
                    continue;
                }
                let slot = (c.token & 3) as usize;
                if slot >= SLOTS {
                    continue;
                }
                match c.status {
                    Ok(()) => {
                        let (off, cap) = slot_range(slot);
                        let n = (c.transferred as usize).min(cap);
                        self.rx.sync_for_cpu(off, n);
                        self.stats.byte_rx += n as u64;
                        self.pend[slot] = Some((off, off + n));
                        if slot > 0 && usize::from(self.bulk_n) < 2 {
                            self.bulk_order[usize::from(self.bulk_n)] = slot as u8;
                            self.bulk_n += 1;
                        }
                        any = true;
                    }
                    Err(TransferError::Disconnected | TransferError::ControllerGone) => {
                        return Err(XportError::Gone);
                    }
                    Err(TransferError::Cancelled) => {}
                    Err(e) if e.halts() => {
                        // The host halted the endpoint (usb's halt rule):
                        // a resubmit would fail until the halt is cleared,
                        // which needs the control path. Reception stops;
                        // `open` (after a close, as bt_hci's `recover` does)
                        // clears it.
                        self.stats.err_rx += 1;
                        self.halted[usize::from(slot > 0)] = Some(e);
                        return Err(XportError::Io);
                    }
                    Err(_) => {
                        // btusb_*_complete: count it and resubmit (the data
                        // path does not log; Linux's message is a debug line).
                        self.stats.err_rx += 1;
                        self.submit_rx(hal, slot)?;
                    }
                }
            }
        }
        Ok(any)
    }

    /// Feed slot `slot`'s remainder; `Some(kind)` when a packet completed.
    fn drain_slot<B: Barrier>(
        &mut self,
        hal: &B,
        slot: usize,
    ) -> core::result::Result<Option<PacketType>, XportError> {
        while let Some((s, e)) = self.pend[slot] {
            if s >= e {
                if slot > 0 {
                    self.bulk_order.copy_within(1.., 0);
                    self.bulk_n = self.bulk_n.saturating_sub(1);
                }
                self.submit_rx(hal, slot)?;
                return Ok(None);
            }
            let src = DmaBytes(&self.rx);
            let r = if slot == 0 {
                self.evt.feed(&src, s, e - s)
            } else {
                self.acl.feed(&src, s, e - s)
            };
            self.pend[slot] = Some((s + r.0, e));
            match r.1 {
                Fed::Complete => {
                    let kind = if slot == 0 {
                        self.stats.evt_rx += 1;
                        PacketType::Event
                    } else {
                        self.stats.acl_rx += 1;
                        PacketType::Acl
                    };
                    // Resubmit now if the transfer is used up, so the next
                    // packet can arrive while this one is consumed.
                    if s + r.0 >= e {
                        if slot > 0 {
                            self.bulk_order.copy_within(1.., 0);
                            self.bulk_n = self.bulk_n.saturating_sub(1);
                        }
                        self.submit_rx(hal, slot)?;
                    }
                    return Ok(Some(kind));
                }
                Fed::Corrupt => {
                    // linux: "corrupted event packet" / "corrupted ACL packet";
                    // counted, not logged, on the data path.
                    self.stats.err_rx += 1;
                }
                Fed::NeedMore => {}
            }
        }
        Ok(None)
    }
}

impl<HC: HostController, D: DmaBuffer> Transport for BtUsb<HC, D> {
    /// `btusb_open`: one interrupt transfer and two bulk transfers in
    /// flight.
    async fn open<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> core::result::Result<(), XportError> {
        if self.state == State::Open {
            return Ok(());
        }
        self.clear_halts(hal).await?;
        self.evt.reset();
        self.acl.reset();
        self.bulk_n = 0;
        self.current = None;
        self.submit_rx(hal, 0)?;
        if let Err(e) = self.submit_rx(hal, 1) {
            // linux: btusb_open() kills the interrupt URB; its result is not checked.
            let (dev, ep, t) = (
                self.dev.handle,
                self.layout.intr_in.address,
                self.cfg.timeouts.cancel,
            );
            let r = self.host.cancel(hal, dev, ep, t).await;
            hw::ignore(hal, Wait::Cancel, r);
            return Err(e);
        }
        // linux: btusb_open() ignores a failure of the second bulk URB.
        let r = self.submit_rx(hal, 2);
        hw::ignore(hal, Wait::SubmitRx, r);
        lifecycle::enter(hal, &mut self.state, State::Open);
        Ok(())
    }

    /// `btusb_close`: cancel every transfer, drop partial packets.
    async fn close<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
    ) -> core::result::Result<(), XportError> {
        lifecycle::enter(hal, &mut self.state, State::Closed);
        let t = self.cfg.timeouts.cancel;
        let mut gone = false;
        for ep in [
            self.layout.intr_in.address,
            self.layout.bulk_in.address,
            self.layout.bulk_out.address,
        ] {
            if let Err(e) = self.host.cancel(hal, self.dev.handle, ep, t).await {
                gone |= xport_error(e) == XportError::Gone;
            }
        }
        self.evt.reset();
        self.acl.reset();
        self.pend = [None; SLOTS];
        self.bulk_n = 0;
        self.current = None;
        if gone { Err(XportError::Gone) } else { Ok(()) }
    }

    /// `alloc_ctrl_urb` + `submit_tx_urb` for a command: a control OUT
    /// transfer with Linux's request type and request.
    async fn send_command<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        packet: &[u8],
    ) -> core::result::Result<(), XportError> {
        let n = packet.len().min(CMD_BUFFER);
        self.cmd.write_bytes(0, &packet[..n]);
        self.cmd.sync_for_device(0, n);
        let setup = SetupPacket::new(
            self.binding.cmdreq_type,
            self.binding.cmdreq,
            0,
            0,
            n as u16,
        );
        let seg = Segment::new(self.cmd.bus_addr(), n as u32);
        self.host
            .control(
                hal,
                self.dev.handle,
                setup,
                Some(seg),
                self.cfg.timeouts.command,
            )
            .await
            .map_err(xport_error)?;
        self.stats.cmd_tx += 1;
        Ok(())
    }

    /// `alloc_bulk_urb` for ACL and ISO; SCO needs the isochronous path,
    /// which is not implemented (`NoEndpoint`, as Linux's `-ENODEV`
    /// without `data->isoc_tx_ep`).
    #[inline]
    fn send_data<B: Barrier>(
        &mut self,
        hal: &B,
        kind: PacketType,
        packet: Segment,
        token: u32,
    ) -> core::result::Result<(), XportError> {
        match kind {
            PacketType::Acl | PacketType::Iso => {}
            _ => return Err(XportError::NoEndpoint),
        }
        let x = Transfer::new(self.layout.bulk_out.address, packet, token);
        self.host
            .submit(hal, self.dev.handle, x)
            .map_err(xport_error)?;
        self.stats.data_tx += 1;
        Ok(())
    }

    /// Release the last packet, then reassemble from completed transfers
    /// (events first, then bulk in completion order), polling the host
    /// when nothing is pending.
    fn recv<B: Barrier>(
        &mut self,
        hal: &B,
    ) -> core::result::Result<Option<Packet<'_>>, XportError> {
        if self.state != State::Open {
            return Ok(None);
        }
        if self.halted.iter().any(Option::is_some) {
            return Err(XportError::Io);
        }
        match self.current.take() {
            Some(PacketType::Event) => self.evt.consume(),
            Some(_) => self.acl.consume(),
            None => {}
        }
        for _ in 0..2 {
            if let Some(k) = self.drain_slot(hal, 0)? {
                self.current = Some(k);
                return Ok(self.evt.frame().map(|b| Packet { kind: k, bytes: b }));
            }
            while self.bulk_n > 0 {
                let slot = usize::from(self.bulk_order[0]);
                if self.pend[slot].is_none() {
                    self.bulk_order.copy_within(1.., 0);
                    self.bulk_n -= 1;
                    continue;
                }
                if let Some(k) = self.drain_slot(hal, slot)? {
                    self.current = Some(k);
                    return Ok(self.acl.frame().map(|b| Packet { kind: k, bytes: b }));
                }
            }
            // Backpressure: the host holds events until its completion
            // queue is drained; `collect` drained ours, so look again.
            let polled = self.host.poll(hal);
            if !self.collect(hal)? && polled != Polled::Backpressure {
                return Ok(None);
            }
        }
        Ok(None)
    }

    fn take_sent(&mut self) -> Option<(u32, core::result::Result<(), XportError>)> {
        self.host
            .take_completion(self.dev.handle, self.layout.bulk_out.address)
            .map(|c| (c.token, c.status.map_err(xport_error)))
    }
}
