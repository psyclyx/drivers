//! The control channel (Linux `ctl.c`): configuration reads and writes to
//! routers, and the plug events and notifications they send, over the
//! NHI's hop-0 TX and RX rings.
//!
//! [`Ctl`] owns both rings and one frame buffer of 256-byte frames (RX
//! frame `s` and TX frame `s` belong to ring slot `s`; Linux takes them
//! from a `dma_pool`). It is a command channel with sync primitives under
//! the `async` conveniences:
//!
//! * [`submit`](Ctl::submit) encodes a [`Request`] into the next TX frame
//!   and rings the TX doorbell; it never waits ([`Sent::Busy`] when the
//!   NHI has not consumed earlier frames).
//! * [`poll`](Ctl::poll) takes one received frame, checks its size and
//!   checksum, re-posts the buffer, acknowledges plug events and the
//!   notifications Linux acknowledges (`tb_handle_event()`,
//!   `tb_handle_notification()`), and says what it was: the pending
//!   request's [`Inbound::Answer`], a [`Hotplug`], a [`Notification`],
//!   or something to drop.
//! * [`request`](Ctl::request) submits and polls under
//!   [`Timeouts::ctl`] with Linux's retries (`tb_cfg_read_raw()`:
//!   `TB_CTL_RETRIES` attempts, the attempt number as sequence number);
//!   [`read`](Ctl::read), [`write`](Ctl::write) and
//!   [`upstream_port`](Ctl::upstream_port) are thin wrappers. Events a
//!   wait reads are queued ([`take_event`](Ctl::take_event)), already
//!   acknowledged; if the queue overflows the count is kept
//!   ([`events_lost`](Ctl::events_lost)) and the connection manager
//!   rescans.
//!
//! A vanished NHI produces no completions, so while it waits the channel
//! reads `REG_CAPS` every [`Timeouts::fatal_check`]: all ones is `Gone`.

use hw::{Barrier, BusAddr, Diag, DmaBuffer, Hal, Mmio, Segment, wait};

use crate::ctrl::{Config, Controller, RingOptions, Timeouts};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::regs::{Caps, REG_CAPS};
use crate::ring::{Dir, Ring};
use crate::wire::Route;
use crate::wire::ctl::{
    self, Address, Answer, CfgError, Expect, FrameError, MAX_DWORDS, MAX_RW_DWORDS, Packet,
    PkgType, Request, Space,
};

/// Descriptors per control ring and RX buffers (`TB_CTL_RX_PKG_COUNT`,
/// `tb_ring_alloc_tx(nhi, 0, 10, ..)`).
pub const CTL_RING_SIZE: u32 = 10;
/// The control channel's hop.
pub const CTL_HOP: u16 = 0;
/// Bytes of frame memory the channel needs: one 256-byte frame per slot
/// of each ring.
pub const FRAMES_BYTES: usize = 2 * CTL_RING_SIZE as usize * ctl::FRAME_SIZE;
/// Bytes of descriptor memory per ring.
pub const DESC_BYTES: usize = CTL_RING_SIZE as usize * crate::wire::desc::DESC_SIZE;
/// Queued events before the oldest are counted as lost.
pub const EVENT_QUEUE: usize = 16;

/// A hot plug or unplug a router reported (`struct cfg_event_pkg`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hotplug {
    /// The reporting router.
    pub route: Route,
    /// Its adapter.
    pub port: u8,
    /// Unplug rather than plug.
    pub unplug: bool,
    /// The acknowledgement was sent (`tb_cfg_ack_plug()`); `false` only
    /// if the TX ring was full.
    pub acked: bool,
}

/// An asynchronous notification (an error packet with a notification
/// code, `tb_async_error()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notification {
    /// The router.
    pub route: Route,
    /// The adapter.
    pub port: u8,
    /// The code.
    pub error: CfgError,
    /// Acknowledged (only the codes Linux acknowledges are).
    pub acked: bool,
}

/// Something the channel received that is not an answer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// A plug or unplug.
    Hotplug(Hotplug),
    /// A notification.
    Notification(Notification),
}

/// What [`Ctl::poll`] took off the RX ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Inbound {
    /// The pending request's answer: the packet, or the error a router
    /// answered with, or a malformed answer.
    Answer(Result<Packet>),
    /// A plug event (acknowledged).
    Hotplug(Hotplug),
    /// A notification.
    Notification(Notification),
    /// A packet nothing waits for (a late answer to a timed-out attempt,
    /// an XDomain packet): Linux traces and drops it.
    Stray(Packet),
    /// A frame that is not a packet.
    Dropped(FrameError),
}

/// What [`Ctl::submit`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sent {
    /// On the ring.
    Sent,
    /// The TX ring is full; nothing was sent.
    Busy,
}

/// The control channel.
#[derive(Debug)]
pub struct Ctl<M, D> {
    regs: M,
    tx: Ring<M, D>,
    rx: Ring<M, D>,
    frames: D,
    pending: Option<Expect>,
    events: [Option<Event>; EVENT_QUEUE],
    ev_head: usize,
    ev_len: usize,
    lost: u32,
    dropped: u32,
    running: bool,
    timeouts: Timeouts,
    retries: u8,
}

impl<M: Mmio + Clone, D: DmaBuffer> Ctl<M, D> {
    /// A control channel over two descriptor buffers ([`DESC_BYTES`]
    /// each, 16-byte aligned) and one frame buffer ([`FRAMES_BYTES`],
    /// 4-byte aligned). Touches nothing (`tb_ctl_alloc()`).
    pub fn new(regs: M, tx_desc: D, rx_desc: D, frames: D, cfg: &Config) -> Result<Self> {
        if frames.len() < FRAMES_BYTES {
            return Err(Invalid::BufferTooSmall {
                need: FRAMES_BYTES,
                have: frames.len(),
            }
            .into());
        }
        if !frames.bus_addr().is_aligned(4) {
            return Err(Invalid::BufferMisaligned { align: 4 }.into());
        }
        // Linux: RING_FLAG_NO_SUSPEND only, so both rings interrupt.
        let tx = Ring::new(regs.clone(), CTL_HOP, Dir::Tx, tx_desc, CTL_RING_SIZE, true)?;
        let rx = Ring::new(regs.clone(), CTL_HOP, Dir::Rx, rx_desc, CTL_RING_SIZE, true)?;
        Ok(Self {
            regs,
            tx,
            rx,
            frames,
            pending: None,
            events: [None; EVENT_QUEUE],
            ev_head: 0,
            ev_len: 0,
            lost: 0,
            dropped: 0,
            running: false,
            timeouts: cfg.timeouts,
            retries: cfg.retries.ctl.max(1),
        })
    }
}

impl<M: Mmio, D: DmaBuffer> Ctl<M, D> {
    /// Start the channel (`tb_ctl_start()`): the TX ring first ("is used
    /// to ack hotplug packets, start first"), then the RX ring, then every
    /// RX buffer posted.
    pub fn start<B: Barrier + Diag + ?Sized>(
        &mut self,
        b: &B,
        nhi: &mut Controller<M>,
    ) -> Result<()> {
        nhi.start_ring(b, &mut self.tx, RingOptions::CTL)?;
        if let Err(e) = nhi.start_ring(b, &mut self.rx, RingOptions::CTL) {
            let _ = nhi.stop_ring(&mut self.tx, RingOptions::CTL);
            return Err(e);
        }
        while self.rx.free() > 0 {
            let s = self.rx.next_slot().0 as usize;
            let seg = Segment::new(self.frame_addr(s), ctl::FRAME_SIZE as u32);
            // Cannot be full: free() > 0.
            let _ = self.rx.post(seg, 0, 0);
        }
        self.rx.notify(b);
        self.pending = None;
        self.running = true;
        Ok(())
    }

    /// Stop the channel (`tb_ctl_stop()`): both rings stopped, any pending
    /// request forgotten.
    pub fn stop(&mut self, nhi: &mut Controller<M>) -> Result<()> {
        self.running = false;
        self.pending = None;
        let r = nhi.stop_ring(&mut self.rx, RingOptions::CTL);
        let t = nhi.stop_ring(&mut self.tx, RingOptions::CTL);
        r.and(t)
    }

    /// Is the channel running?
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running
    }

    fn frame_addr(&self, index: usize) -> BusAddr {
        self.frames.bus_addr_at(index * ctl::FRAME_SIZE)
    }

    /// Reap every TX descriptor the NHI has finished with.
    fn reap_tx<B: Barrier + ?Sized>(&mut self, b: &B) {
        while self.tx.poll(b).is_some() {}
    }

    /// Put `req` on the TX ring and ring the doorbell (`tb_ctl_tx()`):
    /// dwords big-endian into the slot's frame, the checksum after them,
    /// `sof = eof = type`. A request that has an answer becomes the
    /// pending one. Never waits.
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: &Request<'_>) -> Result<Sent> {
        if !self.running {
            return Err(Invalid::State.into());
        }
        self.reap_tx(b);
        if self.tx.free() == 0 {
            return Ok(Sent::Busy);
        }
        let mut words = [0u32; MAX_DWORDS];
        let n = req.words(&mut words).ok_or(Invalid::Packet)?;
        let mut bytes = [0u8; ctl::FRAME_SIZE];
        let len = ctl::encode(&words[..n], &mut bytes).ok_or(Invalid::Packet)?;
        let slot = self.tx.next_slot().0 as usize;
        let index = CTL_RING_SIZE as usize + slot;
        let off = index * ctl::FRAME_SIZE;
        self.frames.write_bytes(off, &bytes[..len]);
        self.frames.sync_for_device(off, len);
        let kind = req.kind() as u8;
        let seg = Segment::new(self.frame_addr(index), len as u32);
        if self.tx.post(seg, kind, kind).is_err() {
            return Ok(Sent::Busy);
        }
        self.tx.notify(b);
        if let Some(e) = req.expect() {
            self.pending = Some(e);
        }
        Ok(Sent::Sent)
    }

    /// Take one received frame, if any (`tb_ctl_rx_callback()`). The RX
    /// buffer is re-posted before returning. Plug events are acknowledged
    /// here, as are the notifications Linux acknowledges. Never waits.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Inbound>> {
        if !self.running {
            return Err(Invalid::State.into());
        }
        let Some(done) = self.rx.poll(b) else {
            return Ok(None);
        };
        let index = done.slot.0 as usize;
        let mut bytes = [0u8; ctl::FRAME_SIZE];
        let len = done.len.min(ctl::FRAME_SIZE);
        let off = index * ctl::FRAME_SIZE;
        self.frames.sync_for_cpu(off, len);
        self.frames.read_bytes(off, &mut bytes[..len]);
        // tb_ctl_rx_submit(): the buffer goes straight back.
        let next = self.rx.next_slot().0 as usize;
        let seg = Segment::new(self.frame_addr(next), ctl::FRAME_SIZE as u32);
        let _ = self.rx.post(seg, 0, 0);
        self.rx.notify(b);

        let decoded = if done.len > ctl::FRAME_SIZE {
            Err(FrameError::Size(done.len))
        } else {
            ctl::decode(&bytes[..len], done.eof)
        };
        match decoded {
            Ok(pkt) => Ok(Some(self.classify(b, pkt)?)),
            Err(e) => {
                self.dropped += 1;
                Ok(Some(Inbound::Dropped(e)))
            }
        }
    }

    fn classify<B: Barrier + ?Sized>(&mut self, b: &B, p: Packet) -> Result<Inbound> {
        match p.kind() {
            PkgType::Error => {
                if let Some(e) = p.error()
                    && e.error.is_notification()
                {
                    let route = e.header.route;
                    let acked = if e.error.is_acked() {
                        self.submit(b, &Request::NotifyAck { route })? == Sent::Sent
                    } else {
                        false
                    };
                    return Ok(Inbound::Notification(Notification {
                        route,
                        port: e.port,
                        error: e.error,
                        acked,
                    }));
                }
            }
            PkgType::Event => {
                if let Some(ev) = p.event() {
                    let route = ev.header.route;
                    let acked = self.submit(
                        b,
                        &Request::AckPlug {
                            route,
                            port: ev.port,
                            unplug: ev.unplug,
                        },
                    )? == Sent::Sent;
                    return Ok(Inbound::Hotplug(Hotplug {
                        route,
                        port: ev.port,
                        unplug: ev.unplug,
                        acked,
                    }));
                }
            }
            _ => {}
        }
        let Some(expect) = self.pending else {
            self.dropped += 1;
            return Ok(Inbound::Stray(p));
        };
        Ok(match expect.answer(&p) {
            Answer::NoMatch => {
                self.dropped += 1;
                Inbound::Stray(p)
            }
            Answer::Ok => {
                self.pending = None;
                Inbound::Answer(Ok(p))
            }
            Answer::Failed(e) => {
                self.pending = None;
                Inbound::Answer(Err(Fault::Config {
                    route: e.header.route,
                    port: e.port,
                    error: e.error,
                }
                .into()))
            }
            Answer::Malformed => {
                self.pending = None;
                Inbound::Answer(Err(Fault::Malformed {
                    route: expect.route,
                }
                .into()))
            }
        })
    }

    /// Queue an event for the connection manager; count it as lost if the
    /// queue is full.
    fn queue(&mut self, ev: Event) {
        if self.ev_len == EVENT_QUEUE {
            self.lost = self.lost.saturating_add(1);
            return;
        }
        self.events[(self.ev_head + self.ev_len) % EVENT_QUEUE] = Some(ev);
        self.ev_len += 1;
    }

    /// The oldest queued event.
    pub fn take_event(&mut self) -> Option<Event> {
        if self.ev_len == 0 {
            return None;
        }
        let ev = self.events[self.ev_head].take();
        self.ev_head = (self.ev_head + 1) % EVENT_QUEUE;
        self.ev_len -= 1;
        ev
    }

    /// Events that did not fit the queue since the last
    /// [`take_events_lost`](Self::take_events_lost).
    #[must_use]
    pub const fn events_lost(&self) -> u32 {
        self.lost
    }

    /// Read and reset the lost-event count.
    pub fn take_events_lost(&mut self) -> u32 {
        core::mem::take(&mut self.lost)
    }

    /// Frames dropped (malformed, stray) so far.
    #[must_use]
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }

    /// Poll every received frame, queueing events and dropping strays:
    /// what an idle owner (or its RX interrupt) calls between requests.
    /// Returns how many frames were taken.
    pub fn pump<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<usize> {
        let mut n = 0;
        while let Some(ib) = self.poll(b)? {
            n += 1;
            self.route(ib);
        }
        Ok(n)
    }

    /// Where a frame that is not the awaited answer goes.
    #[allow(clippy::large_types_passed_by_value)] // a frame, moved once
    fn route(&mut self, ib: Inbound) -> Option<Result<Packet>> {
        match ib {
            Inbound::Answer(r) => return Some(r),
            Inbound::Hotplug(h) => self.queue(Event::Hotplug(h)),
            Inbound::Notification(n) => self.queue(Event::Notification(n)),
            Inbound::Stray(_) | Inbound::Dropped(_) => {}
        }
        None
    }

    /// Is the NHI still there? One `REG_CAPS` read.
    fn present(&self) -> bool {
        let caps: Caps = self.regs.read(REG_CAPS);
        !caps.is_all_ones()
    }

    /// Submit, waiting for a free TX descriptor under [`Timeouts::ctl`].
    async fn submit_waiting<H: Hal + ?Sized>(&mut self, hal: &H, req: &Request<'_>) -> Result<()> {
        if self.submit(hal, req)? == Sent::Sent {
            return Ok(());
        }
        let r = wait::until(hal, Wait::TxSlot, self.timeouts.ctl, || {
            match self.submit(hal, req) {
                Ok(Sent::Busy) => None,
                Ok(Sent::Sent) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            }
        })
        .await;
        match r {
            Ok(r) => r,
            Err(w) => Err(self.gone_or(w.into())),
        }
    }

    fn gone_or(&self, e: Error) -> Error {
        if self.present() { e } else { Error::Gone }
    }

    /// Send `req` and wait for its answer (`tb_cfg_request_sync()` in
    /// `tb_cfg_read_raw()`'s retry loop): reads and writes are tried
    /// [`Retries::ctl`](crate::ctrl::Retries::ctl) times, attempt `n`
    /// carrying sequence number `n`, with a short pause between; other
    /// requests once. Events read meanwhile are queued.
    pub async fn request<H: Hal + ?Sized>(&mut self, hal: &H, req: Request<'_>) -> Result<Packet> {
        // Acknowledgements have no answer: send them with `submit`.
        let Some(expect) = req.expect() else {
            return Err(Invalid::Packet.into());
        };
        let route = expect.route;
        let attempts = if expect.addr.is_some() {
            self.retries
        } else {
            1
        };
        let t = self.timeouts;
        for attempt in 0..attempts {
            let req = match req {
                Request::Read { route, addr } => Request::Read {
                    route,
                    addr: addr.with_seq(attempt),
                },
                Request::Write { route, addr, data } => Request::Write {
                    route,
                    addr: addr.with_seq(attempt),
                    data,
                },
                r => r,
            };
            self.submit_waiting(hal, &req).await?;
            let mut last_check = hal.now();
            let r = wait::until(hal, Wait::Response { route }, t.ctl, || {
                while let Some(ib) = match self.poll(hal) {
                    Ok(ib) => ib,
                    Err(e) => return Some(Err(e)),
                } {
                    if let Some(r) = self.route(ib) {
                        return Some(r);
                    }
                }
                let now = hal.now();
                if now - last_check >= t.fatal_check {
                    last_check = now;
                    if !self.present() {
                        return Some(Err(Error::Gone));
                    }
                }
                None
            })
            .await;
            match r {
                Ok(r) => return r,
                Err(w) => {
                    self.pending = None;
                    if !self.present() {
                        return Err(Error::Gone);
                    }
                    if attempt + 1 == attempts {
                        return Err(w.into());
                    }
                    // linux: "Wait a bit (arbitrary time) until we send a retry"
                    hal.sleep(t.ctl_retry).await;
                }
            }
        }
        unreachable!("attempts is at least one")
    }

    /// Read `buf.len()` dwords (1..=60) of `space` at `offset` of adapter
    /// `port` of the router at `route` (`tb_cfg_read()`). Returns the
    /// adapter the answer names (for a router-space read, the router's
    /// upstream adapter).
    #[allow(clippy::too_many_arguments)]
    pub async fn read<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        route: Route,
        space: Space,
        port: u8,
        offset: u16,
        buf: &mut [u32],
    ) -> Result<u8> {
        let addr = rw_address(space, port, offset, buf.len())?;
        let p = self.request(hal, Request::Read { route, addr }).await?;
        buf.copy_from_slice(p.data());
        Ok(p.address().map_or(0, |a| a.port))
    }

    /// Write `data` (1..=60 dwords) to `space` at `offset` of adapter
    /// `port` of the router at `route` (`tb_cfg_write()`).
    #[allow(clippy::too_many_arguments)]
    pub async fn write<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        route: Route,
        space: Space,
        port: u8,
        offset: u16,
        data: &[u32],
    ) -> Result<()> {
        let addr = rw_address(space, port, offset, data.len())?;
        self.request(hal, Request::Write { route, addr, data })
            .await
            .map(|_| ())
    }

    /// The adapter of the router at `route` that the control channel
    /// reaches it through (`tb_cfg_get_upstream_port()`: a one-dword
    /// router-space read, and the adapter its answer names).
    pub async fn upstream_port<H: Hal + ?Sized>(&mut self, hal: &H, route: Route) -> Result<u8> {
        let mut dummy = [0u32; 1];
        self.read(hal, route, Space::Switch, 0, 0, &mut dummy).await
    }

    /// Reset a Thunderbolt 1 router with the reset packet (`tb_cfg_reset()`).
    pub async fn reset_router<H: Hal + ?Sized>(&mut self, hal: &H, route: Route) -> Result<()> {
        self.request(hal, Request::Reset { route })
            .await
            .map(|_| ())
    }

    /// Give the memory back: TX descriptors, RX descriptors, frames.
    /// Stop the channel first.
    pub fn into_buffers(self) -> (D, D, D) {
        (self.tx.into_buffer(), self.rx.into_buffer(), self.frames)
    }

    /// The TX ring (for its interrupt and state).
    pub const fn tx_ring(&self) -> &Ring<M, D> {
        &self.tx
    }

    /// The RX ring.
    pub const fn rx_ring(&self) -> &Ring<M, D> {
        &self.rx
    }
}

/// The address of a read or write of `len` dwords, or why not.
fn rw_address(space: Space, port: u8, offset: u16, len: usize) -> Result<Address> {
    if len == 0 || len > MAX_RW_DWORDS {
        return Err(Invalid::Length(len).into());
    }
    Address::new(space, port, offset, len as u8).ok_or_else(|| Invalid::Length(len).into())
}
