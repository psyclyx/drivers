//! The WLFW QMI client on the MHI `IPCR` channels (`ath11k_qmi_*` over
//! `net/qrtr/mhi.c`): [`QmiLink`] owns the two channels, a pool of uplink
//! and downlink slots, the [`QmiClient`], and a [`Latch`] of indications
//! that arrived while something else was awaited (Linux queues them as
//! driver events). Sync primitives ([`QmiLink::send`], [`QmiLink::poll`])
//! under `async` wrappers ([`QmiLink::wait_server`], [`QmiLink::request`],
//! [`QmiLink::wait_indication`], [`QmiLink::wait_mem_request`]); the MHI
//! host comes with each call.
//!
//! `scratch` (at least [`SCRATCH`] bytes) is the caller's: a request is
//! laid out in it before it is copied to an uplink slot, and received
//! packets are digested in its first half, so a response's message stays
//! there for the caller to decode once [`QmiLink::request`] returns.

use hw::wait::{Bound, Paced};
use hw::{Barrier, DmaBuffer, Hal, Mmio, Segment, log};
use mhi::{Channel, Host, TreFlags};
use qmi::{Message, ServiceResult};
use qrtr::Address;

use crate::error::{Fault, Invalid, Result, Wait, from_mhi};
use crate::mhi_cfg::{IPCR_DL, IPCR_UL};
use crate::qmi::{QmiClient, QmiRx};
use crate::wire::qmi::{Indication, MemRequest};

/// One slot holds a whole QRTR packet: the largest request is a
/// `BDF_DOWNLOAD` (6189 bytes of QMI and a 32-byte QRTR header), the
/// largest answer Linux reads `ATH11K_QMI_RESP_LEN_MAX` (8192).
pub const SLOT: usize = 8192;
/// The scratch the async calls need: a slot to digest into, a slot for
/// the reply (and for laying out a request).
pub const SCRATCH: usize = 2 * SLOT;

/// Received completion lengths a single MHI event may carry.
const BACKLOG: usize = 16;

/// Events looked at between two looks at the deadline, so that a firmware
/// that never stops talking cannot hold a wait past it.
const BURST: usize = 64;

/// Indications seen and not yet consumed (`ath11k_qmi_driver_event_post()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Latch {
    seen: u8,
    mem: Option<MemRequest>,
}

const fn bit(i: Indication) -> u8 {
    match i {
        Indication::FwReady => 1,
        Indication::FwInitDone => 2,
        Indication::ColdBootCalDone => 4,
        Indication::RequestMem => 8,
        Indication::FwMemReady => 16,
        Indication::Other(_) => 0,
    }
}

impl Latch {
    /// Record an indication.
    pub const fn set(&mut self, i: Indication) {
        self.seen |= bit(i);
    }
    /// Has `i` been seen (and not taken)?
    #[must_use]
    pub const fn has(&self, i: Indication) -> bool {
        bit(i) != 0 && self.seen & bit(i) != 0
    }
    /// Take `i` if it was seen.
    pub const fn take(&mut self, i: Indication) -> bool {
        let had = self.has(i);
        self.seen &= !bit(i);
        had
    }
    /// Take the last memory request.
    pub const fn take_mem(&mut self) -> Option<MemRequest> {
        self.seen &= !bit(Indication::RequestMem);
        self.mem.take()
    }
    /// Forget everything (a new firmware session).
    pub const fn clear(&mut self) {
        self.seen = 0;
        self.mem = None;
    }
}

/// The two `IPCR` channels and their buffers.
#[derive(Debug)]
pub struct QmiLink<D> {
    ul: Channel<D>,
    dl: Channel<D>,
    ul_pool: D,
    dl_pool: D,
    slot: usize,
    slots: u32,
    ul_next: u32,
    dl_head: u32,
    /// Lengths of completed downlink slots not yet digested, from `dl_head`.
    backlog: [u32; BACKLOG],
    backlog_n: usize,
    client: QmiClient,
    latch: Latch,
    dropped: u32,
}

impl<D: DmaBuffer> QmiLink<D> {
    /// The link for `table` (the chip's MHI table): channel ring buffers,
    /// and pools of `slots` slots of `slot` bytes each way.
    pub fn new(
        table: &'static mhi::ControllerConfig,
        ul_ring: D,
        dl_ring: D,
        ul_pool: D,
        dl_pool: D,
        slot: usize,
        service_ins_id: u8,
    ) -> Result<Self> {
        let cfg = |n| table.channel(n).ok_or(Invalid::NoSuchPipe(n as u8));
        let ul =
            Channel::new(ul_ring, cfg(IPCR_UL)?).map_err(|e| from_mhi(e, mhi::Escalation::None))?;
        let dl =
            Channel::new(dl_ring, cfg(IPCR_DL)?).map_err(|e| from_mhi(e, mhi::Escalation::None))?;
        // One slot per ring element the channel can hold in flight.
        let slots = cfg(IPCR_DL)?.num_elements - 1;
        let need = slot * slots as usize;
        if ul_pool.len() < need || dl_pool.len() < need || slot == 0 || slot > 0xffff {
            return Err(Invalid::BufferTooSmall {
                need,
                have: ul_pool.len().min(dl_pool.len()),
            }
            .into());
        }
        Ok(Self {
            ul,
            dl,
            ul_pool,
            dl_pool,
            slot,
            slots,
            ul_next: 0,
            dl_head: 0,
            backlog: [0; BACKLOG],
            backlog_n: 0,
            client: QmiClient::new(service_ins_id),
            latch: Latch::default(),
            dropped: 0,
        })
    }

    /// The client.
    pub const fn client(&self) -> &QmiClient {
        &self.client
    }

    /// The indications seen and not consumed.
    pub const fn latch(&self) -> &Latch {
        &self.latch
    }

    /// Packets from the firmware dropped as Linux drops them.
    pub const fn dropped(&self) -> u32 {
        self.dropped
    }

    /// The WLFW server, once announced.
    pub const fn server(&self) -> Option<Address> {
        self.client.server()
    }

    /// `mhi_prepare_for_transfer()` for both channels, then every
    /// downlink slot queued (`qrtr_mhi_probe()`, `MHI_CH_INBOUND_ALLOC_BUFS`).
    pub async fn start<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
    ) -> Result<()> {
        host.start_channel(hal, &mut self.ul)
            .await
            .map_err(|e| from_mhi(e, host.escalation(&e)))?;
        host.start_channel(hal, &mut self.dl)
            .await
            .map_err(|e| from_mhi(e, host.escalation(&e)))?;
        self.client.reset();
        self.latch.clear();
        self.ul_next = 0;
        self.dl_head = 0;
        self.backlog_n = 0;
        for i in 0..self.slots {
            self.queue_dl(hal, host, i)?;
        }
        Ok(())
    }

    fn queue_dl<B: Barrier + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        b: &B,
        host: &mut Host<M, D2, E>,
        i: u32,
    ) -> Result<()> {
        let off = i as usize * self.slot;
        self.dl_pool.sync_for_device(off, self.slot);
        let seg = Segment::new(self.dl_pool.bus_addr_at(off), self.slot as u32);
        host.queue(
            b,
            &mut self.dl,
            seg,
            TreFlags {
                eot: true,
                ..TreFlags::default()
            },
        )
        .map_err(|e| from_mhi(e, host.escalation(&e)))?;
        Ok(())
    }

    /// Copy `bytes` into the next uplink slot and queue it
    /// (`qcom_mhi_qrtr_send()`).
    pub fn send<B: Barrier + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        b: &B,
        host: &mut Host<M, D2, E>,
        bytes: &[u8],
    ) -> Result<()> {
        if bytes.len() > self.slot {
            return Err(Invalid::TooLong(bytes.len()).into());
        }
        if self.ul.is_full() {
            return Err(Invalid::RingFull.into());
        }
        let off = self.ul_next as usize * self.slot;
        self.ul_pool.write_bytes(off, bytes);
        self.ul_pool.sync_for_device(off, bytes.len());
        let seg = Segment::new(self.ul_pool.bus_addr_at(off), bytes.len() as u32);
        host.queue(
            b,
            &mut self.ul,
            seg,
            TreFlags {
                eot: true,
                ..TreFlags::default()
            },
        )
        .map_err(|e| from_mhi(e, host.escalation(&e)))?;
        self.ul_next = (self.ul_next + 1) % self.slots;
        Ok(())
    }

    /// One step: digest one received packet (its reply sent, its slot
    /// re-queued, an indication latched) or retire one event from the
    /// data event ring. The packet is in the first half of `scratch`;
    /// `QmiRx` ranges index it. `None`: nothing new.
    pub fn poll<B: Barrier + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        b: &B,
        host: &mut Host<M, D2, E>,
        scratch: &mut [u8],
    ) -> Result<Option<QmiRx>> {
        if self.backlog_n == 0 {
            let er = self.dl.config().event_ring as usize;
            let t = match host.poll_data(b, er) {
                Ok(Some(t)) => t,
                Ok(None) => return Ok(None),
                Err(e) => return Err(from_mhi(e, host.escalation(&e))),
            };
            if u32::from(t.chan) == IPCR_UL {
                host.complete(b, &mut self.ul, &t, |_| {})
                    .map_err(|e| from_mhi(e, host.escalation(&e)))?;
                return Ok(Some(QmiRx::Nothing));
            }
            if u32::from(t.chan) != IPCR_DL {
                return Ok(Some(QmiRx::Nothing));
            }
            let (lens, n) = (&mut self.backlog, &mut self.backlog_n);
            host.complete(b, &mut self.dl, &t, |x| {
                if *n < lens.len() {
                    lens[*n] = x.len;
                }
                *n += 1;
            })
            .map_err(|e| from_mhi(e, host.escalation(&e)))?;
            if self.backlog_n > BACKLOG {
                return Err(Invalid::NoRoom {
                    need: self.backlog_n,
                    have: BACKLOG,
                }
                .into());
            }
            if self.backlog_n == 0 {
                return Ok(Some(QmiRx::Nothing));
            }
        }
        let len = self.backlog[0];
        self.backlog.copy_within(1.., 0);
        self.backlog_n -= 1;
        let slot = self.dl_head;
        self.dl_head = (self.dl_head + 1) % self.slots;
        let off = slot as usize * self.slot;
        let len = (len as usize).min(self.slot);
        let (pkt, reply) = scratch.split_at_mut(scratch.len() / 2);
        if len > pkt.len() {
            return Err(Invalid::NoRoom {
                need: len,
                have: pkt.len(),
            }
            .into());
        }
        self.dl_pool.sync_for_cpu(off, len);
        self.dl_pool.read_bytes(off, &mut pkt[..len]);
        let d = self.client.on_packet(&pkt[..len], reply);
        self.queue_dl(b, host, slot)?;
        let d = d?;
        if d.reply > 0 {
            self.send(b, host, &reply[..d.reply])?;
        }
        let mut rx = d.rx;
        if let QmiRx::Indication { ind, msg_at } = rx {
            if ind == Indication::RequestMem {
                // ath11k_qmi_msg_mem_request_cb(): decoded now, acted on
                // by whoever waits for it.
                let m = Message::parse(&pkt[msg_at.0..msg_at.1]).map_err(Into::into);
                match m.and_then(|m| MemRequest::decode(&m)) {
                    Ok(m) => {
                        self.latch.mem = Some(m);
                        self.latch.set(ind);
                    }
                    Err(e) => rx = QmiRx::Dropped(Fault::Qmi(e)),
                }
            } else {
                self.latch.set(ind);
            }
        }
        if matches!(rx, QmiRx::Dropped(_)) {
            self.dropped = self.dropped.saturating_add(1);
        }
        Ok(Some(rx))
    }

    async fn wait<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize, T>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        what: Wait,
        bound: Bound,
        scratch: &mut [u8],
        mut want: impl FnMut(&mut Latch, Option<&QmiRx>) -> Option<T>,
    ) -> Result<T> {
        let mut w = Paced::start(hal, what, bound);
        loop {
            if let Some(t) = want(&mut self.latch, None) {
                return Ok(w.ready(t));
            }
            for _ in 0..BURST {
                let Some(rx) = self.poll(hal, host, scratch)? else {
                    break;
                };
                if let QmiRx::Dropped(why) = rx
                    && self.dropped == 1
                {
                    log!(hal, Warn, "dropped a packet from the firmware: {why}");
                }
                if let Some(t) = want(&mut self.latch, Some(&rx)) {
                    return Ok(w.ready(t));
                }
            }
            crate::link::gone_check(host.regs())?;
            w.not_yet_unread().await?;
        }
    }

    /// Wait for the QRTR `NEW_SERVER` of WLFW (`ath11k_qmi_ops_new_server()`).
    pub async fn wait_server<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<Address> {
        if let Some(a) = self.client.server() {
            return Ok(a);
        }
        self.wait(
            hal,
            host,
            Wait::QmiServer,
            bound,
            scratch,
            |_, rx| match rx {
                Some(QmiRx::ServerUp(a)) => Some(*a),
                _ => None,
            },
        )
        .await
    }

    /// Send one request (`encode` lays the QMI message for the transaction
    /// id it is given, into `scratch`) and wait for its response
    /// (`qmi_txn_wait()`). Returns the result pair and where the response
    /// message is in `scratch`.
    pub async fn request_raw<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        msg: u16,
        encode: impl FnOnce(&mut [u8], u16) -> ServiceResult<usize>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<(core::result::Result<(), (u16, u16)>, (usize, usize))> {
        let n = self.client.request(scratch, msg, encode)?;
        self.send(hal, host, &scratch[..n])?;
        let r = self
            .wait(
                hal,
                host,
                Wait::QmiResponse,
                bound,
                scratch,
                |_, rx| match rx {
                    Some(QmiRx::Response {
                        msg: m,
                        result,
                        msg_at,
                    }) if *m == msg => Some(Ok((*result, *msg_at))),
                    Some(QmiRx::BadResponse { msg: m, why }) if *m == msg => {
                        Some(Err((*why).into()))
                    }
                    _ => None,
                },
            )
            .await
            .and_then(|r| r);
        if r.is_err() {
            self.client.abandon();
        }
        r
    }

    /// [`request_raw`](Self::request_raw) with a failed result as
    /// [`Fault::QmiResult`]; returns where the response is in `scratch`.
    pub async fn request<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        msg: u16,
        encode: impl FnOnce(&mut [u8], u16) -> ServiceResult<usize>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<(usize, usize)> {
        let (r, at) = self
            .request_raw(hal, host, msg, encode, bound, scratch)
            .await?;
        r.map_err(|(result, error)| Fault::QmiResult { msg, result, error })?;
        Ok(at)
    }

    /// Wait for indication `ind` (consumed from the latch if it already
    /// came).
    pub async fn wait_indication<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        ind: Indication,
        what: Wait,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        self.wait(hal, host, what, bound, scratch, |l, _| {
            l.take(ind).then_some(())
        })
        .await
    }

    /// Wait for the first of `a` and `b`; returns which.
    pub async fn wait_either<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        (a, b): (Indication, Indication),
        what: Wait,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<Indication> {
        self.wait(hal, host, what, bound, scratch, |l, _| {
            if l.take(a) {
                Some(a)
            } else if l.take(b) {
                Some(b)
            } else {
                None
            }
        })
        .await
    }

    /// Wait for `QMI_WLFW_REQUEST_MEM_IND_V01` and take its request.
    pub async fn wait_mem_request<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<MemRequest> {
        self.wait(hal, host, Wait::MemRequest, bound, scratch, |l, _| {
            l.has(Indication::RequestMem)
                .then(|| l.take_mem())
                .flatten()
        })
        .await
    }

    /// Give the buffers back: UL ring, DL ring, UL pool, DL pool.
    pub fn into_buffers(self) -> (D, D, D, D) {
        (
            self.ul.into_buffer(),
            self.dl.into_buffer(),
            self.ul_pool,
            self.dl_pool,
        )
    }
}
