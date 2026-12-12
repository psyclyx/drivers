//! The WLFW QMI client on the MHI `IPCR` channels (`ath11k_qmi_*` over
//! `net/qrtr/mhi.c`): [`QmiLink`] owns the two channels, a pool of uplink
//! and downlink slots, and the [`QmiClient`]. Sync primitives
//! ([`QmiLink::send`], [`QmiLink::poll`]) under `async` wrappers
//! ([`QmiLink::wait_server`], [`QmiLink::request`],
//! [`QmiLink::wait_indication`]); the MHI host comes with each call.

use hw::wait::{Bound, Paced};
use hw::{Barrier, DmaBuffer, Hal, Mmio, Segment};
use mhi::{Channel, Host, TreFlags};

use crate::error::{Invalid, Result, Wait, from_mhi};
use crate::mhi_cfg::{IPCR_DL, IPCR_UL};
use crate::qmi::{QmiClient, QmiRx};
use crate::wire::qmi::{Indication, QmiError};
use crate::wire::qrtr::Addr;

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
    client: QmiClient,
}

/// `max(QMI messages bring-up exchanges)`: one slot holds a whole QRTR
/// packet (`buf_len` 8192 on QCA6390; WLAN_CFG is under 1 KiB).
pub const SLOT: usize = 2048;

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
            client: QmiClient::new(service_ins_id),
        })
    }

    /// The client.
    pub const fn client(&self) -> &QmiClient {
        &self.client
    }

    /// The WLFW server, once announced.
    pub const fn server(&self) -> Option<Addr> {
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
        self.ul_next = 0;
        self.dl_head = 0;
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

    /// One completion from the data event ring: an uplink buffer done, or
    /// a downlink packet digested by the client (its replies sent, its
    /// slot re-queued). `None`: nothing new.
    pub fn poll<B: Barrier + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        b: &B,
        host: &mut Host<M, D2, E>,
        scratch: &mut [u8],
    ) -> Result<Option<QmiRx>> {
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
        let mut lens = [0u32; 4];
        let mut n = 0;
        host.complete(b, &mut self.dl, &t, |x| {
            if n < lens.len() {
                lens[n] = x.len;
            }
            n += 1;
        })
        .map_err(|e| from_mhi(e, host.escalation(&e)))?;
        let mut out = QmiRx::Nothing;
        for &len in lens.iter().take(n.min(lens.len())) {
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
            let rx = self.client.on_packet(&pkt[..len], reply);
            self.queue_dl(b, host, slot)?;
            match rx? {
                QmiRx::Reply(r) => {
                    let mut tmp = [0u8; 64];
                    let r = r.min(tmp.len());
                    tmp[..r].copy_from_slice(&reply[..r]);
                    self.send(b, host, &tmp[..r])?;
                }
                other => out = other,
            }
        }
        Ok(Some(out))
    }

    async fn wait<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize, T>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        what: Wait,
        bound: Bound,
        scratch: &mut [u8],
        mut want: impl FnMut(&QmiRx) -> Option<T>,
    ) -> Result<T> {
        let mut w = Paced::start(hal, what, bound);
        loop {
            while let Some(rx) = self.poll(hal, host, scratch)? {
                if let Some(t) = want(&rx) {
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
    ) -> Result<Addr> {
        if let Some(a) = self.client.server() {
            return Ok(a);
        }
        self.wait(hal, host, Wait::QmiServer, bound, scratch, |rx| match rx {
            QmiRx::ServerUp(a) => Some(*a),
            _ => None,
        })
        .await
    }

    /// Send one request (`encode` lays the QMI message for the transaction
    /// id it is given) and wait for its response (`qmi_txn_wait()`). A
    /// failed result is [`crate::Fault::QmiResult`].
    pub async fn request<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        msg: u16,
        encode: impl FnOnce(&mut [u8], u16) -> core::result::Result<usize, QmiError>,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        let mut pkt = [0u8; SLOT];
        let n = self.client.request(&mut pkt, msg, encode)?;
        self.send(hal, host, &pkt[..n])?;
        let r = self
            .wait(
                hal,
                host,
                Wait::QmiResponse,
                bound,
                scratch,
                |rx| match rx {
                    QmiRx::Response { msg: m, result } if *m == msg => Some(*result),
                    _ => None,
                },
            )
            .await;
        if r.is_err() {
            self.client.abandon();
        }
        QmiClient::check(msg, r?)
    }

    /// Wait for indication `ind`.
    pub async fn wait_indication<H: Hal + ?Sized, M: Mmio, D2: DmaBuffer, const E: usize>(
        &mut self,
        hal: &H,
        host: &mut Host<M, D2, E>,
        ind: Indication,
        what: Wait,
        bound: Bound,
        scratch: &mut [u8],
    ) -> Result<()> {
        self.wait(hal, host, what, bound, scratch, |rx| match rx {
            QmiRx::Indication(i) if *i == ind => Some(()),
            _ => None,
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
