//! Dedicated low-latency MAP control channel.
//!
//! linux: rmnet_ctl_ipa.c ipa3_setup_apps_low_lat_prod_pipe,
//! ipa3_setup_apps_low_lat_cons_pipe and ipa3_rmnet_ctl_xmit.
//! Keep a power reference while posting or polling, and until all
//! transmit completions have retired. The caller owns any software
//! queue for commands waiting for power or a free descriptor.
use super::{Data, Delivery, overlap, range};
use crate::{
    Direction, Endpoint, Error, Fault, Invalid, Result, Tx, endpoint::Mode, error::engine,
};
use hw::{Barrier, ByteSource, DmaBuffer, Mmio};
use ipc::Packet;
use qcom_gsi::{ChannelKind, Code, Group, QueueState};

/// Direct command producer, bypassing routing and aggregation.
pub fn producer(group: u8, modem: u8) -> Endpoint {
    Endpoint {
        direction: Direction::Transmit(Tx::dma(modem)),
        ..Endpoint::uplink(group, true, None)
    }
}
/// Command producer of IPA 5.5. The routes of the modem take each command to
/// it, and `status` is the modem endpoint that hears of exceptions.
/// linux: the IPA_HW_v5_5 case of ipa3_setup_apps_low_lat_prod_pipe.
pub fn routed(group: u8, status: u8) -> Endpoint {
    Endpoint::uplink(group, true, Some(status))
}
/// One incoming QMAP command per receive descriptor.
pub fn consumer(group: u8) -> Endpoint {
    Endpoint::downlink(group, true, None)
}
fn validate(tx: Endpoint, rx: Endpoint, version: qcom_gsi::Version) -> Result<()> {
    let Direction::Transmit(out) = tx.direction else {
        return Err(Invalid::Direction.into());
    };
    let expected = match (version, out.mode) {
        (qcom_gsi::Version::V2_11, Mode::Dma(dest)) => producer(tx.group, dest),
        (qcom_gsi::Version::V5, Mode::Basic) => {
            routed(tx.group, out.status.ok_or(Invalid::Target)?)
        }
        _ => return Err(Invalid::Target.into()),
    };
    if tx != expected || rx != consumer(rx.group) {
        return Err(Invalid::Header.into());
    }
    Ok(())
}
fn slots<M: Mmio, D: DmaBuffer>(data: &Data<'_, '_, M, D>, kind: ChannelKind) -> Result<usize> {
    let q = data.queue();
    if q.state() != QueueState::Running || q.pending() != 0 {
        return Err(Invalid::State.into());
    }
    if q.channel(0).is_none_or(|c| c.kind != kind) {
        return Err(Invalid::Channel.into());
    }
    let n = data.buffers.len();
    if n > q.free(0).map_err(engine)? as usize || n > q.credits() as usize {
        return Err(Invalid::Capacity.into());
    }
    let mut limit = u16::MAX as usize;
    for slot in data.buffers.iter() {
        if slot.submitted() {
            return Err(Invalid::Busy.into());
        }
        limit = limit.min(slot.dma.len());
    }
    if limit < qmap::HEADER + qmap::control::BYTES {
        return Err(Invalid::Capacity.into());
    }
    Ok(limit)
}
fn command(src: &(impl ByteSource + ?Sized)) -> bool {
    qmap::Mode::Plain
        .parse(src)
        .and_then(qmap::control::Command::parse)
        .is_ok()
}
/// Borrow two running GSI groups and lend one [ipc::Packet] endpoint.
/// Use the same channel throughout low-latency control negotiation
/// and delivery. The link never modifies an outstanding TX slot or
/// publishes a partial RX command.
pub struct Link<'a, 'q, 'p, H, M, D> {
    h: &'a H,
    tx: &'a mut Data<'q, 'p, M, D>,
    rx: &'a mut Data<'q, 'p, M, D>,
    generation: Option<u64>,
    outgoing: usize,
    incoming: usize,
    cursor: usize,
    held: Option<Delivery>,
    skipping: bool,
}
impl<'a, 'q, 'p, H: Barrier, M: Mmio, D: DmaBuffer> Link<'a, 'q, 'p, H, M, D> {
    /// Bind dedicated, initially empty low-latency groups. Both pools
    /// must fit their rings. Post all receiver slots with one doorbell.
    /// As with other [Data] groups the caller reserves disjoint rings
    /// and backing buffers until release. On error the caller still owns
    /// both groups and must reclaim any staged work before retrying.
    pub fn new(
        h: &'a H,
        tx: &'a mut Data<'q, 'p, M, D>,
        rx: &'a mut Data<'q, 'p, M, D>,
    ) -> Result<Self> {
        let up = tx.pipe(0)?;
        let down = rx.pipe(0)?;
        if up.id == down.id || up.channel == down.channel {
            return Err(Invalid::Channel.into());
        }
        let version = tx.queue().version();
        if rx.queue().version() != version {
            return Err(crate::Unsupported::Gsi.into());
        }
        validate(up.local()?, down.local()?, version)?;
        let outgoing = slots(tx, ChannelKind::Transmit)?;
        let incoming = slots(rx, ChannelKind::Receive)?;
        for a in tx.buffers.iter() {
            let seg = range(&a.dma, 1, 1)?;
            rx.queue().check_range(seg).map_err(engine)?;
            for b in rx.buffers.iter() {
                if overlap(seg, range(&b.dma, 1, 1)?) {
                    return Err(Invalid::Segment.into());
                }
            }
        }
        for b in rx.buffers.iter() {
            tx.queue()
                .check_range(range(&b.dma, 1, 1)?)
                .map_err(engine)?;
        }
        for slot in 0..rx.buffers.len() {
            rx.stage(0, slot, incoming, true)?;
        }
        rx.publish(h, 0)?;
        Ok(Self {
            h,
            tx,
            rx,
            generation: None,
            outgoing,
            incoming,
            cursor: 0,
            held: None,
            skipping: false,
        })
    }
    /// Bind freshly started queues to an initialized modem. The returned
    /// [Packet] reports the modem generation throughout its lease.
    ///
    /// The host must retire this link and quiesce DMA when either modem
    /// service disappears. After [crate::modem::Link::reset], create a
    /// new lease only after a successful handshake. Replacing the modem
    /// controller itself requires resetting every client of its old link.
    pub fn for_modem<T: AsMut<[u8]>, R: AsMut<[u8]>, I: AsMut<[u8]>, O: AsMut<[u8]>>(
        h: &'a H,
        tx: &'a mut Data<'q, 'p, M, D>,
        rx: &'a mut Data<'q, 'p, M, D>,
        modem: &crate::modem::Link<T, R, I, O>,
    ) -> Result<Self> {
        use crate::modem::State;
        match modem.state() {
            State::Ready => {
                let mut link = Self::new(h, tx, rx)?;
                link.generation = Some(modem.generation());
                Ok(link)
            }
            State::Failed => Err(Error::Gone),
            _ => Err(Invalid::State.into()),
        }
    }
    /// Maximum wire bytes including the MAP and command headers.
    pub const fn limits(&self) -> (usize, usize) {
        (self.outgoing, self.incoming)
    }
    /// Number of submitted commands awaiting a completion. Reap to
    /// zero before deactivating the transmit client's clock vote.
    pub fn outstanding(&self) -> u32 {
        self.tx.queue().pending()
    }
    /// A retained command can be retried with a larger destination.
    pub const fn retained(&self) -> Option<usize> {
        match self.held {
            Some(d) => Some(d.length as usize),
            None => None,
        }
    }
    /// Borrow both queues in consumer-first order during IPA retention.
    /// Use only with the corresponding controller's suspend and resume.
    pub fn groups(&mut self) -> [Group<'_, 'q, M, D>; 2] {
        [self.rx.queue_mut().group(), self.tx.queue_mut().group()]
    }
    /// Retire one transmit descriptor. A terminal error is reported
    /// after reclamation. A new send also reaps one preceding command.
    pub fn reap(&mut self) -> Result<Option<Delivery>> {
        let done = self.tx.poll(self.h)?;
        if let Some(d) = done
            && !d.code.success()
        {
            return Err(Fault::Completion(d.code as u8).into());
        }
        Ok(done)
    }
    fn running(&self) -> Result<()> {
        if self.tx.queue().state() != QueueState::Running
            || self.rx.queue().state() != QueueState::Running
        {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn recycle(&mut self, d: Delivery) -> Result<()> {
        self.rx.stage(0, d.slot, self.incoming, true)?;
        self.rx.publish(self.h, 0)?;
        self.held = None;
        Ok(())
    }
}
impl<H: Barrier, M: Mmio, D: DmaBuffer> Packet for Link<'_, '_, '_, H, M, D> {
    type Error = Error;
    fn generation(&self) -> Option<u64> {
        self.generation
    }
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool> {
        self.running()?;
        if bytes.len() > self.outgoing {
            return Err(Invalid::Capacity.into());
        }
        if !command(bytes) {
            return Err(Invalid::Message.into());
        }
        self.reap()?;
        if !self.tx.available(self.cursor) {
            return Ok(false);
        }
        self.tx.send(self.h, 0, self.cursor, bytes)?;
        self.cursor = (self.cursor + 1) % self.tx.buffers.len();
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>> {
        self.running()?;
        for _ in 0..self.rx.buffers.len() {
            if self.held.is_some() {
                break;
            }
            let Some(d) = self.rx.poll(self.h)? else {
                return Ok(None);
            };
            let trailing = self.skipping;
            self.skipping = d.code == Code::Buffer;
            if trailing || self.skipping || !d.code.success() {
                self.recycle(d)?;
                if trailing {
                    continue;
                }
                return Err(Fault::Completion(d.code as u8).into());
            }
            if !command(&self.rx.frame(d.slot)?) {
                self.recycle(d)?;
                return Err(Fault::Report.into());
            }
            self.held = Some(d);
        }
        let Some(d) = self.held else {
            return Ok(None);
        };
        let n = usize::from(d.length);
        self.rx
            .frame(d.slot)?
            .read_into(0, dst.get_mut(..n).ok_or(Invalid::Capacity)?);
        self.recycle(d)?;
        Ok(Some(n))
    }
}
