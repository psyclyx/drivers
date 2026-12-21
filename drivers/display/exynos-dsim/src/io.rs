//! SFR packet mode, BTA and packet-go batching. linux:
//! dsim_write_data, dsim_req_read_command and dsim_cmd_flush_locked.
use crate::{
    Controller, Error, Fault, Invalid, Result, State, Wait, read,
    regs::{
        CMD_CONFIG, CMD_LPDT, ERRORS, ESCMODE, FIFOCTRL, GO_ENABLE, GO_READY, INTSRC, PAYLOAD,
        PH_EMPTY, PKTHDR, PL_EMPTY, RX_DONE, RX_EMPTY, RXFIFO,
    },
    update,
};
use dsi::{Channel, Dsi, Header, Message, Response, ty};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait};
/// SFR payload FIFO size in bytes.
pub const MAX_PAYLOAD: usize = 2048;
/// Maximum response, after reserving one header word.
pub const MAX_READ: usize = 252;
/// Number of headers retained by packet-go.
pub const MAX_HEADERS: usize = 32;
const BAD: Error = Error::Invalid(Invalid::State);
const FIFO: Error = Error::Device(Fault::Fifo);
const TX_EMPTY: u32 = PH_EMPTY | PL_EMPTY;
const CMD_EVENTS: u32 = ERRORS | RX_DONE | (3 << 28) | (1 << 25) | (1 << 16);
#[derive(Clone, Copy)]
pub(crate) struct Batch {
    pub(crate) count: usize,
    payload: usize,
    lp: bool,
    reply: Option<(Channel, bool, usize)>,
}
impl Batch {
    pub(crate) const EMPTY: Self = Self {
        count: 0,
        payload: 0,
        lp: false,
        reply: None,
    };
    fn accepts(self, msg: Message<'_>, header: Header) -> bool {
        self.count == 0
            || (!msg.read()
                && !msg.flags.ack
                && msg.flags.lp == self.lp
                && self.count < MAX_HEADERS
                && self.payload + header.payload().next_multiple_of(4) <= MAX_PAYLOAD)
    }
}
/// Host action after a submit attempt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Submit {
    /// Previous batch requires release, retry this packet after completion.
    Flush,
    /// Packet accepted into a packet-go batch.
    Held,
    /// Packet or batch released to hardware, call poll.
    Started,
}

/// Pack a partial or complete FIFO word with zero padding.
#[inline]
pub fn payload_word(bytes: &[u8]) -> u32 {
    let mut b = [0; 4];
    let n = bytes.len().min(4);
    b[..n].copy_from_slice(&bytes[..n]);
    u32::from_le_bytes(b)
}
fn check(msg: Message<'_>, limit: usize) -> Result<Header> {
    let hdr = msg
        .header(limit)
        .map_err(|e| Error::Invalid(Invalid::Message(e)))?;
    if hdr.payload() > MAX_PAYLOAD || limit > MAX_READ {
        return Err(Error::Invalid(Invalid::Length));
    }
    if msg.flags.ack && !msg.flags.last {
        return Err(Error::Invalid(Invalid::Batch));
    }
    Ok(hdr)
}
impl<M: Mmio, P: Mmio, B: Mmio, S: Mmio> Controller<M, P, B, S> {
    /// Number of retained headers and aligned payload bytes.
    pub const fn pending(&self) -> (usize, usize) {
        (self.batch.count, self.batch.payload)
    }
    /// Stage a complete packet without retaining the buffer. When this
    /// returns [Submit::Flush], the new packet has not been queued.
    #[inline]
    pub fn submit(&mut self, msg: Message<'_>, limit: usize) -> Result<Submit> {
        if self.state != State::Running {
            return Err(BAD);
        }
        if self.inflight || self.hop_pending.is_some() {
            return Err(Error::Invalid(Invalid::Busy));
        }
        let hdr = check(msg, limit)?;
        if !self.batch.accepts(msg, hdr) {
            return Ok(Submit::Flush);
        }
        let m = &self.m;
        let bta = msg.read() || msg.flags.ack;
        let prior = read(m, INTSRC)?;
        if prior & ERRORS != 0 {
            return Err(Error::Device(Fault::Transfer(prior & ERRORS)));
        }
        if self.batch.count == 0 {
            if read(m, FIFOCTRL)? & (TX_EMPTY | RX_EMPTY) != (TX_EMPTY | RX_EMPTY) {
                return Err(FIFO);
            }
            m.write(INTSRC, CMD_EVENTS);
            update(
                m,
                ESCMODE,
                CMD_LPDT,
                if msg.flags.lp { CMD_LPDT } else { 0 },
            )?;
            self.batch.lp = msg.flags.lp;
            if !msg.flags.last {
                update(m, CMD_CONFIG, GO_ENABLE | GO_READY, GO_ENABLE)?;
            }
        }
        if bta {
            self.batch.reply = Some((msg.channel, msg.kind == ty::DCS_READ, limit));
            if msg.read() {
                let size = u16::try_from(limit).map_err(|_| Error::Invalid(Invalid::Length))?;
                let set = Header {
                    id: msg.channel.index() << 6 | ty::MAX_RETURN,
                    data: size.to_le_bytes(),
                    long: false,
                };
                m.write(PKTHDR, set.word());
                self.batch.count += 1;
            }
        }
        if hdr.long {
            for bytes in msg.bytes.chunks(4) {
                m.write(PAYLOAD, payload_word(bytes));
            }
            self.batch.payload += hdr.payload().next_multiple_of(4);
        }
        m.write(PKTHDR, hdr.word() | u32::from(bta) << 24);
        self.batch.count += 1;
        if !msg.flags.last
            && self.batch.count < MAX_HEADERS
            && self.batch.payload <= MAX_PAYLOAD * 3 / 4
        {
            return Ok(Submit::Held);
        }
        self.release()?;
        Ok(Submit::Started)
    }
    /// Release a partial batch for transmission.
    pub fn release(&mut self) -> Result<()> {
        if self.state != State::Running || self.inflight || self.batch.count == 0 {
            return Err(BAD);
        }
        let control = read(&self.m, CMD_CONFIG)?;
        if control & GO_ENABLE != 0 {
            self.m.write(CMD_CONFIG, control | GO_READY);
        }
        self.inflight = true;
        Ok(())
    }
    fn receive(&self, vc: Channel, dcs: bool, limit: usize, out: &mut [u8]) -> Result<usize> {
        let m = &self.m;
        if read(m, FIFOCTRL)? & RX_EMPTY != 0 {
            return Err(FIFO);
        }
        let raw = m.read(RXFIFO);
        let mut status = read(m, FIFOCTRL)?;
        let reply =
            Response::decode(raw, vc, dcs).map_err(|e| Error::Device(Fault::Response(e)))?;
        let count = match reply {
            Response::Ack | Response::End if limit == 0 => 0,
            Response::Short(bytes, n) if usize::from(n) <= limit => {
                let len = usize::from(n);
                out[..len].copy_from_slice(&bytes[..len]);
                len
            }
            Response::Long(n) if n > 0 && usize::from(n) <= limit => {
                for chunk in out[..usize::from(n)].chunks_mut(4) {
                    if status & RX_EMPTY != 0 {
                        return Err(FIFO);
                    }
                    let word = m.read(RXFIFO);
                    status = read(m, FIFOCTRL)?;
                    chunk.copy_from_slice(&word.to_le_bytes()[..chunk.len()]);
                }
                usize::from(n)
            }
            _ => return Err(FIFO),
        };
        if status & RX_EMPTY == 0 {
            return Err(FIFO);
        }
        Ok(count)
    }
    /// Poll a previously released batch. The destination may be larger
    /// than the submitted receive limit. An undersized buffer is retryable.
    #[inline]
    pub fn poll(&mut self, out: &mut [u8]) -> Result<Option<usize>> {
        if self.state != State::Running || !self.inflight {
            return Err(BAD);
        }
        let m = &self.m;
        let status = read(m, INTSRC)?;
        if status & ERRORS != 0 {
            return Err(Error::Device(Fault::Transfer(status & ERRORS)));
        }
        if read(m, FIFOCTRL)? & TX_EMPTY != TX_EMPTY {
            return Ok(None);
        }
        let n = if let Some((vc, dcs, limit)) = self.batch.reply {
            if status & RX_DONE == 0 {
                return Ok(None);
            }
            if limit > out.len() {
                return Err(Error::Invalid(Invalid::Length));
            }
            self.receive(vc, dcs, limit, out)?
        } else {
            0
        };
        m.write(INTSRC, status & CMD_EVENTS);
        update(m, CMD_CONFIG, GO_ENABLE | GO_READY, 0)?;
        self.batch = Batch::EMPTY;
        self.inflight = false;
        Ok(Some(n))
    }
    /// Wait for completion of a released batch. Failed commands require
    /// [Controller::recover] before the next transfer.
    pub async fn complete(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        out: &mut [u8],
    ) -> Result<usize> {
        if !self.inflight || self.state != State::Running {
            return Err(BAD);
        }
        if self
            .batch
            .reply
            .is_some_and(|(_, _, limit)| limit > out.len())
        {
            return Err(Error::Invalid(Invalid::Length));
        }
        let (label, bound) = if self.batch.reply.is_some() {
            (Wait::Rx, self.cfg.timeouts.read)
        } else {
            (Wait::Tx, self.cfg.timeouts.write)
        };
        let result = match wait::until(h, label, bound, || self.poll(out).transpose()).await {
            Ok(r) => r,
            Err(e) => Err(e.into()),
        };
        if result.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        result
    }
    /// Send any held writes. Reads require an explicit destination.
    pub async fn flush(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(BAD);
        }
        if self.batch.count != 0 {
            if !self.inflight {
                self.release()?;
            }
            self.complete(h, &mut []).await?;
        }
        Ok(())
    }
}
impl<M: Mmio, P: Mmio, B: Mmio, S: Mmio> Dsi for Controller<M, P, B, S> {
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Message<'_>,
        rx: &mut [u8],
    ) -> Result<usize> {
        let mut action = self.submit(msg, rx.len())?;
        if action == Submit::Flush {
            self.flush(h).await?;
            action = self.submit(msg, rx.len())?;
        }
        match action {
            Submit::Started => self.complete(h, rx).await,
            Submit::Held => Ok(0),
            Submit::Flush => Err(Error::Invalid(Invalid::Batch)),
        }
    }
}
