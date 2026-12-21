//! One retained publication and response mailbox.
//!
//! linux: slim-msm-ngd.c ngd_get_tid, ngd_slim_rx and ngd_xferandwait_ack.
use crate::{
    Error, Fault, Frame, Invalid, Irq, Mailbox, Result, Timeouts, Wait, irq, regs::Interrupt,
    wire::Expected,
};
use hw::{Barrier, Hal, Mmio, wait::Paced};

const NOTICES: usize = 8;
#[derive(Debug)]
struct Pending {
    expected: Expected,
    status: u32,
    complete: bool,
    response: Option<Frame>,
}
impl Pending {
    const fn new(expected: Expected) -> Self {
        Self {
            expected,
            status: 0,
            complete: false,
            response: None,
        }
    }
    fn finished(&self) -> bool {
        self.complete
            && (self.status & irq::ERRORS != 0
                || self.expected == Expected::Sent
                || self.response.is_some())
    }
    fn result(self) -> Result<Option<Frame>> {
        if self.status & irq::ERRORS != 0 {
            return Err(Fault::Interrupt(self.status).into());
        }
        if let Some(f) = &self.response {
            self.expected.check(f)?;
        }
        Ok(self.response)
    }
}
#[derive(Default)]
pub(crate) struct Exchange {
    next: u8,
    request: Option<Pending>,
    pub(crate) capability: bool,
    notices: [Option<Frame>; NOTICES],
    head: usize,
    count: usize,
    pub(crate) lost: u32,
}
impl Exchange {
    pub(crate) fn clear(&mut self) {
        *self = Self {
            next: self.next,
            ..Self::default()
        };
    }
    pub(crate) fn tid(&mut self) -> u8 {
        self.next = self.next.wrapping_add(1).max(1);
        self.next
    }
    pub(crate) const fn pending(&self) -> bool {
        self.request.is_some()
    }
    pub(crate) fn begin(&mut self, expected: Expected) -> Result<()> {
        if self.request.is_some() {
            return Err(Invalid::Pending.into());
        }
        self.request = Some(Pending::new(expected));
        Ok(())
    }
    pub(crate) fn discard(&mut self) -> Result<()> {
        let p = self.request.as_ref().ok_or(Invalid::State)?;
        if !p.complete || p.finished() {
            return Err(Invalid::Pending.into());
        }
        self.request = None;
        Ok(())
    }
    pub(crate) fn notice(&mut self) -> Option<Frame> {
        if self.count == 0 {
            return None;
        }
        let item = self.notices[self.head].take();
        self.head = (self.head + 1) % NOTICES;
        self.count -= 1;
        item
    }
    fn receive(&mut self, frame: Frame) {
        if frame.capability() {
            self.capability = true;
            return;
        }
        if let Some(p) = &mut self.request
            && p.response.is_none()
            && p.expected.matches(&frame)
        {
            p.response = Some(frame);
            return;
        }
        if self.count == NOTICES {
            self.lost = self.lost.saturating_add(1);
            return;
        }
        self.notices[(self.head + self.count) % NOTICES] = Some(frame);
        self.count += 1;
    }
    pub(crate) fn on_irq<B: Barrier + ?Sized>(
        &mut self,
        q: &mut impl Mailbox,
        b: &B,
        irq: Irq,
    ) -> Result<()> {
        if let Some(p) = &mut self.request {
            p.status |= irq.status.0;
        } else if irq.status.0 & irq::ERRORS != 0 {
            return Err(Fault::Interrupt(irq.status.0).into());
        }
        if let Some(frame) = q.receive(b, irq.frame)? {
            self.receive(frame);
        }
        if let Some(p) = &mut self.request
            && !p.complete
        {
            let sent =
                Interrupt(p.status).is_set(Interrupt::TX_MSG_SENT) || p.status & irq::ERRORS != 0;
            p.complete = q.complete(b, sent)?;
        }
        Ok(())
    }
    pub(crate) fn step<B: Barrier + ?Sized>(
        &mut self,
        m: &impl Mmio,
        q: &mut impl Mailbox,
        b: &B,
    ) -> Result<Irq> {
        // Already consumed here. No idle capture generation may claim it.
        let snapshot = irq::take(m, 0)?;
        self.on_irq(q, b, snapshot)?;
        Ok(snapshot)
    }
    pub(crate) async fn finish<H: Hal + ?Sized>(
        &mut self,
        m: &impl Mmio,
        q: &mut impl Mailbox,
        h: &H,
        bounds: Timeouts,
    ) -> Result<Option<Frame>> {
        let mut tx = Paced::start(h, Wait::Transmit, bounds.tx);
        while !self.request.as_ref().ok_or(Invalid::State)?.complete {
            self.step(m, q, h)?;
            let pending = self.request.as_ref().ok_or(Invalid::State)?;
            if !pending.complete {
                tx.not_yet(pending.status).await?;
            }
        }
        tx.ready(());
        if !self.request.as_ref().ok_or(Invalid::State)?.finished() {
            let mut reply = Paced::start(h, Wait::Reply, bounds.reply);
            loop {
                self.step(m, q, h)?;
                let pending = self.request.as_ref().ok_or(Invalid::State)?;
                if pending.finished() {
                    reply.ready(());
                    break;
                }
                reply.not_yet(pending.status).await?;
            }
        }
        self.request
            .take()
            .ok_or(Error::Invalid(Invalid::State))?
            .result()
    }
}
