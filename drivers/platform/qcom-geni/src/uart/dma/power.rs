//! Baud, flow, and runtime suspend. Linux msm_geni_wakeup_isr counts
//! falling edges on a separate wake input while the SE is gated.
use super::{DmaPort, PARITY, Source, Timeouts, completion};
use crate::{
    Error, Fault, Invalid, Result, State, Wait,
    ctrl::read,
    regs::{
        SE_DMA_RX_IRQ_CLR, SE_DMA_RX_IRQ_STAT, SE_DMA_RX_LEN_IN, SE_GENI_S_CMD_CTRL_REG, SE_IRQ_EN,
    },
    transfer::Transport,
};
use ::uart::{Flow, Line};
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, lifecycle::enter, wait};

pub(super) struct Wake {
    byte: u8,
    edges: u8,
}
impl Wake {
    fn falling(&mut self) -> Option<u8> {
        if self.byte == 0 || self.edges >= 3 {
            return None;
        }
        self.edges += 1;
        (self.edges == 3).then_some(self.byte)
    }
}
impl<M: Mmio, B: Hal + ?Sized, D: DmaBuffer, C> DmaPort<'_, M, B, D, C> {
    async fn drain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.running()?;
        wait::until(
            h,
            Wait::Drain,
            self.engine.cfg.timeouts.drain,
            || match self.service() {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }
    // Enter with TX drained and the peer quiescent. CANCEL can flush
    // a final partial buffer. Keep it after any older completions.
    async fn pause(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.engine.hold(h, Timeouts::LINUX).await?;
        self.engine.regs.write(SE_IRQ_EN, 0);
        self.engine.idle(h, 12, SE_GENI_S_CMD_CTRL_REG).await?;
        let m = &self.engine.regs;
        let irq = read(m, SE_DMA_RX_IRQ_STAT)?;
        // With both slots complete LEN_IN still refers to the queued one.
        let count = if self.queued == 0 {
            read(m, SE_DMA_RX_LEN_IN)?
        } else {
            0
        };
        if irq & 4 != 0 {
            return Err(Fault::Dma(irq).into());
        }
        self.line_state(irq);
        let count = match completion(count, self.data.rx.len())? {
            _ if irq & PARITY != 0 => 0,
            count => count,
        };
        self.io.reset(self.dma, &self.engine).await?;
        self.engine.regs.write(SE_DMA_RX_IRQ_CLR, u32::MAX);
        if count > 0 {
            self.dma.fence(Fence::DmaRead);
            self.queued = count;
            if self.offset == self.ready {
                self.rotate();
            }
        }
        Ok(())
    }
    async fn apply(&mut self, h: &(impl Sleep + Diag + ?Sized), line: Line) -> Result<()>
    where
        C: AsyncFnMut(u32) -> Option<Source>,
    {
        if line.baud != self.line.baud {
            self.pause(h).await?;
            let source = (self.clock)(line.baud).await.ok_or(Invalid::Clock)?;
            self.engine.apply_clock(line, source)?;
            self.line = line;
            self.listen()?;
        } else if line.flow == Flow::Hold {
            self.engine.hold(h, Timeouts::LINUX).await?;
        }
        if self.deferred {
            // Keep the manual RFR override until the reader drains a slot.
            self.engine.regs.write(
                crate::regs::SE_UART_TX_TRANS_CFG,
                if line.flow == Flow::RtsCts { 0 } else { 2 },
            );
            read(&self.engine.regs, crate::regs::SE_UART_TX_TRANS_CFG)?;
        } else {
            self.engine.apply_flow(line)?;
        }
        self.line = line;
        Ok(())
    }
    pub(super) async fn change(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        line: Line,
    ) -> Result<()>
    where
        C: AsyncFnMut(u32) -> Option<Source>,
    {
        if !(300..=4_000_000).contains(&line.baud) {
            return Err(Invalid::Clock.into());
        }
        self.drain(h).await?;
        enter(h, &mut self.state, State::Busy);
        let r = self.apply(h, line).await;
        let next = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r
    }
    /// Stop with the peer quiet. Drain and retry on `Invalid::Pending`.
    /// A nonzero byte enables wake reconstruction on the third falling
    /// edge. Route the independent wake input after this returns.
    pub async fn suspend(&mut self, h: &(impl Sleep + Diag + ?Sized), wake_byte: u8) -> Result<()> {
        self.drain(h).await?;
        if self.available() != 0 {
            return Err(Invalid::Pending.into());
        }
        enter(h, &mut self.state, State::Handoff);
        let result = self.pause(h).await.and_then(|()| {
            if self.available() != 0 {
                self.listen()?;
                self.engine.apply_flow(self.line)?;
                return Err(Invalid::Pending.into());
            }
            Ok(())
        });
        if let Err(e) = result {
            let next = if e == Error::Invalid(Invalid::Pending) {
                State::Running
            } else {
                State::Failed
            };
            enter(h, &mut self.state, next);
            return Err(e);
        }
        if let Err(e) = self.io.stop(self.dma, &mut self.engine).await {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.clear();
        self.wake = Some(Wake {
            byte: wake_byte,
            edges: 0,
        });
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// Record one falling wake edge without accessing the gated SE.
    /// True requests resume and reserves exactly one byte before the
    /// first subsequent DMA burst. Mask the wake source before resume.
    pub fn wake_edge(&mut self) -> Result<bool> {
        if self.state != State::Stopped {
            return Err(Invalid::State.into());
        }
        if let Some(byte) = self.wake.as_mut().ok_or(Invalid::State)?.falling() {
            self.prefix = Some(byte);
            return Ok(true);
        }
        Ok(false)
    }
    /// Restore clocks and pins first. Re-arm receive DMA before
    /// releasing flow control and returning the saved wake byte.
    pub async fn resume(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Stopped || self.wake.is_none() {
            return Err(Invalid::State.into());
        }
        self.open(h).await?;
        self.wake = None;
        Ok(())
    }
}

#[cfg(kani)]
#[kani::proof]
fn serial_wake_edges() {
    let byte: u8 = kani::any();
    let mut wake = Wake { byte, edges: 0 };
    assert!(wake.falling().is_none());
    assert!(wake.falling().is_none());
    assert_eq!(wake.falling(), (byte != 0).then_some(byte));
    assert!(wake.falling().is_none());
    assert!(wake.edges == 3 || byte == 0);
    // One sleep cannot age a delivered prefix back into a fresh edge.
    let edges: u8 = kani::any();
    kani::assume(edges >= 3);
    wake.edges = edges;
    assert!(wake.falling().is_none() && wake.edges == edges);
}
