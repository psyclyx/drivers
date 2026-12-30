//! IRQ service and the non-blocking UART interface.
use super::{DmaPort, LINE, PARITY, SECONDARY, Source, completion};
use crate::{
    Error, Fault, Invalid, Result, State, Wait,
    ctrl::read,
    regs::{
        SE_DMA_RX_IRQ_CLR, SE_DMA_RX_IRQ_STAT, SE_DMA_RX_LEN_IN, SE_DMA_TX_IRQ_CLR,
        SE_DMA_TX_IRQ_STAT, SE_DMA_TX_LEN_IN, SE_GENI_M_CMD0, SE_GENI_M_IRQ_CLEAR,
        SE_GENI_M_IRQ_STATUS, SE_GENI_S_IRQ_CLEAR, SE_GENI_S_IRQ_STATUS, SE_GENI_STATUS,
        SE_UART_TX_TRANS_LEN,
    },
};
use ::uart::{Line, Uart};
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, lifecycle::enter};

impl<M: Mmio, B: Hal + ?Sized, D: DmaBuffer, C> DmaPort<'_, M, B, D, C> {
    /// Bytes already completed. Call `service` to sample the device first.
    pub fn available(&self) -> usize {
        self.ready - self.offset + self.queued + usize::from(self.prefix.is_some())
    }

    // Move an entire completed mapping to the reader without copying.
    // Stop posting when both belong to the reader.
    pub(super) fn rotate(&mut self) {
        core::mem::swap(&mut self.spare, &mut self.data.rx);
        self.swapped = !self.swapped;
        self.ready = core::mem::take(&mut self.queued);
        self.offset = 0;
    }
    fn advance(&mut self) -> Result<()> {
        if self.ready != self.offset || self.queued == 0 {
            return Ok(());
        }
        self.rotate();
        if self.deferred {
            self.listen()?;
            return self.engine.apply_flow(self.line);
        }
        self.arm_rx()
    }
    /// Linux counts character errors and breaks and goes on. A peer that
    /// gains or loses power on a live line causes some.
    pub(super) fn line_state(&self, status: u32) {
        if status & LINE != 0 {
            // linux: msm_geni_serial_handle_dma_rx's caller, icount only
            hw::ignore(
                self.dma,
                Wait::Line,
                Err::<(), _>(Error::from(Fault::Line(status))),
            );
        }
    }
    /// Drop the burst after a parity error, as Linux does.
    fn rx_done(&mut self, count: u32, drop: bool) -> Result<()> {
        let n = completion(count, self.data.rx.len())?;
        if self.queued != 0 {
            return Err(Fault::Count.into());
        }
        self.io.complete(true);
        if n == 0 || drop {
            return self.arm_rx();
        }
        self.dma.fence(Fence::DmaRead);
        self.queued = n;
        self.advance()
    }
    fn sample(&mut self) -> Result<bool> {
        let m = &self.engine.regs;
        let main = read(m, SE_GENI_M_IRQ_STATUS)?;
        let secondary = read(m, SE_GENI_S_IRQ_STATUS)?;
        let tx = read(m, SE_DMA_TX_IRQ_STAT)?;
        let rx = read(m, SE_DMA_RX_IRQ_STAT)?;
        for (status, reg) in [
            (main, SE_GENI_M_IRQ_CLEAR),
            (secondary, SE_GENI_S_IRQ_CLEAR),
            (tx, SE_DMA_TX_IRQ_CLR),
            (rx, SE_DMA_RX_IRQ_CLR),
        ] {
            if status != 0 {
                m.write(reg, status);
            }
        }
        if main & 0x3000_003e != 0 {
            return Err(Fault::Command(main).into());
        }
        // Character errors are taken from the DMA status.
        if secondary & 0x0300_000e != 0 {
            return Err(Fault::Line(secondary).into());
        }
        // Address errors, sequencer cancellations and unexpected resets.
        if tx & 0x400c != 0 {
            return Err(Fault::Dma(tx).into());
        }
        if rx & 0x400c != 0 {
            return Err(Fault::Dma(rx).into());
        }
        self.line_state(rx);
        if tx & 1 != 0 {
            self.dma.fence(Fence::DmaRead);
            if self.tx == 0 || read(m, SE_DMA_TX_LEN_IN)? as usize != self.tx {
                return Err(Fault::Count.into());
            }
            self.io.complete(false);
            self.tx = 0;
        }
        if rx & 3 != 0 {
            let n = read(m, SE_DMA_RX_LEN_IN)?;
            self.rx_done(n, rx & PARITY != 0)?;
        }
        let status = read(&self.engine.regs, SE_GENI_STATUS)?;
        if status & SECONDARY == 0 && !self.deferred {
            return Err(Fault::Command(status).into());
        }
        Ok(self.tx == 0 && status & 1 == 0)
    }
    /// Service all four interrupt sources and return whether TX has
    /// drained. Reads and writes also call this. After a hardware error
    /// stop before reuse, even if the peer has already seen output.
    pub fn service(&mut self) -> Result<bool> {
        self.running()?;
        let r = self.sample();
        if r.is_err() {
            enter(self.dma, &mut self.state, State::Failed);
        }
        r
    }
    fn output(&mut self, src: &[u8]) -> Result<usize> {
        if !self.service()? || src.is_empty() {
            return Ok(0);
        }
        let n = src.len().min(self.data.tx.len()).min(0xff_ffff);
        self.data.tx.write_bytes(0, &src[..n]);
        let s = self.data.source(n).map_err(|_| Invalid::Mapping)?;
        let m = &self.engine.regs;
        self.tx = n;
        m.write(SE_UART_TX_TRANS_LEN, s.len);
        m.write(SE_GENI_M_CMD0, 1 << 27);
        self.dma.fence(Fence::Full);
        self.io.arm(m, self.dma, false, s);
        self.service()?;
        Ok(n)
    }
    fn input(&mut self, dst: &mut [u8]) -> Result<usize> {
        self.service()?;
        let mut n = 0;
        if let Some(first) = dst.first_mut()
            && let Some(byte) = self.prefix.take()
        {
            *first = byte;
            n = 1;
        }
        while n < dst.len() && self.ready > self.offset {
            let len = (self.ready - self.offset).min(dst.len() - n);
            // The reader may resume after unrelated TX and RX submissions.
            self.spare.sync_for_cpu(self.offset, len);
            self.spare.read_bytes(self.offset, &mut dst[n..n + len]);
            n += len;
            self.offset += len;
            if let Err(e) = self.advance() {
                enter(self.dma, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        Ok(n)
    }
}

impl<M: Mmio, B: Hal + ?Sized, D: DmaBuffer, C: AsyncFnMut(u32) -> Option<Source>> Uart
    for DmaPort<'_, M, B, D, C>
{
    type Error = Error;
    async fn set_line<H: Sleep + Diag + ?Sized>(&mut self, h: &H, line: Line) -> Result<()> {
        self.change(h, line).await
    }
    fn read(&mut self, dst: &mut [u8]) -> Result<usize> {
        self.input(dst)
    }
    fn write(&mut self, src: &[u8]) -> Result<usize> {
        self.output(src)
    }
    fn tx_idle(&mut self) -> Result<bool> {
        self.service()
    }
}
