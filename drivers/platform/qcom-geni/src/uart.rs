//! [`Uart`] over QUPv3 FIFO and high-speed DMA modes with optional clock retuning.
//!
//! The direct implementation uses the selected SE clock. Use
//! [`Controller::uart_with_clock`] when a peer changes speed beyond the
//! range of that clock's dividers. Keep the peer quiet over baud changes.
//! An interrupted reconfiguration leaves the controller busy until
//! restarted. Restore the last source first if a clock switch was interrupted.
//!
//! linux: msm_geni_serial.c, msm_geni_serial_set_termios,
//! msm_geni_serial_termios_cfg and msm_geni_serial_set_manual_flow.
mod dma;
use crate::{
    Controller, Error, Fault, Invalid, Irq, Protocol, Result, State,
    ctrl::read,
    regs::{
        GENI_SER_M_CLK_CFG, GENI_SER_S_CLK_CFG, SE_GENI_CLK_SEL, SE_GENI_M_CMD0,
        SE_GENI_M_IRQ_STATUS, SE_GENI_S_CMD_CTRL_REG, SE_GENI_S_CMD0, SE_GENI_S_IRQ_CLEAR,
        SE_GENI_S_IRQ_STATUS, SE_GENI_STATUS, SE_GENI_TX_FIFO, SE_UART_MANUAL_RFR,
        SE_UART_TX_TRANS_CFG, SE_UART_TX_TRANS_LEN,
    },
    wire,
};
use ::uart::{Flow, Line, Uart};
use core::time::Duration;
pub use dma::DmaPort;
use hw::{Diag, Mmio, Sleep, lifecycle::enter, time::us, wait};

/// Software flow-control timing.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Interval between overriding RFR and driving it inactive.
    pub override_delay: Duration,
}
impl Timeouts {
    /// linux: msm_geni_serial_set_manual_flow.
    pub const LINUX: Self = Self {
        override_delay: us(10),
    };
}

/// SE source clock supplied by the platform.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Source {
    /// Actual Hz before the serial divider.
    pub hz: u32,
    /// DFS index, zero when unused.
    pub index: u8,
}

impl Source {
    /// Select the lowest-error legal rate, preferring lower source rates
    /// on ties. Half-sampling firmware clocks sixteen times per bit.
    /// Reject deviations over two percent.
    #[must_use]
    pub fn select(available: &[Self], baud: u32) -> Option<Self> {
        available
            .iter()
            .copied()
            .filter_map(|src| {
                src.divider(baud)
                    .map(|(_, actual)| ((baud.abs_diff(actual), src.hz), src))
            })
            .min_by_key(|&(score, _)| score)
            .map(|(_, src)| src)
    }
    fn divider(self, baud: u32) -> Option<(u32, u32)> {
        if self.index > 7 || !(300..=4_000_000).contains(&baud) {
            return None;
        }
        let clk = wire::clock(self.hz, baud * 16)?;
        let actual = self.hz / (clk >> 4) / 16;
        Line::new(baud, Flow::RtsCts)
            .accepts(actual, 20_000)
            .then_some((clk, actual))
    }
}

/// Borrowed port that can change its input clock on baud transitions.
pub struct Port<'a, M, C> {
    engine: &'a mut Controller<M>,
    clock: C,
    timeouts: Timeouts,
}

impl Irq {
    /// Report secondary command failure, parity, framing, break or RX
    /// FIFO failure. Call alongside [`Controller::on_irq`] if IRQs are
    /// acknowledged by a separate handle during serial traffic.
    pub fn check_rx(self) -> Result<()> {
        if self.secondary & 0x0300_1e0e != 0 {
            return Err(Fault::Line(self.secondary).into());
        }
        Ok(())
    }
}

impl<M: Mmio> Controller<M> {
    /// Bind a platform clock vote. The callback takes the new baud
    /// after the receiver stops. Switch to a suitable clock and return
    /// the resulting rate and DFS index, or `None` on failure. A clock
    /// callback must provide its own timeout.
    pub fn uart_with_clock<C: AsyncFnMut(u32) -> Option<Source>>(
        &mut self,
        clock: C,
        timeouts: Timeouts,
    ) -> Result<Port<'_, M, C>> {
        self.uart()?;
        Ok(Port {
            engine: self,
            clock,
            timeouts,
        })
    }
    /// Current serial source for restoring the platform after power loss.
    pub const fn uart_source(&self) -> Source {
        Source {
            hz: self.cfg.source_hz,
            index: self.cfg.clock_index,
        }
    }

    fn check_tx(&self) -> Result<()> {
        let status = read(&self.regs, SE_GENI_M_IRQ_STATUS)?;
        if status & 0x3000_000e != 0 {
            return Err(Fault::Command(status).into());
        }
        Ok(())
    }

    async fn change_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
        clock: &mut impl AsyncFnMut(u32) -> Option<Source>,
        timeouts: Timeouts,
    ) -> Result<()> {
        self.uart()?;
        let Protocol::Uart { baud, .. } = self.cfg.protocol else {
            return Err(Invalid::State.into());
        };
        if !(300..=4_000_000).contains(&line.baud) {
            return Err(Invalid::Clock.into());
        }
        self.flush(h).await?;
        self.check_tx()?;
        let retune = baud != line.baud || self.uart_source().divider(line.baud).is_none();
        enter(h, &mut self.state, State::Busy);
        let r = self.apply_line(h, line, retune, clock, timeouts).await;
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r
    }
    async fn apply_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
        retune: bool,
        clock: &mut impl AsyncFnMut(u32) -> Option<Source>,
        timeouts: Timeouts,
    ) -> Result<()> {
        if retune || line.flow == Flow::Hold {
            self.hold(h, timeouts).await?;
        }
        if retune {
            self.idle(h, 12, SE_GENI_S_CMD_CTRL_REG).await?;
            let source = clock(line.baud).await.ok_or(Invalid::Clock)?;
            self.apply_clock(line, source)?;
            self.regs.write(SE_GENI_S_IRQ_CLEAR, u32::MAX);
            self.regs.write(SE_GENI_S_CMD0, (1 << 27) | (1 << 7));
        }
        self.apply_flow(line)
    }
    async fn hold(&self, h: &(impl Sleep + ?Sized), timeouts: Timeouts) -> Result<()> {
        // Deassert RFR before stopping RX. The firmware samples
        // override enable separately from the requested level.
        let m = &self.regs;
        m.write(SE_UART_MANUAL_RFR, 1 << 31);
        wait::delay(h, timeouts.override_delay).await;
        m.write(SE_UART_MANUAL_RFR, (1 << 31) | 2);
        read(m, SE_UART_MANUAL_RFR)?;
        Ok(())
    }
    fn apply_clock(&mut self, line: Line, source: Source) -> Result<()> {
        let (clk, _) = source.divider(line.baud).ok_or(Invalid::Clock)?;
        let m = &self.regs;
        m.write(SE_GENI_CLK_SEL, source.index.into());
        m.write(GENI_SER_M_CLK_CFG, clk);
        m.write(GENI_SER_S_CLK_CFG, clk);
        read(m, GENI_SER_M_CLK_CFG)?;
        self.cfg.source_hz = source.hz;
        self.cfg.clock_index = source.index;
        self.cfg.protocol = Protocol::Uart {
            baud: line.baud,
            flow: line.flow == Flow::RtsCts,
        };
        Ok(())
    }
    fn apply_flow(&mut self, line: Line) -> Result<()> {
        let m = &self.regs;
        m.write(
            SE_UART_TX_TRANS_CFG,
            if line.flow == Flow::RtsCts { 0 } else { 2 },
        );
        match line.flow {
            Flow::Ready => m.write(SE_UART_MANUAL_RFR, (1 << 31) | 1),
            Flow::RtsCts => m.write(SE_UART_MANUAL_RFR, 0),
            Flow::Hold => {}
        }
        read(m, SE_UART_MANUAL_RFR)?;
        self.cfg.protocol = Protocol::Uart {
            baud: line.baud,
            flow: line.flow == Flow::RtsCts,
        };
        Ok(())
    }
}

impl<M: Mmio> Uart for Controller<M> {
    type Error = Error;
    async fn set_line<H: Sleep + Diag + ?Sized>(&mut self, h: &H, line: Line) -> Result<()> {
        self.uart()?;
        let source = self.uart_source();
        source.divider(line.baud).ok_or(Invalid::Clock)?;
        self.change_line(
            h,
            line,
            &mut move |_| core::future::ready(Some(source)),
            Timeouts::LINUX,
        )
        .await
    }
    #[inline]
    fn write(&mut self, src: &[u8]) -> Result<usize> {
        self.uart()?;
        if src.is_empty() || !self.tx_idle()? {
            return Ok(0);
        }
        // linux: msm_geni_serial_handle_tx_fifo. This port programs
        // one vector per TX FIFO word, so one command can hold depth bytes.
        let n = src.len().min(usize::from(self.det.tx_depth));
        self.regs.write(SE_UART_TX_TRANS_LEN, n as u32);
        self.regs.write(SE_GENI_M_CMD0, 1 << 27);
        for &byte in &src[..n] {
            self.regs.write(SE_GENI_TX_FIFO, byte.into());
        }
        self.check_tx()?;
        Ok(n)
    }
    #[inline]
    fn read(&mut self, dst: &mut [u8]) -> Result<usize> {
        self.uart()?;
        let secondary = read(&self.regs, SE_GENI_S_IRQ_STATUS)?;
        if let Err(e) = (Irq { main: 0, secondary }).check_rx() {
            // Say it once. The bits stay until somebody clears them, and
            // what follows on the line may be fine.
            self.regs.write(SE_GENI_S_IRQ_CLEAR, secondary);
            return Err(e);
        }
        self.read_uart(dst)
    }
    #[inline]
    fn tx_idle(&mut self) -> Result<bool> {
        self.uart()?;
        self.check_tx()?;
        Ok(read(&self.regs, SE_GENI_STATUS)? & 1 == 0)
    }
}

impl<M: Mmio, C: AsyncFnMut(u32) -> Option<Source>> Uart for Port<'_, M, C> {
    type Error = Error;
    fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
    ) -> impl Future<Output = Result<()>> {
        self.engine
            .change_line(h, line, &mut self.clock, self.timeouts)
    }
    #[inline]
    fn write(&mut self, src: &[u8]) -> Result<usize> {
        self.engine.write(src)
    }
    #[inline]
    fn read(&mut self, dst: &mut [u8]) -> Result<usize> {
        self.engine.read(dst)
    }
    #[inline]
    fn tx_idle(&mut self) -> Result<bool> {
        self.engine.tx_idle()
    }
}
