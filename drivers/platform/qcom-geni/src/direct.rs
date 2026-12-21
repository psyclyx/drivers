//! Integrated SE DMA. linux: geni_se_select_dma_mode,
//! geni_se_tx_dma_prep, geni_se_rx_dma_start and geni_i2c_irq.
use crate::{
    Controller, Error, Fault, Invalid, Protocol, Result, Wait,
    ctrl::read,
    io,
    regs::{
        GENI_SER_M_CLK_CFG, SE_DMA_DEBUG_REG0, SE_DMA_RX_ATTR, SE_DMA_RX_FSM_RST,
        SE_DMA_RX_IRQ_CLR, SE_DMA_RX_IRQ_EN_CLR, SE_DMA_RX_IRQ_EN_SET, SE_DMA_RX_IRQ_STAT,
        SE_DMA_RX_LEN, SE_DMA_RX_LEN_IN, SE_DMA_RX_PTR_H, SE_DMA_RX_PTR_L, SE_DMA_TX_ATTR,
        SE_DMA_TX_FSM_RST, SE_DMA_TX_IRQ_CLR, SE_DMA_TX_IRQ_EN_CLR, SE_DMA_TX_IRQ_EN_SET,
        SE_DMA_TX_IRQ_STAT, SE_DMA_TX_LEN, SE_DMA_TX_LEN_IN, SE_DMA_TX_PTR_H, SE_DMA_TX_PTR_L,
        SE_GENI_DMA_MODE_EN, SE_GENI_M_CMD0, SE_GENI_M_IRQ_CLEAR, SE_GENI_M_IRQ_EN,
        SE_GENI_M_IRQ_STATUS, SE_GENI_STATUS, SE_SPI_CPHA, SE_SPI_CPOL, SE_SPI_DEMUX_SEL,
        SE_SPI_RX_TRANS_LEN, SE_SPI_TX_TRANS_LEN,
    },
    transfer::Transport,
    wire,
};
use dma::gpi::{Completion, Operation, Progress, Request, Tx};
use hw::{Barrier, Fence, Field, Hal, Mmio, Segment, wait};
/// Integrated DMA state. A timeout leaves active directions set until reset.
#[derive(Debug, Default)]
pub struct SeDma {
    active: u8,
    done: u8,
}
impl SeDma {
    /// Idle data path.
    pub const fn new() -> Self {
        Self { active: 0, done: 0 }
    }
    fn publish(m: &impl Mmio, b: &(impl Barrier + ?Sized), rx: bool, s: Segment) {
        let (irq, lo, hi, attr, len) = if rx {
            (
                SE_DMA_RX_IRQ_EN_SET,
                SE_DMA_RX_PTR_L,
                SE_DMA_RX_PTR_H,
                SE_DMA_RX_ATTR,
                SE_DMA_RX_LEN,
            )
        } else {
            (
                SE_DMA_TX_IRQ_EN_SET,
                SE_DMA_TX_PTR_L,
                SE_DMA_TX_PTR_H,
                SE_DMA_TX_ATTR,
                SE_DMA_TX_LEN,
            )
        };
        m.write(irq, 7);
        m.write(lo, s.addr.0 as u32);
        m.write(hi, (s.addr.0 >> 32) as u32);
        m.write(attr, u32::from(!rx));
        b.fence(Fence::DmaWrite);
        m.write(len, s.len);
    }
    pub(crate) fn arm(&mut self, m: &impl Mmio, b: &(impl Barrier + ?Sized), rx: bool, s: Segment) {
        self.active |= if rx { 2 } else { 1 };
        Self::publish(m, b, rx, s);
    }
    pub(crate) fn complete(&mut self, rx: bool) {
        self.active &= if rx { !2 } else { !1 };
    }
    pub(crate) async fn reset<H: Hal + ?Sized, M: Mmio>(
        &mut self,
        h: &H,
        c: &Controller<M>,
    ) -> Result<()> {
        let m = &c.regs;
        self.active |= read(m, SE_DMA_DEBUG_REG0)? as u8 & 3;
        for (bit, reset, status, clear) in [
            (1, SE_DMA_TX_FSM_RST, SE_DMA_TX_IRQ_STAT, SE_DMA_TX_IRQ_CLR),
            (2, SE_DMA_RX_FSM_RST, SE_DMA_RX_IRQ_STAT, SE_DMA_RX_IRQ_CLR),
        ] {
            if self.active & bit != 0 {
                m.write(clear, 8);
                m.write(reset, 1);
                wait::bit(
                    h,
                    Wait::DmaReset,
                    m,
                    status,
                    Field::<u32>::bit(3),
                    true,
                    c.cfg.timeouts.cancel,
                )
                .await?;
                m.write(clear, u32::MAX);
                self.active &= !bit;
            }
        }
        self.done = 0;
        h.fence(Fence::Full);
        Ok(())
    }
}
fn valid(s: Segment) -> bool {
    s.len > 0 && s.len <= 0xff_ffff && s.addr.0.checked_add(u64::from(s.len)).is_some()
}
impl<M: Mmio> Transport<M> for SeDma {
    const GSI: bool = false;
    fn shared(&self) -> bool {
        false
    }
    async fn start<H: Hal + ?Sized>(&mut self, h: &H, c: &mut Controller<M>) -> Result<()> {
        c.start(h).await?;
        self.reset(h, c).await?;
        let m = &c.regs;
        let main = read(m, SE_GENI_M_IRQ_EN)?;
        m.write(SE_GENI_M_IRQ_EN, main & !0x4400_0001);
        m.write(SE_GENI_DMA_MODE_EN, 1);
        read(m, SE_GENI_STATUS)?;
        Ok(())
    }
    #[inline]
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        c: &Controller<M>,
        req: Request,
    ) -> Result<()> {
        if self.active != 0 {
            return Err(Invalid::State.into());
        }
        let Request::Transfer(transfer) = req else {
            return Err(Invalid::State.into());
        };
        let tx = match transfer.tx {
            Some(Tx::Buffer(s)) if valid(s) => Some(s),
            Some(_) => return Err(Invalid::Mapping.into()),
            None => None,
        };
        let rx = transfer.rx;
        if rx.is_some_and(|s| !valid(s)) {
            return Err(Invalid::Mapping.into());
        }
        let m = &c.regs;
        let cmd = match (c.cfg.protocol, transfer.operation) {
            (Protocol::I2c { .. }, Operation::I2c(config))
                if tx.is_some() != rx.is_some() && config.address < 128 =>
            {
                wire::i2c_command(config.address, rx.is_some(), config.stretch)
            }
            (Protocol::Spi, Operation::Spi(config))
                if config.select < 4
                    && config.bits == 8
                    && tx.is_some()
                    && tx.map(|s| s.len) == rx.map(|s| s.len) =>
            {
                let clk = wire::encode_clock(u32::from(transfer.clock.divider))
                    .ok_or(Error::Invalid(Invalid::Clock))?;
                m.write(GENI_SER_M_CLK_CFG, clk);
                m.write(SE_SPI_CPHA, u32::from(config.cpha));
                m.write(SE_SPI_CPOL, u32::from(config.cpol) << 2);
                m.write(SE_SPI_DEMUX_SEL, u32::from(config.select));
                3 << 27 | u32::from(config.fragment) << 2
            }
            _ => return Err(Invalid::State.into()),
        };
        for r in [SE_GENI_M_IRQ_CLEAR, SE_DMA_TX_IRQ_CLR, SE_DMA_RX_IRQ_CLR] {
            m.write(r, u32::MAX);
        }
        if let Some(s) = tx {
            m.write(SE_SPI_TX_TRANS_LEN, s.len);
        }
        if let Some(s) = rx {
            m.write(SE_SPI_RX_TRANS_LEN, s.len);
        }
        self.done = 0;
        self.active = u8::from(tx.is_some()) | u8::from(rx.is_some()) << 1;
        m.write(SE_GENI_M_CMD0, cmd);
        if let Some(s) = rx {
            Self::publish(m, b, true, s);
        }
        if let Some(s) = tx {
            Self::publish(m, b, false, s);
        }
        Ok(())
    }
    #[inline]
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B, c: &Controller<M>) -> Result<Progress> {
        if self.active == 0 {
            return Ok(Progress::Pending);
        }
        let m = &c.regs;
        let main = read(m, SE_GENI_M_IRQ_STATUS)?;
        if main != 0 {
            m.write(SE_GENI_M_IRQ_CLEAR, main);
        }
        io::check_status(c.cfg.protocol, main)?;
        for (bit, status, clear) in [
            (1, SE_DMA_TX_IRQ_STAT, SE_DMA_TX_IRQ_CLR),
            (2, SE_DMA_RX_IRQ_STAT, SE_DMA_RX_IRQ_CLR),
        ] {
            if self.active & bit == 0 || self.done & bit != 0 {
                continue;
            }
            let irq = read(m, status)?;
            if irq == 0 {
                continue;
            }
            m.write(clear, irq);
            io::check_status(c.cfg.protocol, (irq & 0x7e0) << 4)?;
            if irq & 0x4004 != 0 {
                return Err(Fault::Dma(irq).into());
            }
            if irq & 1 != 0 {
                self.done |= bit;
            }
        }
        if self.done != self.active {
            return Ok(Progress::Pending);
        }
        b.fence(Fence::DmaRead);
        let tx = if self.done & 1 != 0 {
            read(m, SE_DMA_TX_LEN_IN)?
        } else {
            0
        };
        let rx = if self.done & 2 != 0 {
            read(m, SE_DMA_RX_LEN_IN)?
        } else {
            0
        };
        self.active = 0;
        Ok(Progress::Done(Completion {
            tx,
            rx,
            ..Completion::default()
        }))
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H, c: &mut Controller<M>) -> Result<()> {
        c.stop(h).await?;
        self.reset(h, c).await?;
        let m = &c.regs;
        m.write(SE_DMA_TX_IRQ_EN_CLR, u32::MAX);
        m.write(SE_DMA_RX_IRQ_EN_CLR, u32::MAX);
        m.write(SE_GENI_DMA_MODE_EN, 0);
        read(m, SE_GENI_STATUS)?;
        Ok(())
    }
}
