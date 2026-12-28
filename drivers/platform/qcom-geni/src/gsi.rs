//! QUPv3 external GPI mode. linux: geni_se_select_gsi_mode,
//! geni_i2c_gsi_xfer and spi_gsi_transfer_one.
use crate::{
    Controller, Error, Fault, Invalid, Result, Unsupported,
    ctrl::read,
    regs::{
        SE_DMA_RX_IRQ_CLR, SE_DMA_TX_IRQ_CLR, SE_GENI_DMA_MODE_EN, SE_GENI_M_IRQ_CLEAR,
        SE_GENI_M_IRQ_EN, SE_GENI_S_IRQ_CLEAR, SE_GENI_S_IRQ_EN, SE_GENI_STATUS, SE_GSI_EVENT_EN,
        SE_IRQ_EN,
    },
    transfer::Transport,
};
use dma::gpi::{Engine, Progress, Request};
use hw::{Barrier, Hal, Kind, Mmio, error::BusError};

/// A firmware-owned channel pair. Set shared when several processors
/// arbitrate the serial engine through LOCK and UNLOCK descriptors.
pub struct Gsi<E> {
    engine: E,
    shared: bool,
    split: bool,
    started: bool,
}
impl<E> Gsi<E> {
    /// Bind an unstarted channel pair.
    pub const fn new(engine: E, shared: bool) -> Self {
        Self {
            engine,
            shared,
            split: false,
            started: false,
        }
    }
    /// Send I²C writes as memory in whole 16-byte units and immediates
    /// for the rest, for engines marked `qcom,split-tx-dma-tre`. The
    /// transmit mapping must be aligned to 16 bytes.
    #[must_use]
    pub fn split(mut self) -> Self {
        self.split = true;
        self
    }
    /// Recover the channel pair after shutdown.
    pub fn into_engine(self) -> E {
        self.engine
    }
}
fn provider(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        Kind::Unsupported => Unsupported::Dma.into(),
        Kind::Invalid => Invalid::Mapping.into(),
        kind => Fault::Provider(kind).into(),
    }
}
impl<M: Mmio, E: Engine> Transport<M> for Gsi<E> {
    const GSI: bool = true;
    fn shared(&self) -> bool {
        self.shared
    }
    fn split(&self) -> bool {
        self.split
    }
    async fn start<H: Hal + ?Sized>(&mut self, h: &H, c: &mut Controller<M>) -> Result<()> {
        if self.engine.protocol() as u8 != c.cfg.protocol.id() {
            return Err(Unsupported::Dma.into());
        }
        let m = &c.regs;
        let main = read(m, SE_GENI_M_IRQ_EN)?;
        let secondary = read(m, SE_GENI_S_IRQ_EN)?;
        let dma = read(m, SE_GENI_DMA_MODE_EN)?;
        let events = read(m, SE_GSI_EVENT_EN)?;
        self.started = true;
        // A shared engine already in GSI mode may be owned by a peer.
        if !self.shared || events & 15 != 15 || dma & 1 == 0 {
            m.write(SE_IRQ_EN, 0);
            m.write(SE_GENI_S_IRQ_EN, secondary & !1);
            m.write(SE_GENI_M_IRQ_EN, main & !0x4c00_0001);
            for r in [
                SE_GENI_M_IRQ_CLEAR,
                SE_GENI_S_IRQ_CLEAR,
                SE_DMA_TX_IRQ_CLR,
                SE_DMA_RX_IRQ_CLR,
            ] {
                m.write(r, u32::MAX);
            }
            m.write(SE_GENI_DMA_MODE_EN, dma | 1);
            m.write(SE_GSI_EVENT_EN, events | 15);
            read(m, SE_GENI_STATUS)?;
        }
        self.engine.start(h).await.map_err(provider)
    }
    #[inline]
    fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        _: &Controller<M>,
        req: Request,
    ) -> Result<()> {
        self.engine.submit(b, req).map_err(provider)
    }
    #[inline]
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B, _: &Controller<M>) -> Result<Progress> {
        self.engine.poll(b).map_err(provider)
    }
    async fn stop<H: Hal + ?Sized>(&mut self, h: &H, c: &mut Controller<M>) -> Result<()> {
        if self.started {
            c.release_lines()?;
            self.engine.stop(h).await.map_err(provider)?;
            if !self.shared {
                c.regs.write(SE_GSI_EVENT_EN, 0);
                c.regs.write(SE_GENI_DMA_MODE_EN, 0);
                c.stop(h).await?;
                read(&c.regs, SE_GENI_STATUS)?;
            }
            self.started = false;
        }
        Ok(())
    }
}
