//! S3C64XX SPI over two leased DMA channels. linux: spi-s3c64xx.c,
//! prepare_dma(), enable_datapath(), wait_for_xfer() and flush_fifo().
use crate::secondary::{Route, Routed, Secondary};
use crate::{
    Controller, Error, Fault, Invalid, Protocol, Result, State, Wait,
    ctrl::read,
    regs::{
        S3C64XX_SPI_CH_CFG, S3C64XX_SPI_CH_RXCH_ON, S3C64XX_SPI_CH_TXCH_ON, S3C64XX_SPI_FB_CLK,
        S3C64XX_SPI_FIFO_ERRORS, S3C64XX_SPI_MODE_4BURST, S3C64XX_SPI_MODE_CFG,
        S3C64XX_SPI_MODE_RXDMA_ON, S3C64XX_SPI_MODE_TXDMA_ON, S3C64XX_SPI_PACKET_CNT,
        S3C64XX_SPI_PACKET_CNT_EN, S3C64XX_SPI_RX_DATA, S3C64XX_SPI_SLAVE_SEL,
        S3C64XX_SPI_ST_TX_DONE, S3C64XX_SPI_STATUS, S3C64XX_SPI_TX_DATA, USI_CON,
    },
    wire::{self, Packet},
};
use dma::{ChannelError, Direction, Finite, Payloads, Peripheral};
use hw::{
    Bound, BusAddr, Diag, DmaBuffer, Fence, Hal, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use spi::{Client, Select, Spi, Transfer, Word, WordCursor, Words};

/// Leases must name different, idle DMA channels. Both belong to the
/// same engine and stay reserved through the final stop.
#[derive(Debug, Clone, Copy)]
pub struct DmaConfig<I> {
    /// Address of the SPI controller on the DMA bus.
    pub base: BusAddr,
    /// Request for the TX FIFO.
    pub tx: I,
    /// Request for the RX FIFO.
    pub rx: I,
    /// Additional bound for TX-only transfers to leave the shifter.
    pub drain: Bound,
}
impl<I> DmaConfig<I> {
    /// linux: wait_for_xfer(), ten milliseconds to drain the transmitter.
    pub const fn new(base: BusAddr, tx: I, rx: I) -> Self {
        Self {
            base,
            tx,
            rx,
            drain: Bound::new(ms(10), us(2)),
        }
    }
}
/// SPI controller including the active DMA directions and their retained
/// mappings. The provider and user-facing HAL share a virtual clock.
/// Transfer cancellation is recovered by [Self::stop] followed by [Self::start].
pub struct DmaController<'a, M, E: Finite, B: ?Sized, D> {
    port: Controller<M>,
    cfg: DmaConfig<E::Id>,
    engine: E,
    dma: &'a B,
    data: Payloads<D>,
    active_tx: bool,
    active_rx: usize,
}
fn fault(e: impl ChannelError) -> Error {
    match e.kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Dma(k).into(),
    }
}
fn chunk<'a>(op: &'a mut Transfer<'_>, start: usize, len: usize) -> Transfer<'a> {
    let range = start..start + len;
    match op {
        Transfer::Write(src) => Transfer::Write(&src[range]),
        Transfer::Read(dst, pad) => Transfer::Read(&mut dst[range], *pad),
        Transfer::Duplex(src, dst) => Transfer::Duplex(&src[range.clone()], &mut dst[range]),
    }
}
fn fifo_status(m: &impl Mmio) -> Result<u32> {
    let status = read(m, S3C64XX_SPI_STATUS)?;
    if status & S3C64XX_SPI_FIFO_ERRORS != 0 {
        return Err(Fault::Fifo(status).into());
    }
    Ok(status)
}
impl<'a, M: Mmio, E: Finite, B: Hal + ?Sized, D: DmaBuffer> DmaController<'a, M, E, B, D> {
    /// Bind a programmed-I/O port, DMA provider and two aligned staging
    /// buffers. A short buffer limits packet size. At least one four-byte
    /// word must fit. No register accesses.
    pub fn new(
        port: Controller<M>,
        engine: E,
        dma: &'a B,
        data: Payloads<D>,
        cfg: DmaConfig<E::Id>,
    ) -> Result<Self> {
        if !matches!(port.cfg.protocol, Protocol::Spi { .. })
            || !matches!(
                port.state,
                State::Attached | State::Stopped | State::Running
            )
        {
            return Err(Invalid::State.into());
        }
        data.validate().map_err(|_| Invalid::Mapping)?;
        if cfg.tx == cfg.rx || data.capacity() < 4 || !cfg.base.is_aligned(4) {
            return Err(Invalid::Mapping.into());
        }
        let end = cfg
            .base
            .0
            .checked_add((S3C64XX_SPI_FB_CLK.offset + 4) as u64)
            .ok_or(Invalid::Mapping)?;
        for buf in [&data.tx, &data.rx] {
            let addr = buf.bus_addr();
            if !addr.is_aligned(4) || (addr.0 < end && addr.0 + buf.len() as u64 > cfg.base.0) {
                return Err(Invalid::Mapping.into());
            }
        }
        Ok(Self {
            port,
            cfg,
            engine,
            dma,
            data,
            active_tx: false,
            active_rx: 0,
        })
    }
    /// Controller lifecycle, including retained state on cancellation.
    #[must_use]
    pub const fn state(&self) -> State {
        self.port.state
    }
    /// The channel may still access a buffer. Stop before releasing it.
    #[must_use]
    pub const fn active(&self) -> bool {
        self.active_tx || self.active_rx != 0
    }
    /// Return the buffers, channel provider and original controller after
    /// successful stop, or after external DMA isolation on permanent loss.
    pub fn into_buffers(self) -> (Payloads<D>, E, Controller<M>) {
        (self.data, self.engine, self.port)
    }
    /// Borrow both DMA channels and the port for a distinct externally
    /// selected client. See [`Controller::secondary`].
    pub fn secondary(&mut self, cs: u8) -> Result<Secondary<'_, Self>> {
        Secondary::new(self, self.port.state, self.port.cfg.protocol, cs)
    }
    /// Select SPI in the shared system register before starting.
    pub fn select(&mut self, sysreg: &impl Mmio, offset: usize) -> Result<()> {
        self.port.select(sysreg, offset)
    }
    fn available(&self) -> Result<()> {
        if self.active()
            || !self.engine.idle(self.cfg.tx).map_err(fault)?
            || !self.engine.idle(self.cfg.rx).map_err(fault)?
        {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    /// Release the port reset after reserving both channels.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state(), State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.available()?;
        self.port.start(h).await
    }
    // Mark a lease *before* the first suspension. Even a cancelled or
    // rejected launch has to be quiesced before its memory is reusable.
    async fn submit(&mut self, packet: Packet, tx: bool, rx: bool) -> Result<()> {
        let len = packet.bytes as usize;
        let peripheral = |offset: usize| Peripheral {
            addr: self.cfg.base.offset(offset as u64),
            width: packet.width,
            burst: packet.burst,
        };
        if tx {
            let buf = self.data.source(len).map_err(|_| Invalid::Mapping)?;
            self.active_tx = true;
            self.engine
                .queue(
                    self.dma,
                    self.cfg.tx,
                    Direction::ToDevice,
                    peripheral(S3C64XX_SPI_TX_DATA.offset),
                    buf,
                )
                .await
                .map_err(fault)?;
        }
        if rx {
            let buf = self.data.target(len).map_err(|_| Invalid::Mapping)?;
            self.active_rx = len;
            self.engine
                .queue(
                    self.dma,
                    self.cfg.rx,
                    Direction::FromDevice,
                    peripheral(S3C64XX_SPI_RX_DATA.offset),
                    buf,
                )
                .await
                .map_err(fault)?;
        }
        Ok(())
    }
    async fn halt(&mut self) -> Result<()> {
        let mut result = Ok(());
        if self.active_tx {
            match self.engine.halt(self.dma, self.cfg.tx).await {
                Ok(()) => self.active_tx = false,
                Err(e) => result = Err(fault(e)),
            }
        }
        if self.active_rx != 0 {
            match self.engine.halt(self.dma, self.cfg.rx).await {
                Ok(()) => {
                    self.dma.fence(Fence::DmaRead);
                    self.data.rx.sync_for_cpu(0, self.active_rx);
                    self.active_rx = 0;
                }
                Err(e) if result.is_ok() || e.kind() == hw::Kind::Gone => result = Err(fault(e)),
                Err(e) => hw::ignore(self.dma, Wait::Dma, Err::<(), Error>(fault(e))), // linux: s3c64xx_spi_dma_stop, preserve the first error.
            }
        }
        result
    }
    /// Disable peripheral requests, stop *both* active leases, release
    /// chip select and reset the port. Retry on a provider stop failure.
    pub async fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if matches!(self.state(), State::Stopped | State::Attached) {
            enter(h, &mut self.port.state, State::Stopped);
            return Ok(());
        }
        enter(h, &mut self.port.state, State::Busy);
        self.disable(0, 0);
        self.port.regs.write(S3C64XX_SPI_SLAVE_SEL, 1);
        let halted = self.halt().await;
        self.port.stop(h);
        let result = halted.and_then(|()| read(&self.port.regs, USI_CON).map(|_| ()));
        if let Err(e) = result {
            enter(h, &mut self.port.state, State::Failed);
            return Err(e);
        }
        Ok(())
    }
    fn disable(&self, mode: u32, format: u32) {
        let m = &self.port.regs;
        m.write(S3C64XX_SPI_CH_CFG, mode);
        m.write(S3C64XX_SPI_PACKET_CNT, 0);
        m.write(S3C64XX_SPI_MODE_CFG, format);
    }

    fn feed(&mut self, op: &Transfer<'_>) -> (bool, bool) {
        match op {
            Transfer::Write(src) | Transfer::Duplex(src, _) => {
                self.data.tx.write_bytes(0, src);
                (true, matches!(op, Transfer::Duplex(..)))
            }
            // Receive-only hardware clocks zeros. Other idle patterns
            // require a companion TX channel.
            Transfer::Read(_, 0) => (false, true),
            Transfer::Read(dst, fill) => {
                let bytes = [*fill; 64];
                for at in (0..dst.len()).step_by(bytes.len()) {
                    let n = bytes.len().min(dst.len() - at);
                    self.data.tx.write_bytes(at, &bytes[..n]);
                }
                (true, true)
            }
        }
    }
    fn poll(&mut self, tx: &mut bool, rx: &mut bool) -> Result<bool> {
        fifo_status(&self.port.regs)?;
        if *tx && self.engine.poll(self.dma, self.cfg.tx).map_err(fault)? {
            *tx = false;
        }
        if *rx && self.engine.poll(self.dma, self.cfg.rx).map_err(fault)? {
            *rx = false;
        }
        Ok(!*tx && !*rx)
    }
    async fn drain<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<()> {
        wait::until(h, Wait::TxDone, self.cfg.drain, || {
            match fifo_status(&self.port.regs) {
                Ok(status) if status & S3C64XX_SPI_ST_TX_DONE != 0 && status & (0x7f << 6) == 0 => {
                    Some(Ok(()))
                }
                Ok(_) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await?
    }
    async fn dma_packet<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        word: Word,
        mode: u32,
        packet: Packet,
        op: Transfer<'_>,
    ) -> Result<()> {
        let (tx, rx) = self.feed(&op);
        let (format, _) = wire::spi_words(word);
        let mut cfg = format;
        if packet.burst == 4 {
            cfg |= S3C64XX_SPI_MODE_4BURST;
        }
        self.port.regs.write(S3C64XX_SPI_MODE_CFG, cfg);
        if rx {
            self.port.regs.write(
                S3C64XX_SPI_PACKET_CNT,
                u32::from(packet.words) | S3C64XX_SPI_PACKET_CNT_EN,
            );
        } else {
            self.port.regs.write(S3C64XX_SPI_PACKET_CNT, 0);
        }
        self.submit(packet, tx, rx).await?;
        let mut channel = mode;
        if tx {
            cfg |= S3C64XX_SPI_MODE_TXDMA_ON;
            channel |= S3C64XX_SPI_CH_TXCH_ON;
        }
        if rx {
            cfg |= S3C64XX_SPI_MODE_RXDMA_ON;
            channel |= S3C64XX_SPI_CH_RXCH_ON;
        }
        // Both programs and payload mappings are live before requests.
        self.dma.fence(Fence::DmaWrite);
        self.port.regs.write(S3C64XX_SPI_MODE_CFG, cfg);
        self.port.regs.write(S3C64XX_SPI_CH_CFG, channel);
        let bound =
            self.port
                .cfg
                .timeouts
                .for_bytes(packet.bytes, self.port.cfg.input_hz / 4, false);
        let (mut tx_pending, mut rx_pending) = (tx, rx);
        wait::until(h, Wait::Dma, bound, || {
            match self.poll(&mut tx_pending, &mut rx_pending) {
                Ok(true) => Some(Ok(())),
                Ok(false) => None,
                Err(e) => Some(Err(e)),
            }
        })
        .await??;
        if !rx {
            self.drain(h).await?;
        }
        self.disable(mode, format);
        self.halt().await?;
        fifo_status(&self.port.regs)?;
        if let Transfer::Read(dst, _) | Transfer::Duplex(_, dst) = op {
            self.data.rx.read_bytes(0, dst);
        }
        Ok(())
    }
    async fn message<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mode: u32,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> Result<()> {
        for op in ops {
            let total = op.checked_len().ok_or(Invalid::Length)?;
            let mut at = 0;
            while at < total {
                let packet = wire::packet(word, (total - at) / word.bytes(), self.data.capacity())
                    .ok_or(Invalid::Length)?;
                let part = chunk(op, at, packet.bytes as usize);
                if packet.burst == 0 {
                    let mut ops = [part];
                    let mut data = WordCursor::new(&mut ops, word).ok_or(Invalid::Length)?;
                    self.port
                        .fifo_packet(h, &mut data, mode, u32::from(packet.words))
                        .await?;
                } else {
                    self.dma_packet(h, word, mode, packet, part).await?;
                }
                at += packet.bytes as usize;
            }
        }
        Ok(())
    }
}
impl<M: Mmio, E: Finite, B: Hal + ?Sized, D: DmaBuffer> spi::external::Preflight
    for DmaController<'_, M, E, B, D>
{
    fn preflight(&mut self, client: Client, word: Word, bytes: usize) -> Result<()> {
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        self.available()?;
        self.port.preflight(client, word, bytes)
    }
}
impl<M: Mmio, E: Finite, B: Hal + ?Sized, D: DmaBuffer> Spi for DmaController<'_, M, E, B, D> {
    type Error = Error;
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<()>> {
        self.transfer_words(h, client, Word::Byte, ops)
    }
}
impl<M: Mmio, E: Finite, B: Hal + ?Sized, D: DmaBuffer> Select for DmaController<'_, M, E, B, D> {
    fn set_cs(&mut self, h: &(impl Diag + ?Sized), client: Client, asserted: bool) -> Result<()> {
        if self.active() {
            return Err(Invalid::State.into());
        }
        self.port.set_cs(h, client, asserted)
    }
}
impl<M: Mmio, E: Finite, B: Hal + ?Sized, D: DmaBuffer> Words for DmaController<'_, M, E, B, D> {
    fn transfer_words<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
    ) -> impl Future<Output = Result<()>> {
        self.routed(h, client, word, ops, Route::Native)
    }
}
impl<M: Mmio, E: Finite, B: Hal + ?Sized, D: DmaBuffer> Routed for DmaController<'_, M, E, B, D> {
    async fn routed<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: Client,
        word: Word,
        ops: &mut [Transfer<'_>],
        route: Route,
    ) -> Result<()> {
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        WordCursor::new(ops, word).ok_or(Invalid::Length)?;
        self.available()?;
        enter(h, &mut self.port.state, State::Busy);
        let mode = match self.port.begin_spi(h, word, client, route).await {
            Ok(v) => v,
            Err(e) => {
                enter(h, &mut self.port.state, State::Running);
                return Err(e);
            }
        };
        let result = self.message(h, mode, word, ops).await;
        let result = self.port.end_spi(word, route, result);
        if let Err(e) = result {
            if let Err(stop) = self.stop(h).await {
                return Err(if e == Error::Gone { e } else { stop });
            }
            if e != Error::Gone {
                self.start(h).await?;
            }
            return Err(e);
        }
        enter(h, &mut self.port.state, State::Running);
        Ok(())
    }
}
