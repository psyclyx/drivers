//! Shared bus transactions for external GPI and integrated SE DMA.
//! linux: geni_i2c_gsi_xfer, geni_i2c_xfer and spi_geni_transfer_one.
use crate::{
    Config, Controller, Detected, Error, Fault, Invalid, Protocol, Result, State, Unsupported,
    Wait, Wrapper, io,
};
use core::future::Future;
use dma::gpi::{self, Clock, Completion, Operation, Progress, Request, Split, Transfer, Tx};
use hw::{Barrier, Bound, Diag, DmaBuffer, Hal, Mmio, Sleep, lifecycle::enter, wait};
use i2c::{Adapter, Buf, Func, Msg};

pub use dma::Payloads;
/// DMA mode implementation. The adapter verifies all lengths, owns
/// staging memory and bounds the poll loop.
pub trait Transport<M: Mmio> {
    /// This mode can operate with the FIFO interface disabled.
    const GSI: bool;
    /// True when transactions must be bracketed with firmware locks.
    fn shared(&self) -> bool;
    /// True to send I²C writes as chained descriptors.
    fn split(&self) -> bool {
        false
    }
    /// Select mode and configure empty channels.
    fn start<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Controller<M>,
    ) -> impl Future<Output = Result<()>>;
    /// Issue a transfer or ownership request.
    fn submit<B: Barrier + ?Sized>(&mut self, b: &B, c: &Controller<M>, req: Request)
    -> Result<()>;
    /// Check for one hardware event.
    fn poll<B: Barrier + ?Sized>(&mut self, b: &B, c: &Controller<M>) -> Result<Progress>;
    /// Terminate active DMA. May be retried after cancellation.
    fn stop<H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Controller<M>,
    ) -> impl Future<Output = Result<()>>;
}
/// DMA-backed SPI or I²C adapter. One owner at a time. Keep the
/// payloads and transport pinned until stop succeeds. The DMA environment
/// supplies barriers, channel control and reset waits. Bus callers lend
/// their own clock and diagnostics for transaction deadlines.
pub struct DmaController<'a, M, T, B: ?Sized, D> {
    // The SE may be idle while a DMA reset is still outstanding.
    state: State,
    inner: Controller<M>,
    transport: T,
    dma: &'a B,
    data: Payloads<D>,
}
impl<'a, M: Mmio, T: Transport<M>, B: Hal + ?Sized, D: DmaBuffer> DmaController<'a, M, T, B, D> {
    /// Validate caller resources. No register access.
    pub fn new(regs: M, transport: T, dma: &'a B, data: Payloads<D>, cfg: Config) -> Result<Self> {
        if matches!(cfg.protocol, Protocol::Uart { .. }) {
            return Err(Unsupported::Dma.into());
        }
        data.validate().map_err(|_| Invalid::Mapping)?;
        let align = u64::from(Split::ALIGN);
        if transport.split() && !data.tx.bus_addr().is_aligned(align) {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self {
            state: State::Attached,
            inner: Controller::unprobed(regs, cfg)?,
            transport,
            dma,
            data,
        })
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Firmware and FIFO information, after identification.
    pub const fn detected(&self) -> Option<Detected> {
        if matches!(self.state, State::Attached) {
            None
        } else {
            Some(self.inner.det)
        }
    }
    /// Recover payload storage and the transport, including any DMA rings.
    pub fn into_buffers(self) -> (Payloads<D>, T) {
        (self.data, self.transport)
    }
    /// Probe the firmware and configure the selected data path.
    pub async fn start<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        if self.inner.cfg.wrapper == Wrapper::Sm8850Hub {
            return Err(Unsupported::Hub.into());
        }
        self.inner.identify(T::GSI)?;
        enter(h, &mut self.state, State::Handoff);
        let result = self.transport.start(self.dma, &mut self.inner).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Quiesce both directions before releasing any payload.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if matches!(self.state, State::Attached | State::Stopped) {
            return Ok(());
        }
        enter(h, &mut self.state, State::Handoff);
        let result = self.transport.stop(self.dma, &mut self.inner).await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Stopped
            } else {
                State::Failed
            },
        );
        result
    }
    fn service(&mut self) -> Result<Option<Completion>> {
        match self.transport.poll(self.dma, &self.inner)? {
            Progress::Pending => Ok(None),
            Progress::Notify(n) => {
                io::check_status(self.inner.cfg.protocol, n.status)?;
                Ok(None)
            }
            Progress::Done(done) => {
                if done.status != 0 || done.unexpected {
                    // linux: gi2c_gsi_cb_err. GP status starts at bit 5
                    // in the DMA result and at bit 9 in M_IRQ_STATUS.
                    io::check_status(self.inner.cfg.protocol, u32::from(done.status & 0x7e0) << 4)?;
                    return Err(Fault::Dma(u32::from(done.status)).into());
                }
                Ok(Some(done))
            }
        }
    }
    async fn execute<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        req: Request,
        bound: Bound,
    ) -> Result<()> {
        self.transport.submit(self.dma, &self.inner, req)?;
        let done = wait::until(h, Wait::Command, bound, || self.service().transpose()).await??;
        if let Request::Transfer(x) = req
            && (x.tx.map_or(0, Tx::bytes) != done.tx || x.rx.map_or(0, |s| s.len) != done.rx)
        {
            return Err(Fault::Count.into());
        }
        Ok(())
    }
    async fn lock<H: Sleep + Diag + ?Sized>(&mut self, h: &H, bound: Bound) -> Result<()> {
        enter(h, &mut self.state, State::Busy);
        if self.transport.shared() {
            self.execute(h, Request::Lock, bound).await?;
        }
        Ok(())
    }
    async fn finish<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        bound: Bound,
        mut result: Result<()>,
    ) -> Result<()> {
        if result.is_ok() && self.transport.shared() {
            result = self.execute(h, Request::Unlock, bound).await;
        }
        if let Err(e) = result {
            // linux: dmaengine_terminate_all and reset DMA FSMs on error.
            // A failed cleanup takes priority because mappings are still live.
            self.stop(h).await?;
            if e != Error::Gone {
                self.start(h).await?;
            }
            return Err(e);
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
}
impl<M: Mmio, T: Transport<M>, B: Hal + ?Sized, D: DmaBuffer> Adapter
    for DmaController<'_, M, T, B, D>
{
    type Error = Error;
    fn functionality(&self) -> Func {
        self.inner.functionality()
    }
}
impl<M: Mmio, T: Transport<M>, B: Hal + ?Sized, D: DmaBuffer> i2c::I2c
    for DmaController<'_, M, T, B, D>
{
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<()> {
        let Protocol::I2c { hz } = self.inner.cfg.protocol else {
            return Err(Invalid::State.into());
        };
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        io::validate(msgs)?;
        for msg in &*msgs {
            let max = if msg.is_read() {
                self.data.rx.len()
            } else {
                self.data.tx.len()
            };
            if msg.len() > max {
                return Err(Invalid::Length.into());
            }
        }
        let (div, scl) = self.inner.i2c_timing(hz)?;
        let clock = Clock {
            index: self.inner.cfg.clock_index,
            divider: (div >> 4) as u16,
        };
        let bound = self.inner.cfg.timeouts.i2c;
        let result = async {
            self.lock(h, bound).await?;
            let last = msgs.len() - 1;
            for (i, msg) in msgs.iter_mut().enumerate() {
                let len = msg.len();
                let op = gpi::I2c {
                    address: msg.addr.raw() as u8,
                    cycle: scl as u8,
                    high: (scl >> 20) as u8,
                    low: (scl >> 10) as u8,
                    delay: 0,
                    noise: 0,
                    stretch: i != last,
                };
                let (tx, rx) = match &msg.buf {
                    Buf::Write(data) => {
                        self.data.tx.write_bytes(0, data);
                        let map = self.data.source(len).map_err(|_| Invalid::Mapping)?;
                        let tx = if self.transport.split() {
                            Tx::Split(Split::new(map, data).ok_or(Invalid::Mapping)?)
                        } else {
                            Tx::Buffer(map)
                        };
                        (Some(tx), None)
                    }
                    Buf::Read(_) => (
                        None,
                        Some(self.data.target(len).map_err(|_| Invalid::Mapping)?),
                    ),
                };
                let req = Request::Transfer(Transfer {
                    clock,
                    operation: Operation::I2c(op),
                    tx,
                    rx,
                });
                self.execute(h, req, io::i2c_bound(bound, len as u32, hz))
                    .await?;
                if let Buf::Read(out) = &mut msg.buf {
                    self.data.rx.sync_for_cpu(0, len);
                    self.data.rx.read_bytes(0, out);
                }
            }
            Ok(())
        }
        .await;
        self.finish(h, bound, result).await
    }
}
impl<M: Mmio, T: Transport<M>, B: Hal + ?Sized, D: DmaBuffer> spi::external::Preflight
    for DmaController<'_, M, T, B, D>
{
    fn preflight(&mut self, client: spi::Client, word: spi::Word, _: usize) -> Result<()> {
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        // GPI owns CPOL and any firmware lock as part of the transfer.
        // GPIO assertion before that operation would select too early.
        if T::GSI || self.transport.shared() {
            return Err(Unsupported::External.into());
        }
        self.inner.external(client, word)
    }
}
impl<M: Mmio, T: Transport<M>, B: Hal + ?Sized, D: DmaBuffer> spi::Spi
    for DmaController<'_, M, T, B, D>
{
    type Error = Error;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: spi::Client,
        ops: &mut [spi::Transfer<'_>],
    ) -> Result<()> {
        if self.state() != State::Running {
            return Err(Invalid::State.into());
        }
        let div = self.inner.spi_clock(client)?;
        let mut cursor = spi::Cursor::new(ops).ok_or(Error::Invalid(Invalid::Length))?;
        let max = self.data.capacity().min(0xff_ffff);
        let bound = self.inner.cfg.timeouts.spi;
        let clock = Clock {
            index: self.inner.cfg.clock_index,
            divider: (div >> 4) as u16,
        };
        let result = async {
            self.lock(h, bound).await?;
            while !cursor.complete() {
                let len = cursor.remaining().min(max);
                for i in 0..len {
                    self.data
                        .tx
                        .write_u8(i, cursor.output().ok_or(Error::Device(Fault::Count))?);
                }
                let op = gpi::Spi {
                    select: client.cs,
                    bits: 8,
                    cpol: client.mode.cpol(),
                    cpha: client.mode.cpha(),
                    loopback: false,
                    active_high: false,
                    fragment: cursor.remaining() > 0,
                    delay: 0,
                    setup: 0,
                    gap: 0,
                };
                let tx = Some(Tx::Buffer(
                    self.data.source(len).map_err(|_| Invalid::Mapping)?,
                ));
                let rx = Some(self.data.target(len).map_err(|_| Invalid::Mapping)?);
                let req = Request::Transfer(Transfer {
                    clock,
                    operation: Operation::Spi(op),
                    tx,
                    rx,
                });
                self.execute(h, req, bound).await?;
                self.data.rx.sync_for_cpu(0, len);
                for i in 0..len {
                    if !cursor.input(self.data.rx.read_u8(i)) {
                        return Err(Fault::Count.into());
                    }
                }
            }
            Ok(())
        }
        .await;
        self.finish(h, bound, result).await
    }
}
