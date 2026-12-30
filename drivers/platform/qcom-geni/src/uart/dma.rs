//! QUPv3 high-speed UART. The secondary sequencer stays active across
//! DMA end-of-transfer interrupts. One receive mapping can remain with
//! the reader while the engine fills the other.
//!
//! linux: msm_geni_serial.c, msm_geni_serial_port_setup,
//! start_rx_sequencer and msm_geni_serial_prep_dma_tx.
mod data;
mod power;

use super::{Source, Timeouts};
use crate::{
    Config, Controller, Fault, Invalid, Payloads, Protocol, Result, SeDma, State, Unsupported,
    ctrl::read,
    regs::{
        SE_DMA_RX_IRQ_EN_SET, SE_DMA_TX_IRQ_EN_SET, SE_GENI_DMA_MODE_EN, SE_GENI_S_CMD0,
        SE_GENI_S_IRQ_CLEAR, SE_GENI_STATUS, SE_IRQ_EN,
    },
    transfer::Transport,
};
use ::uart::{Flow, Line};
use hw::{Diag, DmaBuffer, Fence, Hal, Mmio, Sleep, lifecycle::enter};

const TX: u32 = 0x400f;
const RX: u32 = 0x41ef;
/// linux: msm_geni_serial.c UART_DMA_RX_PARITY_ERR
const PARITY: u32 = 1 << 5;
/// And UART_DMA_RX_FRAMING_ERR and UART_DMA_RX_BREAK.
const LINE: u32 = 0x1e0;
const SECONDARY: u32 = 1 << 12;
const START_READ: u32 = (1 << 27) | (1 << 7);
const RX_MAX: usize = 2048;

fn completion(count: u32, capacity: usize) -> Result<usize> {
    let n = count as usize;
    if n > capacity.min(RX_MAX) {
        return Err(Fault::Count.into());
    }
    Ok(n)
}

#[cfg(kani)]
#[kani::proof]
fn serial_receive_range() {
    let first: u32 = kani::any();
    let second: u32 = kani::any();
    let a: usize = kani::any();
    let b: usize = kani::any();
    if let (Ok(ready), Ok(queued)) = (completion(first, a), completion(second, b)) {
        let offset: usize = kani::any();
        kani::assume(offset <= ready);
        let limit: usize = kani::any();
        let len = limit.min(ready - offset);
        assert!(offset + len <= a);
        assert!(queued <= b && ready - offset + queued + 1 <= 4097);
        let rest = (limit - len).min(queued);
        assert!(rest <= b && rest + len <= limit);
    }
}

/// High-speed serial port with a dedicated TX mapping and two alternating
/// RX mappings. Keep all three pinned until successful stop. Serialize
/// service, reads, writes and power changes. Route the SE IRQ to the owner.
pub struct DmaPort<'a, M, B: ?Sized, D, C> {
    state: State,
    engine: Controller<M>,
    dma: &'a B,
    io: SeDma,
    data: Payloads<D>,
    spare: D,
    swapped: bool,
    deferred: bool,
    tx: usize,
    ready: usize,
    offset: usize,
    queued: usize,
    line: Line,
    clock: C,
    wake: Option<power::Wake>,
    prefix: Option<u8>,
}

impl<'a, M: Mmio, B: Hal + ?Sized, D: DmaBuffer, C> DmaPort<'a, M, B, D, C> {
    /// Supply the live SE source and an asynchronous provider which
    /// selects a new baud source on demand. Both receive buffers can
    /// hold up to 2048 bytes per arm. They may be different sizes.
    pub fn new(
        regs: M,
        dma: &'a B,
        mut data: Payloads<D>,
        mut spare: D,
        cfg: Config,
        clock: C,
    ) -> Result<Self>
    where
        C: AsyncFnMut(u32) -> Option<Source>,
    {
        let Protocol::Uart { baud, flow } = cfg.protocol else {
            return Err(Unsupported::Dma.into());
        };
        let engine = Controller::unprobed(regs, cfg)?;
        engine.uart_source().divider(baud).ok_or(Invalid::Clock)?;
        data.validate().map_err(|_| Invalid::Mapping)?;
        for page in [&mut data.tx, &mut data.rx] {
            Payloads {
                tx: page,
                rx: &mut spare,
            }
            .validate()
            .map_err(|_| Invalid::Mapping)?;
        }
        if data.rx.bus_addr().0 == 0 || spare.bus_addr().0 == 0 {
            return Err(Invalid::Mapping.into());
        }
        Ok(Self {
            state: State::Attached,
            engine,
            dma,
            io: SeDma::new(),
            data,
            spare,
            swapped: false,
            deferred: false,
            tx: 0,
            ready: 0,
            offset: 0,
            queued: 0,
            line: Line::new(baud, if flow { Flow::RtsCts } else { Flow::Ready }),
            clock,
            wake: None,
            prefix: None,
        })
    }
    /// Lifecycle, including an interrupted handoff or clock change.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Last selected clock. Restore it before recovering a cancelled
    /// clock-provider operation.
    pub const fn source(&self) -> Source {
        self.engine.uart_source()
    }
    /// Reclaim the original mappings only when no transfer may be active.
    #[allow(
        clippy::result_large_err,
        reason = "An active DMA port retains its mappings without allocation"
    )]
    pub fn into_buffers(self) -> core::result::Result<(Payloads<D>, D), Self> {
        if matches!(self.state, State::Stopped | State::Attached) && self.wake.is_none() {
            Ok((self.data, self.spare))
        } else {
            Err(self)
        }
    }
    fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    fn arm_rx(&mut self) -> Result<()> {
        let size = self.data.rx.len().min(RX_MAX);
        let s = self.data.target(size).map_err(|_| Invalid::Mapping)?;
        self.io.arm(&self.engine.regs, self.dma, true, s);
        Ok(())
    }
    // A baud change may arrive while two completions await the reader.
    // Keep RFR inactive and the secondary command stopped until a slot
    // can be handed back. TX interrupts remain available.
    fn listen(&mut self) -> Result<()> {
        self.deferred = self.queued != 0;
        if self.deferred {
            self.engine.regs.write(SE_GENI_S_IRQ_CLEAR, u32::MAX);
            self.engine.regs.write(SE_IRQ_EN, 6);
            read(&self.engine.regs, SE_GENI_STATUS)?;
            return Ok(());
        }
        let m = &self.engine.regs;
        m.write(SE_GENI_S_IRQ_CLEAR, u32::MAX);
        m.write(SE_DMA_TX_IRQ_EN_SET, TX);
        m.write(SE_DMA_RX_IRQ_EN_SET, RX);
        self.arm_rx()?;
        let m = &self.engine.regs;
        m.write(SE_GENI_S_CMD0, START_READ);
        m.write(SE_IRQ_EN, 15);
        self.dma.fence(Fence::Full);
        let status = read(m, SE_GENI_STATUS)?;
        if status & SECONDARY == 0 {
            return Err(Fault::Command(status).into());
        }
        Ok(())
    }
    async fn initialize(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.engine.stop(h).await?;
        self.io.reset(self.dma, &self.engine).await?;
        self.engine.configure(true)?;
        self.engine.hold(h, Timeouts::LINUX).await?;
        let m = &self.engine.regs;
        m.write(SE_GENI_DMA_MODE_EN, 1);
        let mode = read(m, SE_GENI_DMA_MODE_EN)?;
        if mode & 1 == 0 {
            return Err(Fault::Dma(mode).into());
        }
        self.listen()?;
        self.engine.apply_flow(self.line)
    }
    /// Claim the engine with the peer quiescent. Check the firmware
    /// ID and FIFO geometry before changing any registers.
    pub async fn start(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) || self.wake.is_some() {
            return Err(Invalid::State.into());
        }
        self.open(h).await
    }
    async fn open(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        self.engine.identify(false)?;
        enter(h, &mut self.state, State::Handoff);
        let result = self.initialize(h).await;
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
    /// Force both sequencers idle, reset any active DMA channels and
    /// discard pending input. Retry after cancellation before reusing RAM.
    pub async fn stop(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            enter(h, &mut self.state, State::Handoff);
            if let Err(e) = self.io.stop(self.dma, &mut self.engine).await {
                enter(h, &mut self.state, State::Failed);
                return Err(e);
            }
        }
        self.clear();
        self.wake = None;
        self.prefix = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn clear(&mut self) {
        self.ready = 0;
        self.deferred = false;
        self.offset = 0;
        self.queued = 0;
        self.tx = 0;
        if self.swapped {
            core::mem::swap(&mut self.data.rx, &mut self.spare);
            self.swapped = false;
        }
    }
}
