//! Shared window ownership and peer negotiation.
use crate::{Config, Error, Fault, Invalid, Layout, Result, Version, rx::RxState, tx::TxState};
use cpif::{
    Flags,
    pktproc::{End, MAX_RX, MAX_TX, RECORD, RxFormat, RxInfo, TxInfo},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, lifecycle::enter};

/// State of one generation of shared memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No shared memory writes.
    New,
    /// Queue addresses and parameters published.
    Prepared,
    /// Receive slots posted before the CP advertises uplink capabilities.
    Armed,
    /// Data path active.
    Running,
    /// Host has stopped peer access.
    Stopped,
}
hw::staged! {State{New=>Attached,Prepared=>Configured,Armed=>Configured,Running=>Running,Stopped=>Stopped}}

/// AP side of the shared packet window.
#[must_use]
pub struct Controller<D> {
    pub(crate) mem: D,
    pub(crate) config: Config,
    pub(crate) layout: Layout,
    state: State,
    pub(crate) generation: u64,
    pub(crate) end: Option<End>,
    pub(crate) notify: bool,
    pub(crate) down: [RxState; MAX_RX as usize],
    pub(crate) up: [TxState; MAX_TX as usize],
}
impl<D: DmaBuffer> Controller<D> {
    /// Validate a window without touching memory. Queue cursors must
    /// support naturally aligned 32-bit accesses.
    pub fn new(mem: D, config: Config) -> Result<Self> {
        let layout = config.layout()?;
        Self::with_window(mem, config, layout, layout.bytes())
    }
    pub(crate) fn with_window(
        mem: D,
        config: Config,
        layout: Layout,
        required: u32,
    ) -> Result<Self> {
        if mem.len() < required as usize
            || !mem.bus_addr().is_aligned(4)
            || mem
                .bus_addr()
                .0
                .checked_add(u64::from(layout.bytes()))
                .is_none()
        {
            return Err(Invalid::Window.into());
        }
        Ok(Self {
            mem,
            config,
            layout,
            state: State::New,
            generation: 0,
            end: None,
            notify: false,
            down: [RxState::default(); MAX_RX as usize],
            up: [TxState::default(); MAX_TX as usize],
        })
    }
    /// Fixed settings.
    pub const fn config(&self) -> &Config {
        &self.config
    }
    /// Validated queue offsets.
    pub const fn layout(&self) -> &Layout {
        &self.layout
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Local queue generation, advanced at prepare. Compare only across
    /// borrows of the same controller.
    pub const fn generation(&self) -> u64 {
        self.generation
    }
    /// Current quota agreement for the uplink.
    pub const fn end(&self) -> Option<End> {
        self.end
    }
    /// Pending host notification, to be combined with legacy queue bits.
    pub const fn notification(&self) -> Flags {
        if self.notify {
            Flags::SEND_RAW
        } else {
            Flags::NONE
        }
    }
    /// Clear the indication once the CPIF owner has accepted it.
    pub fn notified(&mut self) {
        self.notify = false;
    }
    /// Recover the entire region after quiescing peer DMA.
    pub fn into_buffer(self) -> D {
        self.mem
    }
    pub(crate) fn running(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    pub(crate) fn observe(
        &self,
        b: &(impl Barrier + ?Sized),
        offset: usize,
        count: u32,
    ) -> Result<u32> {
        self.mem.sync_for_cpu(offset, 4);
        let cursor = self.mem.read_u32_le(offset);
        match cursor {
            u32::MAX => Err(Error::Gone),
            n if n >= count => Err(Fault::Cursor(n).into()),
            _ => {
                b.fence(Fence::DmaRead);
                Ok(cursor)
            }
        }
    }
    pub(crate) fn commit(&mut self, b: &(impl Barrier + ?Sized), offset: usize, value: u32) {
        b.fence(Fence::DmaWrite);
        self.mem.write_u32_le(offset, value);
        self.mem.sync_for_device(offset, 4);
        b.fence(Fence::Full);
    }
    /// Publish queue records and the AP-owned parameter fields while
    /// the modem is quiescent. New generations cannot inherit old quotas.
    pub fn prepare(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.generation = self.generation.checked_add(1).ok_or(Invalid::State)?;
        if let Some(rx) = self.config.rx
            && rx.version == Version::V2
        {
            let off = rx.regions.info.offset as usize;
            let info = RxInfo::new(rx.queues, rx.format, rx.exclusive, rx.max_packet)
                .map_err(Fault::Wire)?;
            self.mem.write_u32_le(off, info.0);
            self.mem.sync_for_device(off, 4);
        }
        if let Some(tx) = self.config.tx {
            let off = tx.regions.info.offset as usize;
            let info = TxInfo(0).queues(tx.queues).map_err(Fault::Wire)?;
            self.mem.write_u32_le(off, info.0);
            self.mem.write_u32_le(off + 4, 0);
            self.mem.sync_for_device(off, 8);
        }
        for q in self.layout.queues() {
            let bytes = q
                .record(self.config.base)
                .encode(self.config.address)
                .map_err(Fault::Wire)?;
            self.mem.write_bytes(q.info as usize, &bytes);
            self.mem.sync_for_device(q.info as usize, RECORD);
            let size = (q.count * q.stride) as usize;
            self.mem.zero(q.descriptors as usize, size);
            self.mem.sync_for_device(q.descriptors as usize, size);
        }
        self.down.fill(RxState::default());
        self.up.fill(TxState::default());
        self.notify = false;
        self.end = None;
        h.fence(Fence::DmaWrite);
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    fn negotiate(&self, b: &(impl Barrier + ?Sized)) -> Result<Option<End>> {
        let Some(tx) = self.config.tx else {
            return Ok(None);
        };
        let off = tx.regions.info.offset as usize;
        self.mem.sync_for_cpu(off, 8);
        let info = TxInfo(self.mem.read_u32_le(off));
        b.fence(Fence::DmaRead);
        let quota = self.mem.read_u32_le(off + 4);
        if info.0 == u32::MAX || quota == u32::MAX {
            return Err(Error::Gone);
        }
        if info.get(TxInfo::QUEUES) != u32::from(tx.queues) {
            return Err(Fault::Negotiation.into());
        }
        Ok(Some(info.end(quota).map_err(|_| Fault::Negotiation)?))
    }
    /// Post receive buffers at CMD_INIT_START before acknowledging
    /// PIF_INIT_DONE. The modem can fill them during negotiation.
    pub fn arm(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Prepared {
            return Err(Invalid::State.into());
        }
        if let Some(rx) = self.config.rx
            && rx.format == RxFormat::Socket
        {
            for i in 0..rx.queues {
                self.post_initial(h, rx, i)?;
            }
        }
        self.armed(h);
        Ok(())
    }
    pub(crate) fn armed(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        h.fence(Fence::DmaWrite);
        enter(h, &mut self.state, State::Armed);
    }
    /// Accept the uplink quota on CMD_PHONE_START. A single-stage
    /// peer may also call this immediately after preparation. Quota
    /// failure preserves any previously posted receive buffers.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Prepared | State::Armed) {
            return Err(Invalid::State.into());
        }
        let end = self.negotiate(h)?;
        if self.state == State::Prepared {
            self.arm(h)?;
        }
        self.end = end;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// End this ownership epoch after cancelling or quiescing peer DMA.
    /// Unpublished data is abandoned. Reconfigure before restarting.
    pub fn stop(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        h.fence(Fence::Full);
        self.notify = false;
        self.end = None;
        enter(h, &mut self.state, State::Stopped);
    }
}
