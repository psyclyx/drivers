//! Shared-memory ownership and modem handshake.
mod irq;
mod notify;
pub use irq::{Event, Irq, Source};
pub use notify::{Notice, Signal};

use crate::{
    ApFields, CpFields, Fault, Field, Invalid, Map, Result, Wait,
    boot::{self, Rom},
    legacy::Legacy,
    map::{ACCESS, MAGIC},
};
use core::time::Duration;
use cpif::{Alignment, Command, Layout, Mode};
use hw::{
    Barrier, Bound, Clock, Diag, DmaBuffer, Fence, Instant, Sleep, lifecycle::enter, time::ms, wait,
};
use notify::{After, Pending};

/// Bounded waits and cold boot timing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Time from a delivered ROM doorbell to the completed stage.
    pub image: Bound,
    /// Raw boot or dump backpressure.
    pub boot_space: Bound,
    /// Delay before the first split-stage observation.
    pub first: Duration,
    /// Extra delay if a split-stage acknowledgement was immediate.
    pub split_settle: Duration,
    /// Extra delay if a single-stage acknowledgement was immediate.
    pub single_settle: Duration,
    /// Overall PHONE_START deadline and polling fallback.
    pub init: Bound,
    /// Per-INIT_END quiet interval before normal sends.
    pub quiet: Duration,
}
impl Timeouts {
    /// linux: modem_ctrl.h MIF_INIT_TIMEOUT, check_cp_status,
    /// check_boot_status, ipc_io_device.c INIT_END_WAIT_MS.
    pub const LINUX: Self = Self {
        image: Bound::new(ms(4000), ms(20)),
        // linux: xmit_to_legacy_link, twenty probes at 50 ms.
        boot_space: Bound::new(ms(950), ms(50)),
        first: ms(20),
        split_settle: ms(10),
        single_settle: ms(20),
        init: Bound::new(ms(15_000), ms(1)),
        quiet: ms(150),
    };
}
/// PHONE_START repeat handling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Normal acknowledgements before diagnostic responses.
    pub normal: u8,
    /// Diagnostic acknowledgements numbered from one.
    pub diagnostic: u8,
}
impl Retries {
    /// linux: link_device.c PHONE_START_IRQ_MARGIN, PHONE_START_ACK_MARGIN.
    pub const LINUX: Self = Self {
        normal: 4,
        diagnostic: 5,
    };
}
/// One modem protocol and shared memory contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Offsets supplied by the integration.
    pub map: Map,
    /// Protocol and receive padding.
    pub rx: Layout,
    /// Normal transmit alignment.
    pub tx: Alignment,
    /// Boot transmit alignment.
    pub boot: Alignment,
    /// Dump transmit alignment.
    pub dump: Alignment,
    /// Require stage-specific DPRAM magic.
    pub magic: bool,
    /// AP united status fields.
    pub ap: ApFields,
    /// CP united status fields.
    pub cp: CpFields,
    /// AP capability words. Every set bit must be echoed by the CP.
    pub caps: [u32; 2],
    /// ROM protocol, if present.
    pub rom: Option<Rom>,
    /// Wait limits.
    pub timeouts: Timeouts,
    /// Repeated command policy.
    pub retries: Retries,
}
impl Config {
    /// Symmetric framing, DPRAM magic and Linux timings. No optional
    /// status fields, ROM access or capability bits are assumed.
    pub const fn new(map: Map, layout: Layout) -> Self {
        Self {
            map,
            rx: layout,
            tx: layout.alignment,
            boot: layout.alignment,
            dump: layout.alignment,
            magic: true,
            ap: ApFields::NONE,
            cp: CpFields::NONE,
            caps: [0; 2],
            rom: None,
            timeouts: Timeouts::LINUX,
            retries: Retries::LINUX,
        }
    }
    /// Validate the shared geometry, status layout and policy.
    pub fn validate(&self, bytes: u32) -> Result<()> {
        self.map.validate(bytes)?;
        self.ap.validate()?;
        self.cp.validate()?;
        if self.map.capabilities.is_none() && self.caps != [0; 2] {
            return Err(Invalid::Missing.into());
        }
        let t = self.timeouts;
        if [t.image, t.init, t.boot_space]
            .iter()
            .any(|b| b.poll.is_zero() || b.limit.is_zero())
            || t.first > t.image.limit
            || self.retries.diagnostic > 5
        {
            return Err(Invalid::Timing.into());
        }
        Ok(())
    }
}

/// Caller-owned mappings. All mappings must be mutually disjoint.
pub struct Buffers<D> {
    /// IPC and boot image window.
    pub ipc: D,
    /// ROM control block in the MSI area.
    pub msi: Option<D>,
    /// Optional GNSS firmware and diagnostic region.
    pub gnss: Option<D>,
}
impl<D: DmaBuffer> Buffers<D> {
    fn validate(&self, cfg: &Config) -> Result<()> {
        cfg.validate(u32::try_from(self.ipc.len()).map_err(|_| Invalid::Window)?)?;
        if cfg.rom.is_some() && self.msi.is_none()
            || self.msi.as_ref().is_some_and(|m| m.len() < boot::CONTROL)
        {
            return Err(Invalid::Window.into());
        }
        let regs = [Some(&self.ipc), self.msi.as_ref(), self.gnss.as_ref()];
        for (i, r) in regs.iter().enumerate() {
            let Some(d) = r else { continue };
            let base = d.bus_addr().0;
            let end = base.checked_add(d.len() as u64).ok_or(Invalid::Window)?;
            if d.len() == 0
                || d.len() > u32::MAX as usize
                || !d.bus_addr().is_aligned(4)
                || regs[..i]
                    .iter()
                    .flatten()
                    .any(|p| p.bus_addr().0 < end && base < p.bus_addr().0 + p.len() as u64)
            {
                return Err(Invalid::Window.into());
            }
        }
        Ok(())
    }
}
/// State of one shared-memory generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No writes yet.
    New,
    /// Host owns staging storage.
    Prepared,
    /// Waiting for ROM doorbell delivery.
    Offered,
    /// Waiting for the ROM acknowledgement.
    Downloading,
    /// First loader accepted. Supply a bootloader image.
    First,
    /// Re-establish the PCIe link at runtime speed.
    Relink,
    /// Raw boot traffic and INIT_START accepted.
    Boot,
    /// Raw crash-dump traffic.
    Dump,
    /// Arm packet RX before acknowledging.
    Initializing,
    /// INIT_DONE queued.
    Acknowledging,
    /// Waiting for negotiated capability words.
    AwaitPhone,
    /// Start packet TX before resetting legacy queues.
    Starting,
    /// Waiting for the AP clients to open.
    Ready,
    /// INIT_END queued.
    Announcing,
    /// Initial TX quiet period.
    Holding,
    /// Normal IPC.
    Online,
    /// CP crash observed.
    Crashed,
    /// Initialization or peer protocol failure.
    Failed,
    /// Peer quiesced.
    Stopped,
}
hw::staged! {State{
    New=>Attached,Prepared=>Configured,Offered=>Handoff,Downloading=>Handoff,
    First=>Handoff,Relink=>Handoff,Boot=>Handoff,Dump=>Running,Initializing=>Configured,
    Acknowledging=>Configured,AwaitPhone=>Configured,Starting=>Configured,Ready=>Configured,
    Announcing=>Configured,Holding=>Configured,Online=>Running,Crashed=>Failed,
    Failed=>Failed,Stopped=>Stopped
}}

/// Shared memory owner. There is no background work.
#[must_use]
pub struct Controller<D> {
    pub(crate) mem: Buffers<D>,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) epoch: u64,
    pub(crate) mode: Mode,
    pub(crate) partial_dump: bool,
    pub(crate) host: u32,
    peer: [u32; 2],
    pub(crate) boot: boot::Download,
    pending: Pending,
    pub(crate) data: Legacy,
    repeats: u16,
    hold: Instant,
}
impl<D: DmaBuffer> Controller<D> {
    /// Validate all memory without accessing its contents.
    pub fn new(mem: Buffers<D>, cfg: Config) -> Result<Self> {
        mem.validate(&cfg)?;
        Ok(Self {
            mem,
            cfg,
            state: State::New,
            epoch: 0,
            mode: Mode::Boot,
            partial_dump: false,
            host: 0,
            peer: [0; 2],
            boot: boot::Download::default(),
            pending: Pending::default(),
            data: Legacy::default(),
            repeats: 0,
            hold: Instant::ZERO,
        })
    }
    /// Reclaim the mappings after the owner has prevented peer DMA.
    pub fn into_buffers(self) -> Buffers<D> {
        self.mem
    }
    /// Fixed mapping and framing settings.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current shared mode. Meaningful from preparation until stop.
    pub const fn mode(&self) -> Mode {
        self.mode
    }
    /// Monotonic generation for IRQ and receive ownership.
    pub const fn epoch(&self) -> u64 {
        self.epoch
    }
    /// CP capabilities observed at PHONE_START.
    pub const fn peer_caps(&self) -> [u32; 2] {
        self.peer
    }
    pub(crate) fn get(&self, off: u32) -> u32 {
        self.mem.ipc.sync_for_cpu(off as usize, 4);
        self.mem.ipc.read_u32_le(off as usize)
    }
    pub(crate) fn put(&mut self, off: u32, value: u32) {
        self.mem.ipc.write_u32_le(off as usize, value);
        self.mem.ipc.sync_for_device(off as usize, 4);
    }
    pub(crate) fn live(&self) -> Result<()> {
        if matches!(
            self.state,
            State::New | State::Stopped | State::Crashed | State::Failed
        ) {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn reset_rings(&mut self, b: &(impl Barrier + ?Sized), mode: Mode) -> Result<()> {
        // linux: init_legacy_link, link_start_normal_boot and link_start_dump_boot.
        self.put(MAGIC, 0);
        self.put(ACCESS, 0);
        b.fence(Fence::Full);
        self.data = Legacy::default();
        for pair in self.cfg.map.pairs() {
            for i in 0..4 {
                self.put(pair.cursors + i * 4, 0);
            }
            self.mem
                .ipc
                .sync_for_device((pair.buffers + pair.tx) as usize, pair.rx as usize);
        }
        let p = self.cfg.rx.protocol;
        b.fence(Fence::DmaWrite);
        self.put(MAGIC, p.magic(Mode::Ipc));
        self.put(ACCESS, 1);
        b.fence(Fence::Full);
        self.check_word(MAGIC, p.magic(Mode::Ipc))?;
        self.check_word(ACCESS, 1)?;
        if self.cfg.magic && mode != Mode::Ipc {
            self.put(MAGIC, p.magic(mode));
            b.fence(Fence::Full);
            self.check_word(MAGIC, p.magic(mode))?;
        }
        self.mode = mode;
        Ok(())
    }
    /// Start a boot or dump epoch with the CP quiescent. Set SIM
    /// detect if configured. The peer must not be accessing any ring.
    pub fn prepare(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        mode: Mode,
        detect: u32,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped)
            || !matches!(mode, Mode::Boot | Mode::Dump)
        {
            return Err(Invalid::State.into());
        }
        let ap = if self.cfg.ap.detect.is_some() || detect != 0 {
            self.cfg.ap.update(0, Field::Detect, detect)?
        } else {
            0
        };
        self.epoch = self.epoch.checked_add(1).ok_or(Invalid::State)?;
        self.peer = [0; 2];
        self.repeats = 0;
        self.pending = Pending::default();
        self.boot = boot::Download::default();
        self.partial_dump = false;
        self.init_controls(ap)?;
        self.clear_rom(h)?;
        self.reset_rings(h, mode)?;
        self.check_tables(h)?;
        enter(h, &mut self.state, State::Prepared);
        Ok(())
    }
    /// Reuse retained control tables for a partial-reset dump. Call
    /// with the peer quiescent. The dump magic and boot alignment
    /// apply without another image transfer.
    /// linux: link_device.c link_start_partial_boot.
    pub fn prepare_partial_dump(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Stopped || self.epoch == 0 {
            return Err(Invalid::State.into());
        }
        self.check_tables(h)?;
        self.epoch = self.epoch.checked_add(1).ok_or(Invalid::State)?;
        self.pending = Pending::default();
        self.boot = boot::Download::default();
        self.partial_dump = true;
        self.reset_rings(h, Mode::Dump)?;
        enter(h, &mut self.state, State::Relink);
        Ok(())
    }
    /// Enter raw boot or dump mode after the peer link is ready.
    /// External loading can start directly from Prepared.
    pub fn start(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if !matches!(self.state, State::Relink | State::Prepared) || self.boot.staging() {
            return Err(Invalid::State.into());
        }
        self.check_tables(h)?;
        let state = if self.mode == Mode::Boot {
            State::Boot
        } else {
            State::Dump
        };
        enter(h, &mut self.state, state);
        Ok(())
    }
    /// Publish AP capabilities and queue INIT_DONE after packet RX is armed.
    pub fn ack_init(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Initializing {
            return Err(Invalid::State.into());
        }
        self.check_tables(h)?;
        self.set_caps();
        h.fence(Fence::DmaWrite);
        self.queue(Command::InitDone, After::Ack)?;
        enter(h, &mut self.state, State::Acknowledging);
        Ok(())
    }
    /// Reset legacy rings after the uplink quota is accepted.
    pub fn activate(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Starting {
            return Err(Invalid::State.into());
        }
        self.check_tables(h)?;
        self.reset_rings(h, Mode::Ipc)?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Queue INIT_END after the required AP clients are ready.
    pub fn announce(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.queue(Command::InitEnd, After::Announce)?;
        enter(h, &mut self.state, State::Announcing);
        Ok(())
    }
    /// Drive one nonblocking unit of host work per poll until PHONE_START
    /// and legacy activation complete. Errors preserve the current stage.
    pub async fn wait_ready(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        mut service: impl FnMut(&mut Self) -> Result<()>,
    ) -> Result<()> {
        let mut p = wait::Paced::start(h, Wait::Init, self.cfg.timeouts.init);
        loop {
            match self.state {
                State::Ready | State::Announcing | State::Holding | State::Online => {
                    return p.ready(Ok(()));
                }
                State::Crashed => return Err(Fault::Crash.into()),
                State::Boot
                | State::Initializing
                | State::Acknowledging
                | State::AwaitPhone
                | State::Starting => {}
                _ => return Err(Invalid::State.into()),
            }
            service(self)?;
            if !matches!(
                self.state,
                State::Ready | State::Announcing | State::Holding | State::Online | State::Crashed
            ) {
                p.not_yet_unread().await?;
            }
        }
    }
    /// Complete the INIT_END quiet interval if elapsed.
    pub fn ready(&mut self, h: &(impl Clock + Diag + ?Sized)) -> bool {
        if self.state == State::Holding && h.now() >= self.hold {
            enter(h, &mut self.state, State::Online);
        }
        self.state == State::Online
    }
    /// Wait out the remaining quiet interval. Cancellation preserves the deadline.
    pub async fn wait_online(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.ready(h) {
            return Ok(());
        }
        if self.state != State::Holding {
            return Err(Invalid::State.into());
        }
        wait::delay(h, self.hold.since(h.now())).await;
        enter(h, &mut self.state, State::Online);
        Ok(())
    }
    /// Discard pending work after link loss. This makes no memory accesses.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = Pending::default();
        self.mode = Mode::Crash;
        enter(h, &mut self.state, State::Crashed);
    }
    /// Stop after the host has quiesced peer access. Memory, including
    /// diagnostic state, is preserved for inspection.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = Pending::default();
        enter(h, &mut self.state, State::Stopped);
    }
}
