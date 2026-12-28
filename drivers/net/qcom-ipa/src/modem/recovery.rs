//! Modem restart sequencing over live IPA and GSI controllers.
//!
//! Halt AP data producers and keep all list, command and LAN memory
//! pinned before starting. Run [`Recovery::finish`] before remote power
//! loss. After shutdown use [`Controller::rearm_modem`] and reset
//! transport sessions and clock indications separately. Restore the
//! configured AP exception destinations with
//! [`Controller::restore_status`] once the peer can accept them again.
//!
//! linux: ipa_modem_crashed, ipa3_q6_pre_shutdown_cleanup,
//! ipa3_q6_post_shutdown_cleanup, ipa3_q6_avoid_holb and
//! ipa_endpoint_modem_exception_reset_all.
use crate::{
    Area, Commands, Controller, Data, Delay, Fault, Invalid, Result, State, command::memory,
    data::Record, error::engine, tables::flush_for,
};
use hw::{Diag, DmaBuffer, Hal, Mmio, lifecycle::enter};
use ipa::{
    Command,
    command::{Pipeline, Region, Write},
};
use qcom_gsi::{self as gsi, Remote, RemoteOp, RemoteReply};
/// Recovery choices. No AP data endpoint is selected implicitly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Restart {
    /// Remote execution environment to recover. Zero is the host.
    pub ee: u8,
    /// Additional filtered AP producers whose roots and status destination
    /// are managed by this modem. Stop them before starting recovery.
    pub managed: u32,
    /// AP receive pipes to force closed before draining. Include live
    /// tethering bridge consumers to select immediate drop during shutdown.
    pub close: u32,
    /// AP receive pipes from 32 up to force closed as well, bit zero being
    /// endpoint 32. Only on IPA 5.5.
    pub close_high: u32,
    /// Halt both remote producer and consumer GSI channels as on IPA 4.11.
    pub halt: bool,
    /// Fresh LAN completion tag, 48 bits or 36 on IPA 5.5.
    pub tag: u64,
}
impl Restart {
    /// Remote-only cleanup with no AP data roots assigned.
    pub const fn new(ee: u8, tag: u64) -> Self {
        Self {
            ee,
            managed: 0,
            close: 0,
            close_high: 0,
            halt: true,
            tag,
        }
    }
    const fn closing(self) -> u64 {
        self.close as u64 | (self.close_high as u64) << 32
    }
}
/// Current replay boundary. An unfinished command stays owned by the
/// same boundary until GSI reports a completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    /// Stop remote producers.
    Hold,
    /// Arm drop on remote consumers and immediate drop on USB bridges.
    Unblock,
    /// Halt the selected GSI channels.
    Halt,
    /// Force closed any requested aggregates.
    Close,
    /// Restore selected filter lists to the permanent empty list.
    Filters,
    /// Restore modem-owned route roots.
    Routes,
    /// Invalidate both hardware hash caches.
    Flush,
    /// Withdraw remote exception destinations.
    Exceptions,
    /// Fence all prior writes using a tagged LAN completion.
    Drain,
    /// Release producer delay or flow control.
    Release,
    /// Clear modem-owned SRAM.
    Zero,
    /// Verify SRAM guards.
    Check,
    /// Recovered, the peer can now be powered down.
    Done,
}
hw::staged! {Phase{
    Hold=>Running,Unblock=>Running,Halt=>Running,Close=>Running,Filters=>Running,Routes=>Running,Flush=>Running,
    Exceptions=>Running,Drain=>Running,Release=>Running,Zero=>Running,Check=>Running,Done=>Stopped,
}}
/// Exclusive operation owner. Keep this object across timeouts or
/// cancellation and resume with [`Self::finish`]. If abandoned midway,
/// reset the engines before reusing any involved resource.
#[must_use]
pub struct Recovery<'a, 'p, 'q, 'l, 'b, M, S, G, D> {
    c: &'a mut Controller<'p, M, S>,
    g: &'a mut gsi::Controller<G>,
    cmd: &'a mut Commands<'q, G, D>,
    lan: &'a mut Data<'l, 'b, G, D>,
    plan: Restart,
    phase: Phase,
    tx: u32,
    rx: u32,
    remaining: u32,
}
impl<M: Mmio, S: Mmio> Controller<'_, M, S> {
    fn remote_masks(&self, ee: u8) -> Result<(u32, u32)> {
        if ee == 0 || ee >= 16 {
            return Err(Invalid::Target.into());
        }
        let mut tx = 0;
        let mut rx = 0;
        for p in self.config.pipes.iter().filter(|p| p.ee() == ee) {
            if p.transmit() {
                tx |= p.bit();
            } else {
                rx |= p.bit();
            }
        }
        if tx | rx == 0 {
            return Err(Invalid::Target.into());
        }
        Ok((tx, rx))
    }
    fn bridges(&self) -> u32 {
        self.config
            .pipes
            .iter()
            .filter(|p| p.bridged() && !p.transmit())
            .fold(0, |set, p| set | p.bit())
    }
    fn arm_drop(&self, id: u8, usb_timeout: u32) -> Result<()> {
        if self.config.pipe(id)?.bridged() {
            return self.drop_after(id, Some(usb_timeout));
        }
        // Q6 owns its timer. Enable twice, with no disable or timer write.
        let row = self.row();
        let reg = row.endpoint(row.ENDP_INIT_HOL_BLOCK_EN, id);
        self.m.write(reg, 1);
        crate::endpoint::program(&self.m, reg, 1, 1)
    }
    /// Reassert modem consumer drop after confirmed remote shutdown.
    /// Supply the remote execution environment and a mask of still-connected
    /// AP bridge consumers whose 31 ms timers should be restored. The Q6
    /// consumer timers retain their firmware values.
    pub fn rearm_modem(&self, ee: u8, bridges: u32) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let (_, rx) = self.remote_masks(ee)?;
        if bridges & !self.bridges() != 0 {
            return Err(Invalid::Target.into());
        }
        self.alive()?;
        for p in self
            .config
            .pipes
            .iter()
            .filter(|p| p.bit() & (rx | bridges) != 0)
        {
            self.arm_drop(p.id, crate::external::HOLB_TIMEOUT)?;
        }
        self.alive()
    }
    fn ap_producers(&self) -> u32 {
        self.config
            .pipes
            .iter()
            .filter(|p| p.ee() == 0 && p.transmit() && p.id != self.config.command)
            .fold(0, |set, p| set | p.bit())
    }
    /// Restore AP producer status destinations after the modem's ready
    /// indication and before restarting the selected data queues.
    pub fn restore_status(&self, producers: u32) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if producers & !self.ap_producers() != 0
            || self
                .config
                .pipes
                .iter()
                .any(|p| p.bridged() && producers & p.bit() != 0)
        {
            return Err(Invalid::Direction.into());
        }
        self.alive()?;
        for p in self
            .config
            .pipes
            .iter()
            .filter(|p| p.bit() & producers != 0)
        {
            self.m.write(
                self.row().endpoint(self.row().ENDP_STATUS, p.id),
                p.local()?.status_word(self.version),
            );
        }
        self.alive()
    }
}
impl<'a, 'p, 'q, 'l, 'b, M: Mmio, S: Mmio, G: Mmio, D: DmaBuffer>
    Recovery<'a, 'p, 'q, 'l, 'b, M, S, G, D>
{
    /// Validate the complete environment selection, state, scratch and tag
    /// before changing any power or producer state.
    pub fn new(
        c: &'a mut Controller<'p, M, S>,
        g: &'a mut gsi::Controller<G>,
        cmd: &'a mut Commands<'q, G, D>,
        lan: &'a mut Data<'l, 'b, G, D>,
        plan: Restart,
    ) -> Result<Self> {
        if c.state != State::Running
            || g.state() != gsi::State::Running
            || g.pending_remote().is_some()
        {
            return Err(Invalid::State.into());
        }
        let cfg = &c.config;
        let (tx, rx) = c.remote_masks(plan.ee)?;
        if c.version.tag(plan.tag).is_err()
            || plan.managed & !(c.ap_producers() & cfg.filtered()) != 0
            || plan.closing() & !cfg.consumers_wide(true) != 0
            || plan.close & (1 << cfg.lan) != 0
        {
            return Err(Invalid::Target.into());
        }
        let caps = g.detected().ok_or(Invalid::State)?;
        if cfg
            .pipes
            .iter()
            .any(|p| p.ee() == plan.ee && (p.transmit() || plan.halt) && p.channel >= caps.channels)
        {
            return Err(Invalid::Channel.into());
        }
        if lan.pipe(0)? != cfg.pipe(cfg.lan)? || lan.queue().state() != gsi::QueueState::Running {
            return Err(Invalid::Channel.into());
        }
        if !lan.queue().published(0) || cmd.capacity() < c.scratch_size()? || cmd.limit() < 4 {
            return Err(Invalid::Capacity.into());
        }
        c.check_command(cmd)?;
        c.check_guards()?;
        Ok(Self {
            c,
            g,
            cmd,
            lan,
            plan,
            phase: Phase::Hold,
            tx,
            rx,
            remaining: tx,
        })
    }
    /// Recovery stage, including after an interrupted wait.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    /// Remaining endpoint mask within the current stage.
    pub const fn remaining(&self) -> u32 {
        self.remaining
    }
    fn advance(&mut self, h: &impl Diag, phase: Phase, remaining: u32) {
        self.remaining = remaining;
        enter(h, &mut self.phase, phase);
    }
    async fn remote(&mut self, h: &impl Hal, id: u8, op: RemoteOp) -> Result<()> {
        let p = self.c.config.pipe(id)?;
        let req = Remote::new(self.plan.ee, p.channel, op);
        match self.g.remote(h, req).await.map_err(engine)? {
            RemoteReply::Done | RemoteReply::NotRunning => Ok(()),
            RemoteReply::Retry => Err(Fault::Gsi(gsi::Fault::Remote(6)).into()),
            RemoteReply::Flow(_) => Err(Fault::Mismatch.into()),
        }
    }
    async fn pause(&mut self, h: &impl Hal, id: u8, hold: bool) -> Result<()> {
        match self.c.config.delay {
            Delay::Endpoint => self.c.delay(id, hold),
            Delay::External | Delay::UsbFlow => Ok(()),
            Delay::Flow => {
                self.remote(
                    h,
                    id,
                    if hold {
                        RemoteOp::EnableFlow
                    } else {
                        RemoteOp::DisableFlow
                    },
                )
                .await?;
                if !hold {
                    self.c.delay(id, false)?;
                }
                Ok(())
            }
        }
    }
    fn zero(&mut self, h: &impl Hal) -> Result<()> {
        let n = self.c.scratch_size()?;
        let system = self.cmd.stage(n, |b| b.zero(0, n))?;
        let mut count = 0;
        let mut cmds = [Command::barrier(Pipeline::HPS); 3];
        for area in [Area::ModemHeader, Area::ModemContexts, Area::Modem] {
            if let Some(p) = self.c.config.layout.find(area) {
                let local = self.c.local(area, 0, p.size)?;
                cmds[count] = memory(
                    Region {
                        local,
                        size: p.size,
                        system,
                    },
                    Pipeline::FULL,
                );
                count += 1;
            }
        }
        self.cmd.submit(h, &cmds[..count], None)
    }
    async fn batch(&mut self, h: &impl Hal, id: u8) -> Result<()> {
        if !self.cmd.pending() {
            match self.phase {
                Phase::Filters | Phase::Routes => {
                    let cmds = self
                        .c
                        .clear_roots(self.cmd, (self.phase == Phase::Filters).then_some(id))?;
                    self.cmd.submit(h, &cmds, None)?;
                }
                Phase::Flush => self.cmd.submit(h, &[flush_for(self.c.version)], None)?,
                Phase::Exceptions => {
                    let row = self.c.row();
                    let offset = row.endpoint(row.ENDP_STATUS, id).offset as u32;
                    let write = Write {
                        offset,
                        mask: u32::MAX,
                        value: 0,
                        pipeline: Pipeline::HPS,
                    };
                    self.cmd.submit(h, &[Command::Register(write)], None)?;
                }
                Phase::Zero => self.zero(h)?,
                _ => return Err(Invalid::State.into()),
            }
        }
        self.cmd.finish(h, self.c.config.timeouts.transfer).await
    }
    /// Advance through the remaining bounded steps. Consume unrelated
    /// LAN records with `other` before recycling their buffers.
    pub async fn finish(
        &mut self,
        h: &impl Hal,
        mut other: impl FnMut(Record<'_, D>),
    ) -> Result<()> {
        loop {
            let id = self.remaining.trailing_zeros() as u8;
            let more = self.remaining != 0;
            match self.phase {
                Phase::Hold if more => self.pause(h, id, true).await?,
                Phase::Hold => self.advance(
                    h,
                    Phase::Unblock,
                    self.rx | (self.plan.close & self.c.bridges()),
                ),
                Phase::Unblock if more => self.c.arm_drop(id, 0)?,
                Phase::Unblock => {
                    self.advance(
                        h,
                        Phase::Halt,
                        if self.plan.halt { self.tx | self.rx } else { 0 },
                    );
                }
                Phase::Halt if more => self.remote(h, id, RemoteOp::Halt).await?,
                Phase::Halt => self.advance(h, Phase::Close, 0),
                Phase::Close => {
                    self.c.close_wide(h, self.plan.closing()).await?;
                    self.advance(
                        h,
                        Phase::Filters,
                        (self.tx | self.plan.managed) & self.c.config.filtered(),
                    );
                }
                Phase::Filters | Phase::Exceptions if more => self.batch(h, id).await?,
                Phase::Filters => self.advance(h, Phase::Routes, 0),
                Phase::Routes => {
                    if self.c.config.layout.modem_routes != 0 {
                        self.batch(h, id).await?;
                    }
                    self.advance(h, Phase::Flush, 0);
                }
                Phase::Flush => {
                    self.batch(h, id).await?;
                    self.advance(h, Phase::Exceptions, self.tx | self.plan.managed);
                }
                Phase::Exceptions => self.advance(h, Phase::Drain, 0),
                Phase::Drain => {
                    self.c
                        .drain(h, self.cmd, self.lan, self.plan.tag, &mut other)
                        .await?;
                    self.advance(h, Phase::Release, self.tx);
                }
                Phase::Release if more => self.pause(h, id, false).await?,
                Phase::Release => self.advance(h, Phase::Zero, 0),
                Phase::Zero => {
                    self.batch(h, id).await?;
                    self.advance(h, Phase::Check, 0);
                }
                Phase::Check => {
                    self.c.check_guards()?;
                    self.advance(h, Phase::Done, 0);
                }
                Phase::Done => return Ok(()),
            }
            if more {
                self.remaining &= self.remaining - 1;
            }
        }
    }
}
