//! Request submission, completion and the sleep handoff.
//! linux: drivers/soc/qcom/rpmh-rsc.c and rpmh.c.
use crate::{
    Error, Invalid, Result, Unsupported, Wait,
    regs::{
        CH_CLEAR_STATUS, CMD_MSGID_LEN, CMD_MSGID_RESP_REQ, CMD_MSGID_WRITE, ChildConfig, Cmd,
        DRV_PRNT_CHLD_CONFIG, DRV_SOLVER_CONFIG, HW_SOLVER, Layout, RSC_DRV_CHN_BUSY,
        RSC_DRV_CHN_EN, RSC_DRV_CHN_TCS_COMPLETE, RSC_DRV_CHN_UPDATE, RSC_DRV_CTL_TCS_DATA_HI,
        RSC_DRV_CTL_TCS_DATA_LO, RSC_DRV_ID, RSC_DRV_IRQ_CLEAR, RSC_DRV_IRQ_ENABLE,
        RSC_DRV_IRQ_STATUS, TCS_AMC_MODE_ENABLE, TCS_AMC_MODE_TRIGGER, Tcs, WAKEUP_HI,
        WAKEUP_VALID,
    },
    tcs::{Cache, Group, Groups, Kind, Slots, sized},
};
use hw::{
    Bound, Diag, Mmio, Reg, Sleep, Window,
    lifecycle::enter,
    time::{ms, s, us},
    wait,
};
use rpmh::{Command, PAYLOAD, Set};

/// Bounds for the waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Readback of a TCS register. linux: write_tcs_reg_sync.
    pub latch: Bound,
    /// Answer from the accelerators, and a TCS becoming free. Linux waits
    /// for the latter without a bound.
    pub response: Bound,
    /// linux: rpmh_rsc_update_fast_path.
    pub fast_path: Bound,
    /// linux: rpmh_rsc_get_channel, there without a bound.
    pub channel: Bound,
    /// linux: rpmh_rsc_is_tcs_completed.
    pub switch: Bound,
}
impl Timeouts {
    /// linux: CONFIG_QCOM_RPMH_TIMEOUT and the loops named above.
    pub const LINUX: Self = Self {
        latch: Bound::new(s(1), us(1)),
        response: Bound::new(s(5), us(50)),
        fast_path: Bound::new(us(5), us(1)),
        channel: Bound::new(ms(5), us(10)),
        switch: Bound::new(us(100), us(10)),
    };
}
/// Platform description, from the `qcom,rpmh-rsc` node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// `qcom,drv-id`.
    pub drv: u8,
    /// `qcom,tcs-offset`.
    pub offset: usize,
    /// `qcom,tcs-distance`.
    pub distance: Option<usize>,
    /// `qcom,tcs-config` of the first channel.
    pub first: [(Kind, u8); 5],
    /// The same for the second one. Only blocks whose hardware picks the
    /// channel have two.
    pub second: Option<[(Kind, u8); 5]>,
    /// `qcom,hw-channel`: a hardware block sends the votes. Software only
    /// prepares the sleep and wake sets of the channel not in use.
    pub hardware: bool,
    /// The command database reports that the accelerators are absent.
    /// Requests succeed without reaching the hardware.
    pub standalone: bool,
    /// Wait bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// `rsc@18900000` DRV 2 of SM8850: the application processors.
    pub const SM8850_APPS: Self = Self {
        drv: 2,
        offset: 0xd00,
        distance: Some(0x2a0),
        first: [
            (Kind::Active, 3),
            (Kind::Sleep, 2),
            (Kind::Wake, 2),
            (Kind::Control, 0),
            (Kind::FastPath, 1),
        ],
        second: None,
        hardware: false,
        standalone: false,
        timeouts: Timeouts::LINUX,
    };
    /// `rsc@9545000` of SM8850: camera front end `drv`, 0 to 2.
    pub const fn sm8850_camera(drv: u8) -> Self {
        const CHANNEL: [(Kind, u8); 5] = [
            (Kind::Active, 0),
            (Kind::Wake, 1),
            (Kind::Sleep, 1),
            (Kind::Control, 0),
            (Kind::FastPath, 0),
        ];
        Self {
            drv,
            offset: 0x520,
            distance: Some(0x150),
            first: CHANNEL,
            second: Some(CHANNEL),
            hardware: true,
            standalone: false,
            timeouts: Timeouts::LINUX,
        }
    }
}
/// What the block reported.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Identification register.
    pub id: u32,
    /// TCSes of this DRV.
    pub tcs: u8,
    /// Commands in each TCS.
    pub commands: u8,
    /// The block can run power states without software.
    pub solver: bool,
}
/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No access yet.
    New,
    /// Accepting requests.
    Ready,
    /// Completion interrupts masked.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Ready => Running,
        Stopped => Stopped,
    }
}

/// Completed TCSes collected by the interrupt handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Irq(pub u32);
/// Interrupt entry point.
#[derive(Clone, Copy, Debug)]
pub struct IrqHandle<M> {
    tcs: Window<M>,
}
impl<M: Mmio> IrqHandle<M> {
    /// Read and clear the completions. Hand the result to
    /// [`Controller::on_irq`]. An all-ones status is a lost device.
    #[inline]
    pub fn take_irq(&self) -> Result<Irq> {
        let done = read(&self.tcs, RSC_DRV_IRQ_STATUS)?;
        if done != 0 {
            self.tcs.write(RSC_DRV_IRQ_CLEAR, done);
        }
        Ok(Irq(done))
    }
}
/// An active request on its way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    tcs: u8,
    serial: u32,
}
#[derive(Clone, Copy, Debug, Default)]
struct Slot {
    serial: u32,
    reply: u32,
}
#[derive(Clone, Copy, PartialEq, Eq)]
enum Mode {
    Respond,
    Post,
    Read,
}

#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

/// One DRV of an RSC. `R` bounds the resources with kept votes and `B`
/// the commands of each kept batch.
pub struct Controller<M, const R: usize, const B: usize> {
    m: M,
    cfg: Config,
    state: State,
    layout: Layout,
    channels: [Groups; 2],
    detected: Detected,
    solving: bool,
    // TCSes whose completion is outstanding, and wake TCSes that still
    // carry the trigger of an active request.
    busy: u32,
    reads: u32,
    borrowed: u32,
    serial: u32,
    slots: [Slot; 32],
    cache: Cache<R, B>,
}
impl<M: Mmio, const R: usize, const B: usize> Controller<M, R, B> {
    /// Check the layout. No access.
    pub fn new(m: M, cfg: Config) -> Result<Self> {
        if cfg.drv > 2 {
            return Err(Unsupported::Drv(cfg.drv).into());
        }
        if cfg.second.is_some() != cfg.hardware {
            return Err(Invalid::Channel.into());
        }
        let first = Groups::new(cfg.first, 0)?;
        let used = first.mask().count_ones() as u8;
        let second = match cfg.second {
            Some(c) => Groups::new(c, used)?,
            None => Groups::default(),
        };
        Ok(Self {
            m,
            cfg,
            state: State::New,
            layout: Layout::V3,
            channels: [first, second],
            detected: Detected {
                id: 0,
                tcs: 0,
                commands: 0,
                solver: false,
            },
            solving: false,
            busy: 0,
            reads: 0,
            borrowed: 0,
            serial: 0,
            slots: [Slot::default(); 32],
            cache: Cache::new(),
        })
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// What `start` found.
    pub const fn detected(&self) -> Detected {
        self.detected
    }
    /// Bit per TCS with an outstanding request.
    pub const fn outstanding(&self) -> u32 {
        self.busy
    }
    /// Kept votes differ from what the TCSes hold.
    pub const fn dirty(&self) -> bool {
        self.cache.dirty
    }
    /// Interrupt entry point. Use it with `submit` and `poll`. While
    /// [`rpmh::Rpmh::write`] waits it collects completions itself: mask
    /// the line and wake the waiter instead.
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            tcs: Window::new(self.m.clone(), self.cfg.offset),
        }
    }
    fn tcs(&self) -> Window<&M> {
        self.m.window(self.cfg.offset)
    }
    fn reg(&self, r: Tcs, tcs: u8) -> Reg<u32> {
        let distance = self.cfg.distance.unwrap_or(self.layout.distance);
        self.layout.tcs(r).at(usize::from(tcs), distance)
    }
    fn cmd(&self, r: Cmd, tcs: u8, n: u8) -> Reg<u32> {
        let distance = self.cfg.distance.unwrap_or(self.layout.distance);
        self.layout
            .cmd(r, usize::from(n))
            .at(usize::from(tcs), distance)
    }
    /// Identify the block and enable completion interrupts.
    /// linux: rpmh_rsc_probe, rpmh_probe_tcs_config.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Detected> {
        if self.state == State::Ready {
            return Err(Invalid::State.into());
        }
        let id = read(&self.m, RSC_DRV_ID)?;
        let config = ChildConfig(read(&self.m, DRV_PRNT_CHLD_CONFIG)?);
        let solver = read(&self.m, DRV_SOLVER_CONFIG)? & HW_SOLVER != 0;
        let tcs = match self.cfg.drv {
            0 => config.get(ChildConfig::TCS0),
            1 => config.get(ChildConfig::TCS1),
            _ => config.get(ChildConfig::TCS2),
        } as u8;
        let commands = config.get(ChildConfig::NCPT) as u8;
        let used = (self.channels[0].mask() | self.channels[1].mask()).count_ones();
        if used > u32::from(tcs) || commands == 0 || usize::from(commands) > PAYLOAD {
            return Err(Invalid::Layout.into());
        }
        self.detected = Detected {
            id,
            tcs,
            commands,
            solver,
        };
        self.layout = Layout::of(id);
        self.unmask()?;
        enter(h, &mut self.state, State::Ready);
        Ok(self.detected)
    }
    // linux: rpmh_rsc_tcs_irq_enable.
    fn unmask(&self) -> Result<()> {
        let own = self
            .channels
            .iter()
            .fold(0, |m, g| m | g.get(Kind::Active).mask());
        let r = RSC_DRV_IRQ_ENABLE;
        let old = read(&self.tcs(), r)?;
        self.tcs().write(r, old | own);
        Ok(())
    }
    /// Reprogram what the block lost in deep sleep. Kept votes are written
    /// again by the next flush. linux: rpmh_rsc_restore_noirq.
    pub fn restore(&mut self) -> Result<()> {
        self.ready()?;
        self.busy = 0;
        self.borrowed = 0;
        self.cache.dirty = true;
        self.unmask()
    }
    /// Mask the completion interrupts of an idle controller.
    pub fn stop<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.ready()?;
        self.collect()?;
        if self.busy != 0 {
            return Err(Invalid::Busy.into());
        }
        let own = self.channels[0].mask() | self.channels[1].mask();
        let old = read(&self.tcs(), RSC_DRV_IRQ_ENABLE)?;
        self.tcs().write(RSC_DRV_IRQ_ENABLE, old & !own);
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    fn ready(&self) -> Result<()> {
        if self.state == State::Ready {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    // linux: write_tcs_reg_sync.
    async fn latch<H: Sleep + Diag + ?Sized>(&self, h: &H, r: Reg<u32>, value: u32) -> Result<()> {
        let w = self.tcs();
        w.write(r, value);
        wait::until(
            h,
            Wait::Latch(r.offset),
            self.cfg.timeouts.latch,
            || match read(&w, r) {
                Ok(v) if v != value => None,
                res => Some(res),
            },
        )
        .await?
        .map(|_| ())
    }
    /// Apply completions collected by the interrupt handler. A completion
    /// of a TCS that is not in use is stale and ignored.
    /// linux: tcs_tx_done.
    pub fn on_irq(&mut self, irq: Irq) -> Result<()> {
        let done = irq.0 & self.busy;
        for tcs in (0..32u8).filter(|i| done >> i & 1 != 0) {
            let w = self.tcs();
            if self.reads >> tcs & 1 != 0 {
                let v = w.read(self.cmd(Cmd::Response, tcs, 0));
                // Any value is legal here, so ask a register that is not.
                read(&self.m, RSC_DRV_ID)?;
                self.slots[usize::from(tcs)].reply = v;
            }
            let w = self.tcs();
            w.write(self.reg(Tcs::Enable, tcs), 0);
            w.write(self.reg(Tcs::Wait, tcs), 0);
            if self.borrowed >> tcs & 1 != 0 {
                // The hardware completes this TCS on every wakeup too.
                let old = read(&w, RSC_DRV_IRQ_ENABLE)?;
                w.write(RSC_DRV_IRQ_ENABLE, old & !(1 << tcs));
            }
            self.busy &= !(1 << tcs);
        }
        Ok(())
    }
    /// Collect completions without an interrupt.
    pub fn collect(&mut self) -> Result<()> {
        if self.busy == 0 {
            return Ok(());
        }
        let irq = IrqHandle { tcs: self.tcs() }.take_irq()?;
        self.on_irq(irq)
    }
    // linux: check_for_req_inflight, find_free_tcs.
    fn claim(&mut self, group: Group, commands: &[Command]) -> Result<Option<u8>> {
        self.collect()?;
        let w = self.tcs();
        for tcs in group.iter().filter(|i| self.busy >> i & 1 != 0) {
            let enabled = read(&w, self.reg(Tcs::Enable, tcs))?;
            for n in (0..self.detected.commands).filter(|n| enabled >> n & 1 != 0) {
                let addr = read(&w, self.cmd(Cmd::Addr, tcs, n))?;
                if commands.iter().any(|c| cmd_db::same_resource(c.addr, addr)) {
                    return Ok(None);
                }
            }
        }
        let Some(tcs) = group.iter().find(|i| self.busy >> i & 1 == 0) else {
            return Ok(None);
        };
        // A posted request may still be on its way.
        let idle = read(&w, self.reg(Tcs::Status, tcs))? != 0;
        Ok(idle.then_some(tcs))
    }
    fn header(respond: bool, write: bool) -> u32 {
        CMD_MSGID_LEN
            | if write { CMD_MSGID_WRITE } else { 0 }
            | if respond { CMD_MSGID_RESP_REQ } else { 0 }
    }
    // Program commands without enabling them. Returns their enable and
    // wait bits. linux: __tcs_buffer_write.
    fn fill(&self, tcs: u8, at: u8, commands: &[Command], mode: Mode) -> (u32, u32) {
        let w = self.tcs();
        let (mut enable, mut wait) = (0, 0);
        for (n, c) in (at..).zip(commands) {
            enable |= 1 << n;
            wait |= u32::from(c.wait) << n;
            let respond = c.wait || mode != Mode::Post;
            let header = Self::header(respond, mode != Mode::Read);
            w.write(self.cmd(Cmd::Header, tcs, n), header);
            w.write(self.cmd(Cmd::Addr, tcs, n), c.addr);
            if mode != Mode::Read {
                w.write(self.cmd(Cmd::Data, tcs, n), c.data);
            }
        }
        (enable, wait)
    }
    // Clear the trigger, then the mode. The order is a hardware rule.
    // linux: __tcs_set_trigger.
    async fn untrigger<H: Sleep + Diag + ?Sized>(&self, h: &H, tcs: u8) -> Result<()> {
        let r = self.reg(Tcs::Control, tcs);
        let v = read(&self.tcs(), r)? & !TCS_AMC_MODE_TRIGGER;
        self.latch(h, r, v).await?;
        self.latch(h, r, v & !TCS_AMC_MODE_ENABLE).await
    }
    async fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        commands: &[Command],
        mode: Mode,
    ) -> Result<Ticket> {
        if self.solving || self.cfg.hardware {
            return Err(Invalid::Autonomous.into());
        }
        if commands.is_empty() || commands.len() > usize::from(self.detected.commands) {
            return Err(Invalid::Payload.into());
        }
        let group = self.channels[0].active();
        if group.count == 0 {
            return Err(Unsupported::Group.into());
        }
        let limit = self.cfg.timeouts.response;
        let tcs = wait::until(h, Wait::Free, limit, || {
            self.claim(group, commands).transpose()
        })
        .await??;
        let bit = 1 << tcs;
        if self.channels[0].get(Kind::Active).count == 0 {
            // The wake votes in this TCS are lost. Flush them again.
            self.borrowed |= bit;
            self.cache.dirty = true;
        }
        self.latch(h, self.reg(Tcs::Enable, tcs), 0).await?;
        self.latch(h, self.reg(Tcs::Wait, tcs), 0).await?;
        let (enable, wait) = self.fill(tcs, 0, commands, mode);
        let w = self.tcs();
        w.write(self.reg(Tcs::Wait, tcs), wait);
        w.write(self.reg(Tcs::Enable, tcs), enable);
        w.write(RSC_DRV_IRQ_CLEAR, bit);
        let old = read(&w, RSC_DRV_IRQ_ENABLE)?;
        // A borrowed TCS always reports, so that it can be reclaimed.
        let report = mode != Mode::Post || self.borrowed & bit != 0;
        w.write(
            RSC_DRV_IRQ_ENABLE,
            if report { old | bit } else { old & !bit },
        );
        self.untrigger(h, tcs).await?;
        let r = self.reg(Tcs::Control, tcs);
        self.latch(h, r, TCS_AMC_MODE_ENABLE).await?;
        // From here on the request is out. No await until it is recorded.
        self.tcs()
            .write(r, TCS_AMC_MODE_ENABLE | TCS_AMC_MODE_TRIGGER);
        self.serial = self.serial.wrapping_add(1);
        self.slots[usize::from(tcs)].serial = self.serial;
        if report {
            self.busy |= bit;
        }
        if mode == Mode::Read {
            self.reads |= bit;
        } else {
            self.reads &= !bit;
        }
        Ok(Ticket {
            tcs,
            serial: self.serial,
        })
    }
    /// Send an active request. Waits only for a free TCS. Hand completions
    /// to [`Self::on_irq`] or [`Self::collect`] and ask [`Self::poll`].
    /// A dropped ticket is reclaimed like any other.
    pub async fn submit<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        commands: &[Command],
    ) -> Result<Ticket> {
        self.ready()?;
        self.cache.keep(Set::Active, commands)?;
        self.send(h, commands, Mode::Respond).await
    }
    /// The answer to a request that has completed: the value for a read,
    /// zero otherwise. `None` while it is outstanding.
    pub fn poll(&self, t: Ticket) -> Option<u32> {
        let s = &self.slots[usize::from(t.tcs)];
        if s.serial != t.serial {
            return Some(0);
        }
        (self.busy >> t.tcs & 1 == 0).then_some(s.reply)
    }
    async fn finish<H: Sleep + Diag + ?Sized>(&mut self, h: &H, t: Ticket) -> Result<u32> {
        let limit = self.cfg.timeouts.response;
        wait::until(h, Wait::Response(t.tcs), limit, || match self.collect() {
            Ok(()) => self.poll(t).map(Ok),
            Err(e) => Some(Err(e)),
        })
        .await?
    }
    /// The hardware took over or gave back the active state. Fails while a
    /// request is outstanding. linux: rpmh_mode_solver_set.
    pub fn solve(&mut self, on: bool) -> Result<()> {
        self.ready()?;
        if !self.detected.solver {
            return Err(Unsupported::Solver.into());
        }
        if on {
            self.idle()?;
        }
        self.solving = on;
        Ok(())
    }
    // linux: rpmh_rsc_ctrlr_is_busy.
    fn idle(&mut self) -> Result<()> {
        self.collect()?;
        let w = self.tcs();
        let mut idle = self.busy == 0;
        for g in &self.channels {
            for tcs in g.get(Kind::FastPath).iter() {
                idle &= read(&w, self.reg(Tcs::Status, tcs))? != 0;
            }
        }
        if idle {
            Ok(())
        } else {
            Err(Invalid::Busy.into())
        }
    }
    /// Write the kept votes to the TCSes before the last processor goes
    /// down. `wakeup` is the next timer event in architectural ticks, if
    /// the block has a control TCS. An error means the system must stay
    /// up: requests are outstanding or the votes do not fit, and in both
    /// cases no TCS has changed.
    /// linux: rpmh_rsc_pd_callback, _rpmh_flush, rpmh_rsc_write_next_wakeup.
    ///
    /// On a block with hardware channels this fills the unused channel and
    /// switches to it. linux: rpmh_write_sleep_and_wake.
    pub async fn flush<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        wakeup: Option<u64>,
    ) -> Result<()> {
        self.ready()?;
        if self.cfg.standalone {
            return Ok(());
        }
        if self.cfg.hardware {
            // The channel in use already holds these votes.
            if self.cache.dirty {
                let ch = self.unused(h).await?;
                self.program(h, ch).await?;
                self.switch(h, ch).await?;
                self.cache.dirty = false;
            }
            return Ok(());
        }
        self.idle()?;
        if self.cache.dirty {
            self.program(h, 0).await?;
            self.cache.dirty = false;
        }
        if self.channels[0].get(Kind::Control).count != 0 {
            let t = wakeup.unwrap_or(u64::MAX);
            self.m.write(RSC_DRV_CTL_TCS_DATA_LO, t as u32);
            let hi = (t >> 32) as u32 & WAKEUP_HI | WAKEUP_VALID;
            self.m.write(RSC_DRV_CTL_TCS_DATA_HI, hi);
        }
        Ok(())
    }
    async fn program<H: Sleep + Diag + ?Sized>(&mut self, h: &H, ch: usize) -> Result<()> {
        let groups = self.channels[ch];
        let ncpt = self.detected.commands;
        self.cache.fits(&groups, ncpt)?;
        for tcs in (0..32u8).filter(|i| self.borrowed >> i & 1 != 0) {
            self.untrigger(h, tcs).await?;
        }
        self.borrowed = 0;
        for (set, kind) in [(Set::Sleep, Kind::Sleep), (Set::Wake, Kind::Wake)] {
            let group = groups.get(kind);
            for tcs in group.iter() {
                self.latch(h, self.reg(Tcs::Enable, tcs), 0).await?;
                self.latch(h, self.reg(Tcs::Wait, tcs), 0).await?;
            }
            let mut slots = Slots::new(group, ncpt);
            let mut bits = [(0, 0); Groups::PER_KIND as usize];
            self.cache.each(set, |c, respond| {
                let (tcs, at) = slots.place(c.len() as u8)?;
                let mode = if respond { Mode::Respond } else { Mode::Post };
                let (enable, wait) = self.fill(tcs, at, c, mode);
                let b = &mut bits[usize::from(tcs - group.first)];
                b.0 |= enable;
                b.1 |= wait;
                Ok(())
            })?;
            for (tcs, (enable, wait)) in group.iter().zip(bits) {
                self.latch(h, self.reg(Tcs::Wait, tcs), wait).await?;
                self.latch(h, self.reg(Tcs::Enable, tcs), enable).await?;
            }
        }
        Ok(())
    }
    // linux: rpmh_rsc_get_channel.
    async fn unused<H: Sleep + Diag + ?Sized>(&self, h: &H) -> Result<usize> {
        let busy = wait::until(h, Wait::Channel, self.cfg.timeouts.channel, || {
            let look = || -> Result<Option<u32>> {
                let want = read(&self.m, RSC_DRV_CHN_UPDATE)?;
                let busy = read(&self.m, RSC_DRV_CHN_BUSY)?;
                Ok((want == busy).then_some(busy))
            };
            look().transpose()
        })
        .await??;
        match busy & 3 {
            0 => Err(Invalid::Channel.into()),
            b => Ok(usize::from(b & 1 != 0)),
        }
    }
    // linux: rpmh_rsc_switch_channel. Linux drops the result of the wait.
    async fn switch<H: Sleep + Diag + ?Sized>(&self, h: &H, ch: usize) -> Result<()> {
        self.m.write(RSC_DRV_CHN_UPDATE, 1 << ch);
        let wake = 1 << (2 * ch);
        let r = wait::until(h, Wait::Switch, self.cfg.timeouts.switch, || {
            match read(&self.m, RSC_DRV_CHN_TCS_COMPLETE) {
                Ok(v) if v & wake == 0 => None,
                res => Some(res),
            }
        })
        .await;
        match r {
            Ok(v) => {
                v?;
                self.m.write(RSC_DRV_CHN_TCS_COMPLETE, CH_CLEAR_STATUS);
            }
            Err(e) => hw::ignore(h, Wait::Switch, Err::<(), Error>(e.into())),
        }
        Ok(())
    }
    /// Hand the DRV to the hardware block, or take it back. The kept votes
    /// go out in the first case with the first channel and in the second
    /// with the unused one. linux: rpmh_rsc_drv_enable.
    pub async fn hardware<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        self.ready()?;
        if !self.cfg.hardware || (read(&self.m, RSC_DRV_CHN_EN)? != 0) == on {
            return Err(Invalid::Channel.into());
        }
        let ch = if on { 0 } else { self.unused(h).await? };
        self.program(h, ch).await?;
        if on {
            self.m.write(RSC_DRV_CHN_EN, 1);
            self.switch(h, ch).await?;
            self.cache.dirty = false;
        } else {
            self.switch(h, ch).await?;
            self.m.write(RSC_DRV_CHN_UPDATE, 0);
            self.m.write(RSC_DRV_CHN_EN, 0);
            // Neither channel is in use: write everything on the next start.
            self.cache.dirty = true;
        }
        Ok(())
    }
}

impl<M: Mmio, const R: usize, const B: usize> rpmh::Rpmh for Controller<M, R, B> {
    type Error = Error;
    fn autonomous(&self) -> bool {
        self.solving || self.cfg.hardware
    }
    async fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        commands: &[Command],
    ) -> Result<()> {
        self.ready()?;
        if commands.is_empty() || commands.len() > PAYLOAD {
            return Err(Invalid::Payload.into());
        }
        if self.cfg.standalone {
            return Ok(());
        }
        if set != Set::Active {
            return self.cache.keep(set, commands);
        }
        if self.autonomous() {
            return Err(Invalid::Autonomous.into());
        }
        let t = self.submit(h, commands).await?;
        self.finish(h, t).await.map(|_| ())
    }
    async fn post<H: Sleep + Diag + ?Sized>(&mut self, h: &H, commands: &[Command]) -> Result<()> {
        self.ready()?;
        if commands.is_empty() || commands.len() > PAYLOAD {
            return Err(Invalid::Payload.into());
        }
        if self.cfg.standalone {
            return Ok(());
        }
        if self.autonomous() {
            return Err(Invalid::Autonomous.into());
        }
        self.cache.keep(Set::Active, commands)?;
        self.send(h, commands, Mode::Post).await.map(|_| ())
    }
    async fn batch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        commands: &[Command],
        sizes: &[u8],
    ) -> Result<()> {
        self.ready()?;
        sized(commands, sizes)?;
        if self.cfg.standalone {
            return Ok(());
        }
        if set != Set::Active {
            return self.cache.replace(set, commands, sizes);
        }
        let mut rest = commands;
        let mut last = None;
        for n in sizes {
            let (now, later) = rest.split_at(usize::from(*n));
            last = Some(self.send(h, now, Mode::Respond).await?);
            rest = later;
        }
        // Requests finish out of order. All are done once none is left.
        if let Some(t) = last {
            let limit = self.cfg.timeouts.response;
            wait::until(h, Wait::Response(t.tcs), limit, || match self.collect() {
                Ok(()) => (self.busy == 0).then_some(Ok(())),
                Err(e) => Some(Err(e)),
            })
            .await??;
        }
        Ok(())
    }
    fn invalidate(&mut self) {
        self.cache.invalidate();
    }
    async fn read<H: Sleep + Diag + ?Sized>(&mut self, h: &H, addr: u32) -> Result<u32> {
        self.ready()?;
        if self.cfg.standalone {
            return Ok(0);
        }
        let t = self.send(h, &[Command::new(addr, 0)], Mode::Read).await?;
        self.finish(h, t).await
    }
}
impl<M: Mmio, const R: usize, const B: usize> rpmh::FastPath for Controller<M, R, B> {
    type Error = Error;
    fn arm(&mut self, commands: &[Command]) -> Result<()> {
        self.ready()?;
        if commands.is_empty() || commands.len() > usize::from(self.detected.commands) {
            return Err(Invalid::Payload.into());
        }
        let group = self.channels[0].get(Kind::FastPath);
        if group.count == 0 {
            return Err(Unsupported::Group.into());
        }
        if self.cfg.standalone {
            return Ok(());
        }
        let tcs = group.first;
        let w = self.tcs();
        let old = read(&w, RSC_DRV_IRQ_ENABLE)?;
        w.write(RSC_DRV_IRQ_ENABLE, old & !(1 << tcs));
        w.write(self.reg(Tcs::Enable, tcs), 0);
        let (enable, wait) = self.fill(tcs, 0, commands, Mode::Post);
        w.write(self.reg(Tcs::Wait, tcs), wait);
        w.write(self.reg(Tcs::Enable, tcs), enable);
        Ok(())
    }
    async fn fire<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        values: &[u32],
        mask: u16,
    ) -> Result<()> {
        self.ready()?;
        if values.len() > usize::from(self.detected.commands) {
            return Err(Invalid::Payload.into());
        }
        let group = self.channels[0].get(Kind::FastPath);
        if group.count == 0 {
            return Err(Unsupported::Group.into());
        }
        if self.cfg.standalone {
            return Ok(());
        }
        let tcs = group.first;
        let status = self.reg(Tcs::Status, tcs);
        wait::until(
            h,
            Wait::FastPath,
            self.cfg.timeouts.fast_path,
            || match read(&self.tcs(), status) {
                Ok(0) => None,
                res => Some(res),
            },
        )
        .await??;
        let w = self.tcs();
        for (n, v) in (0u8..).zip(values).filter(|(n, _)| mask >> n & 1 != 0) {
            w.write(self.cmd(Cmd::Data, tcs, n), *v);
        }
        self.untrigger(h, tcs).await?;
        let r = self.reg(Tcs::Control, tcs);
        self.latch(h, r, TCS_AMC_MODE_ENABLE).await?;
        self.tcs()
            .write(r, TCS_AMC_MODE_ENABLE | TCS_AMC_MODE_TRIGGER);
        Ok(())
    }
}
