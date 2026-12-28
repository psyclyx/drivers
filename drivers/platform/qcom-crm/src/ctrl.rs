//! Software votes and channel switches. linux: drivers/soc/qcom/crm-v2.c.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, Wait,
    regs::{Channel, Irq, LEVEL, Layout, Parameters, RESPOND, common},
};
use hw::{
    Bound, Diag, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, s, us},
    wait,
};
use rpmh::{
    bcm::VALID,
    crm::{Client, Crm, Resource, Vote},
};

/// Bounds for the waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// A software vote to take hold.
    pub vote: Bound,
    /// A channel switch.
    pub switch: Bound,
}
impl Timeouts {
    /// linux: CRM_TIMEOUT_MS, crm_channel_switch_complete.
    pub const LINUX: Self = Self {
        vote: Bound::new(s(5), us(50)),
        switch: Bound::new(ms(10), us(100)),
    };
}
/// One resource manager, from its device tree node and its Linux
/// description. All six windows of the node form one mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Register layout.
    pub layout: &'static Layout,
    /// Offset of the `crm_c` window.
    pub levels: usize,
    /// Offset of the `common` window.
    pub common: usize,
    /// Clients in `qcom,hw-drv-ids`, numbered from 0.
    pub hardware: u8,
    /// `qcom,sw-drv-ids`.
    pub software: u8,
    /// Kinds of votes the block takes: level, bandwidth, pass-through.
    pub kinds: [bool; 3],
    /// Channel policy written for every hardware client.
    pub behave: Option<u32>,
    /// The hardware picks the moment of a channel switch, for instance
    /// between two frames. [`Crm::apply`] then does not wait for it.
    pub deferred: bool,
    /// Wait bounds.
    pub timeouts: Timeouts,
}
impl Config {
    /// `crm@9548000`, `qcom,cam-crm-v3`.
    pub const CAMERA: Self = Self {
        layout: &Layout::CAMERA,
        levels: 0x2600,
        common: 0x4c00,
        hardware: 3,
        software: 0,
        kinds: [true, true, false],
        // linux: CHN_BEHAVE_BIT.
        behave: Some(1),
        deferred: false,
        timeouts: Timeouts::LINUX,
    };
    /// `crm@9bc3000`, `qcom,disp-crm-v3`.
    pub const DISPLAY: Self = Self {
        layout: &Layout::DISPLAY,
        levels: 0x9800,
        common: 0xbe00,
        hardware: 9,
        software: 1,
        kinds: [false, true, true],
        // linux: CHN_SWITCH_CTRL.
        behave: Some(2),
        deferred: true,
        timeouts: Timeouts::LINUX,
    };
    /// `crm@1d01000`, `qcom,pcie-crm-v3`.
    pub const PCIE: Self = Self {
        layout: &Layout::PCIE,
        levels: 0x2800,
        common: 0x4e00,
        hardware: 2,
        software: 0,
        kinds: [true, false, true],
        behave: None,
        deferred: false,
        timeouts: Timeouts::LINUX,
    };
}
/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No access yet.
    New,
    /// Accepting votes.
    Ready,
}
hw::staged! {
    State {
        New => Attached,
        Ready => Running,
    }
}

/// Kept votes of all hardware clients of the largest block.
const KEPT: usize = 200;

/// One resource manager.
pub struct Controller<M> {
    m: M,
    cfg: Config,
    state: State,
    version: u32,
    found: Parameters,
    kept: [u32; KEPT],
    // Completion status of a software vote that may still be under way.
    pending: Option<Reg<u32>>,
    // Hardware clients whose last switch was not seen to finish.
    switching: u16,
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
const fn within(base: usize, r: Reg<u32>) -> Reg<u32> {
    Reg::new(base + r.offset)
}
/// Position of a kept vote. Every combination within the room of the
/// layout has its own.
pub(crate) const fn position(l: &Layout, client: u8, kind: usize, index: u8, state: u8) -> usize {
    let mut before = 0;
    let mut k = 0;
    while k < kind {
        before += l.room[k] as usize;
        k += 1;
    }
    let all = l.room[0] as usize + l.room[1] as usize + l.room[2] as usize;
    (client as usize * all + before + index as usize) * l.states as usize + state as usize
}
const KINDS: [Resource; 3] = [Resource::Level, Resource::Bandwidth, Resource::PassThrough];

impl<M: Mmio> Controller<M> {
    /// Attach without an access.
    pub const fn new(m: M, cfg: Config) -> Self {
        Self {
            m,
            cfg,
            state: State::New,
            version: 0,
            found: Parameters {
                resources: [0; 3],
                software: 0,
                hardware: 0,
                channels: 0,
                states: 0,
            },
            kept: [0; KEPT],
            pending: None,
            switching: 0,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Version as major and minor, once started.
    pub const fn version(&self) -> (u8, u8) {
        ((self.version >> 16) as u8, (self.version >> 8) as u8)
    }
    /// What the block reported, once started.
    pub const fn parameters(&self) -> Parameters {
        self.found
    }
    /// Check the block and enable completions. Its bus clock must run.
    /// linux: crm_probe.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::New {
            return Err(Invalid::State.into());
        }
        let at = |r| read(&self.m, within(self.cfg.common, r));
        if at(common::ENABLE)? == 0 {
            return Err(Unsupported::Disabled.into());
        }
        let version = at(common::VERSION)?;
        let p = Parameters::decode(at(common::PARAM_1)?, at(common::PARAM_2)?);
        if p.hardware < self.cfg.hardware || p.software == 0 {
            return Err(Unsupported::Clients.into());
        }
        let l = self.cfg.layout;
        let fits = |k: usize| !self.cfg.kinds[k] || p.resources[k] <= l.room[k];
        if !(0..3).all(fits) || p.states > l.states || p.channels == 0 {
            return Err(Unsupported::Layout.into());
        }
        (self.version, self.found) = (version, p);
        self.setup()?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// The block lost power. Set it up again and forget what was under
    /// way. Software votes are gone; hardware clients get their kept votes
    /// back from [`Crm::apply`]. linux: crm_restore_noirq.
    pub fn restore(&mut self) -> Result<()> {
        self.ready()?;
        self.pending = None;
        self.switching = 0;
        self.setup()
    }
    fn setup(&self) -> Result<()> {
        let l = self.cfg.layout;
        for kind in (0..3).filter(|k| self.cfg.kinds[*k]) {
            for i in 0..self.completions(kind) {
                self.m
                    .write(l.irq(self.cfg.software, kind, i, Irq::Enable), 1);
            }
        }
        if let Some(v) = self.cfg.behave {
            for c in 0..self.cfg.hardware {
                self.m.write(l.channel(c, Channel::Behave), v);
            }
        }
        // A lost device must not look set up.
        read(&self.m, within(self.cfg.common, common::ENABLE)).map(|_| ())
    }
    // Pass-through nodes share one completion.
    const fn completions(&self, kind: usize) -> u8 {
        let n = self.found.resources[kind];
        if kind == Resource::PassThrough as usize && n > 1 {
            1
        } else {
            n
        }
    }
    fn ready(&self) -> Result<()> {
        if self.state == State::Ready {
            Ok(())
        } else {
            Err(Invalid::State.into())
        }
    }
    // linux: crm_is_invalid_cmd.
    fn check(&self, v: &Vote) -> Result<()> {
        let kind = v.resource as usize;
        if !self.cfg.kinds[kind] {
            return Err(Unsupported::Kind.into());
        }
        let states = match v.client {
            Client::Hardware(c) if c < self.cfg.hardware => self.found.states,
            Client::Software(c) if c == self.cfg.software => 3,
            _ => return Err(Invalid::Client.into()),
        };
        if v.state >= states {
            return Err(Invalid::PowerState(v.state).into());
        }
        if v.index >= self.found.resources[kind] {
            return Err(Invalid::Resource(v.index).into());
        }
        let good = match v.resource {
            Resource::Level => v.data <= LEVEL,
            _ => v.data & VALID != 0 && v.data & RESPOND == 0,
        };
        if !good {
            return Err(Invalid::Data(v.data).into());
        }
        Ok(())
    }
    // The clear register follows the status.
    fn clear(&self, status: Reg<u32>) {
        self.m
            .write(Reg::<u32>::new(status.offset + 4 * Irq::Clear as usize), 1);
    }
    // Wait for the vote under way and clear its status.
    async fn finish<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let Some(status) = self.pending else {
            return Ok(());
        };
        let limit = self.cfg.timeouts.vote;
        wait::until(h, Wait::Vote, limit, || match read(&self.m, status) {
            Ok(0) => None,
            r => Some(r),
        })
        .await??;
        self.clear(status);
        self.pending = None;
        Ok(())
    }
    // linux: crm_send_cmd.
    async fn software<H: Sleep + Diag + ?Sized>(&mut self, h: &H, v: Vote) -> Result<()> {
        // The hardware drops a vote that arrives before the last one held.
        self.finish(h).await?;
        let l = self.cfg.layout;
        let (client, kind) = (self.cfg.software, v.resource as usize);
        let through = v.resource == Resource::PassThrough;
        let active = v.state == rpmh::crm::state::ACTIVE;
        let status = l.irq(client, kind, if through { 0 } else { v.index }, Irq::Status);
        if active && read(&self.m, status)? != 0 {
            // Left over from before this driver.
            self.clear(status);
        }
        let respond = if v.resource == Resource::Level {
            0
        } else {
            RESPOND
        };
        if through {
            // A dropped call may have left it set.
            self.m.write(l.trigger(client), 0);
        }
        self.m
            .write(l.software(client, kind, v.index, v.state), v.data | respond);
        if through {
            self.m.write(l.trigger(client), 1);
        }
        if active {
            self.pending = Some(status);
        }
        if through {
            h.sleep(us(1)).await;
            self.m.write(l.trigger(client), 0);
        }
        if active {
            self.finish(h).await
        } else {
            // Drains the write.
            read(&self.m, status).map(|_| ())
        }
    }
    // linux: crm_channel_switch_complete.
    async fn settle<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: u8,
        bit: u32,
    ) -> Result<()> {
        let r = self.cfg.layout.channel(client, Channel::Busy);
        let limit = self.cfg.timeouts.switch;
        wait::until(h, Wait::Switch(client), limit, || match read(&self.m, r) {
            Ok(v) if v & bit == 0 => None,
            r => Some(r),
        })
        .await??;
        self.switching &= !(1 << client);
        Ok(())
    }
    // linux: crm_write_pwr_states.
    async fn switch<H: Sleep + Diag + ?Sized>(&mut self, h: &H, client: u8) -> Result<()> {
        self.ready()?;
        if client >= self.cfg.hardware {
            return Err(Invalid::Client.into());
        }
        let l = self.cfg.layout;
        let update = l.channel(client, Channel::Update);
        let used = read(&self.m, update)?;
        if self.switching >> client & 1 != 0 {
            // The other channel is free only once this one has taken over.
            self.settle(h, client, used & 3).await?;
        }
        let free = match used {
            0 => 0,
            v if v & 1 != 0 => 1,
            v if v & 2 != 0 => 0,
            v => return Err(Fault::Channel(v).into()),
        };
        for kind in KINDS.map(|k| k as usize) {
            if !self.cfg.kinds[kind] {
                continue;
            }
            for i in 0..self.found.resources[kind] {
                for state in 0..self.found.states {
                    let v = self.kept[position(l, client, kind, i, state)];
                    self.m.write(l.hardware(client, free, kind, i, state), v);
                }
            }
        }
        let bit = 1 << free;
        self.m.write(update, bit);
        if self.cfg.deferred {
            return read(&self.m, update).map(|_| ());
        }
        self.switching |= 1 << client;
        self.settle(h, client, bit).await
    }
    fn current(&self, index: u8) -> Result<u8> {
        self.ready()?;
        if index >= self.found.resources[Resource::Level as usize] {
            return Err(Invalid::Resource(index).into());
        }
        let l = self.cfg.layout;
        let r = Reg::new(self.cfg.levels + l.level + usize::from(index) * l.domain);
        Ok((read(&self.m, r)? & LEVEL) as u8)
    }
}
impl<M: Mmio> Crm for Controller<M> {
    type Error = Error;
    async fn vote<H: Sleep + Diag + ?Sized>(&mut self, h: &H, vote: Vote) -> Result<()> {
        self.ready()?;
        self.check(&vote)?;
        match vote.client {
            Client::Hardware(c) => {
                let l = self.cfg.layout;
                let i = position(l, c, vote.resource as usize, vote.index, vote.state);
                self.kept[i] = vote.data;
                Ok(())
            }
            Client::Software(_) => self.software(h, vote).await,
        }
    }
    async fn apply<H: Sleep + Diag + ?Sized>(&mut self, h: &H, client: u8) -> Result<()> {
        self.switch(h, client).await
    }
    fn level(&self, index: u8) -> Result<u8> {
        self.current(index)
    }
}
