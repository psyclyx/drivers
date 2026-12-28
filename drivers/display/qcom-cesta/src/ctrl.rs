//! Clients, their votes and state machines.
use crate::{
    Demand, Error, Invalid, Result, Unsupported, Wait,
    error::fault,
    rate::{Change, Clock, IDLE, Votes, round},
    regs::{
        CLIENT_STRIDE, CLK_GATE_ALLOW, DRV_ID, MISC_CMD, PWR_CTRL_STATUS, SCC_CLK_GATE_SEL,
        SCC_CTRL, SCC_FLUSH_MISSED, SCC_FLUSH_MISSED_CLEAR, SCC_OVERRIDE_CTRL, SCC_STATE, ctrl,
        flush, force,
    },
};
use hw::{
    Bound, Diag, Mmio, Reg, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
use interconnect::{Bandwidth, Path};
use rpmh::crm::{Client, Crm, Flush, Resource, Vote};

/// Clients with registers. Number 0 belongs to firmware.
pub const CLIENTS: u8 = 9;
/// Software client of the display at the resource manager. Number 0
/// belongs to firmware. linux: qcom,sw-drv-ids.
const SOFTWARE: Client = Client::Software(1);
/// First version that votes for the supply by itself.
/// linux: SDE_CESTA_HW_MAJOR_MINOR_STEP(4, 3, 0).
const VERSION: u32 = 0x04_0300;
const CLOCK_GATE: u32 = 1 << 4;
/// linux: sde_cesta_resource_disable.
const DRAIN: core::time::Duration = us(500);

/// Bounds for the waits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// New votes to be granted.
    pub grant: Bound,
    /// Power collapse.
    pub collapse: Bound,
}
impl Timeouts {
    /// linux: _sde_cesta_hw_poll_handshake,
    /// _sde_cesta_check_mode2_entry_status.
    pub const LINUX: Self = Self {
        grant: Bound::new(ms(1), us(100)),
        collapse: Bound::new(us(500), us(50)),
    };
}

/// What a client serves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Interface with a panel that has its own memory. Votes change at
    /// once and the clock may stop between frames.
    Command {
        /// Interface number, 1 for the first DSI link.
        interface: u8,
        /// Take the idle vote between frames. Clear it for panels with
        /// `qcom,mdss-disable-cesta-hw-sleep`.
        sleep: bool,
    },
    /// Interface with a raster. Votes change in the region the interface
    /// marks near the end of a frame.
    Video {
        /// Interface number, 0 for the first DisplayPort stream.
        interface: u8,
        /// Take the idle vote in the vertical blank.
        sleep: bool,
    },
    /// Composition into memory.
    Writeback,
}
impl Mode {
    // linux: sde_encoder_phys_{cmd,vid,wb}_cesta_ctrl_cfg.
    const fn rules(self) -> u32 {
        match self {
            Self::Command { sleep, .. } => sleep as u32 * ctrl::SLEEP,
            Self::Video { sleep, .. } => {
                (sleep as u32 * ctrl::SLEEP) | ctrl::PANIC_REGION | ctrl::ACTIVE_ON_PANIC
            }
            Self::Writeback => 0,
        }
    }
    /// Complete setup word. linux: _sde_cesta_hw_ctrl_setup.
    pub(crate) const fn setup(self) -> u32 {
        let source = match self {
            Self::Command { interface, .. } | Self::Video { interface, .. } => {
                (interface as u32) << 4
            }
            Self::Writeback => ctrl::WRITEBACK,
        };
        source | ctrl::GATE | self.rules()
    }
    const fn command(self) -> bool {
        matches!(self, Self::Command { .. })
    }
    // Interfaces 13 to 15 stand for other sources.
    const fn valid(self) -> bool {
        match self {
            Self::Command { interface, .. } | Self::Video { interface, .. } => interface < 13,
            Self::Writeback => true,
        }
    }
}

/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No access yet, or powered down.
    New,
    /// Accepting frames.
    Ready,
}
hw::staged! {
    State {
        New => Attached,
        Ready => Running,
    }
}

/// Register windows of the block.
#[derive(Clone, Copy, Debug)]
pub struct Windows<M> {
    /// `rscc`.
    pub power: M,
    /// `wrapper` with `scc_0` to `scc_8` behind it.
    pub clients: M,
    /// `disp_cc`.
    pub gate: M,
}

/// State machine of a client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Vote in use, 0 idle and 1 busy.
    pub state: u8,
    /// Handshake with the resource manager. 1 while a change waits.
    pub handshake: u8,
    /// Part of the frame the interface is in.
    pub region: u8,
    /// Changes that came too late since the last call.
    pub missed: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Off,
    // Votes in doubt.
    Changing,
    Idle,
    Frame,
}
#[derive(Clone, Copy)]
struct Slot {
    phase: Phase,
    mode: Mode,
    demand: Demand,
    held: Votes,
    // Lower votes for the end of the frame.
    later: Option<Votes>,
    // The idle vote equals the busy one.
    forced: bool,
    // The setup of the frame differs from that between frames.
    relax: bool,
    // The hardware lost the setup.
    fresh: bool,
}
impl Slot {
    const OFF: Self = Self {
        phase: Phase::Off,
        mode: Mode::Writeback,
        demand: Demand::Most,
        held: Votes {
            clock: Clock {
                average: 0,
                peak: 0,
            },
            path: Bandwidth::ZERO,
        },
        later: None,
        forced: false,
        relax: false,
        fresh: false,
    };
}

/// The voter with all its clients.
pub struct Voter<M> {
    m: Windows<M>,
    timeouts: Timeouts,
    state: State,
    version: u32,
    slots: [Slot; CLIENTS as usize],
    // Clients that keep the clock running.
    open: u16,
}
#[inline]
fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
const fn own(r: Reg<u32>, client: u8) -> Reg<u32> {
    r.at(client as usize, CLIENT_STRIDE)
}

impl<M: Mmio> Voter<M> {
    /// Attach without an access.
    pub const fn new(m: Windows<M>, timeouts: Timeouts) -> Self {
        Self {
            m,
            timeouts,
            state: State::New,
            version: 0,
            slots: [Slot::OFF; CLIENTS as usize],
            open: 0,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Major version, minor version and step, once started.
    pub const fn version(&self) -> [u8; 3] {
        let [step, minor, major, _] = self.version.to_le_bytes();
        [major, minor, step]
    }
    /// A frame of this client was begun and not completed.
    pub fn busy(&self, client: u8) -> bool {
        self.slots
            .get(usize::from(client))
            .is_some_and(|s| s.phase == Phase::Frame)
    }
    /// Set up all clients. The display must have power and its branch
    /// clock. linux: _sde_cesta_hw_init.
    pub fn start<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::New {
            return Err(Invalid::State.into());
        }
        let version = read(&self.m.power, DRV_ID)?;
        if version < VERSION {
            return Err(Unsupported::Version(version).into());
        }
        for i in 1..CLIENTS {
            self.m.clients.write(own(SCC_CLK_GATE_SEL, i), 1);
            self.m.clients.write(CLK_GATE_ALLOW.at(i.into(), 4), 1);
        }
        // A lost device must not look set up.
        read(&self.m.power, DRV_ID)?;
        self.version = version;
        self.slots = [Slot::OFF; CLIENTS as usize];
        self.open = 0;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Keep the display clock at a rate at least, whatever the clients
    /// do. Register access needs it. Linux holds 650 MHz during the first
    /// setup and 19.2 MHz from then on. Zero ends it.
    /// linux: clk_rcg2_vote_bw, sde_cesta_splash_release.
    pub async fn hold<H, C>(&mut self, h: &H, crm: &mut C, hz: u32) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: Crm + ?Sized,
    {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        let peak = if hz == 0 { 0 } else { round(hz)? };
        // Now, asleep and at wakeup.
        for state in 0..3 {
            let vote = Vote {
                client: SOFTWARE,
                resource: Resource::Bandwidth,
                index: 0,
                state,
                data: Clock { average: 0, peak }.encode(),
            };
            crm.vote(h, vote).await.map_err(fault)?;
        }
        Ok(())
    }
    fn slot(&self, client: u8) -> Result<Slot> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        if client == 0 || client >= CLIENTS {
            return Err(Invalid::Client(client).into());
        }
        Ok(self.slots[usize::from(client)])
    }
    // linux: _sde_cesta_clk_bw_vote.
    async fn vote<H, C, B>(
        &self,
        h: &H,
        crm: &mut C,
        bus: &mut B,
        client: u8,
        busy: Votes,
        forced: bool,
    ) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
        C: Crm + ?Sized,
        B: Path<C, [Bandwidth; 2]> + ?Sized,
    {
        let idle = if forced {
            busy
        } else {
            Votes {
                clock: IDLE,
                path: Bandwidth::ZERO,
            }
        };
        for (state, v) in [idle, busy].into_iter().enumerate() {
            let vote = Vote {
                client: Client::Hardware(client),
                resource: Resource::Bandwidth,
                index: 0,
                state: state as u8,
                data: v.clock.encode(),
            };
            crm.vote(h, vote).await.map_err(fault)?;
        }
        bus.request(crm, h, [idle.path, busy.path])
            .await
            .map_err(fault)?;
        crm.apply(h, client).await.map_err(fault)
    }
    /// Set the setup bits that change with the frame.
    /// linux: _sde_cesta_hw_force_db_update.
    fn adjust(&mut self, client: u8, mode: Mode, rules: u32, frame: bool) -> Result<()> {
        const RULES: u32 = ctrl::SLEEP | 3 << 1 | ctrl::ACTIVE_ON_PANIC;
        let m = &self.m.clients;
        let setup = read(m, own(SCC_CTRL, client))? & !RULES | rules;
        let forces = read(m, own(SCC_OVERRIDE_CTRL, client))? | force::UPDATE;
        let gate = if mode.command() {
            let bit = 1 << client;
            self.open = self.open & !bit | u16::from(frame) << client;
            self.gate()?;
            ctrl::GATE
        } else {
            0
        };
        m.write(own(SCC_CTRL, client), setup | gate);
        m.write(own(SCC_OVERRIDE_CTRL, client), forces);
        Ok(())
    }
    /// The clock may stop unless a client is in a frame.
    /// linux: _sde_cesta_update_clk_gate_en.
    fn gate(&self) -> Result<()> {
        let old = read(&self.m.gate, MISC_CMD)?;
        let new = if self.open == 0 {
            old | CLOCK_GATE
        } else {
            old & !CLOCK_GATE
        };
        if new != old {
            self.m.gate.write(MISC_CMD, new);
            // The clients come after this.
            read(&self.m.gate, MISC_CMD)?;
        }
        Ok(())
    }
    // Drains the setup before the display engine is told.
    fn drained(&self, client: u8) -> Result<()> {
        read(&self.m.clients, own(SCC_STATE, client)).map(|_| ())
    }
    /// Vote for the next frame of a client. Rising votes change now,
    /// falling ones after the frame. Pass the flush to the display path
    /// before its frame is submitted. The first frame of a client
    /// connects it to its interface.
    /// linux: _sde_encoder_cesta_update with SDE_PERF_ENABLE_COMMIT or
    /// SDE_PERF_BEGIN_COMMIT.
    pub async fn begin<H, C, B>(
        &mut self,
        h: &H,
        crm: &mut C,
        bus: &mut B,
        client: u8,
        mode: Mode,
        demand: Demand,
    ) -> Result<Option<Flush>>
    where
        H: Sleep + Diag + ?Sized,
        C: Crm + ?Sized,
        B: Path<C, [Bandwidth; 2]> + ?Sized,
    {
        let old = self.slot(client)?;
        if old.phase == Phase::Frame {
            return Err(Invalid::Busy(client).into());
        }
        if !mode.valid() || old.phase != Phase::Off && old.mode != mode {
            return Err(Invalid::Mode.into());
        }
        let i = usize::from(client);
        let others = self.slots.iter().enumerate();
        let others = others.filter(|(n, s)| *n != i && s.phase != Phase::Off);
        let new = Votes::calculate(demand, others.map(|(_, s)| s.demand))?;
        let first = old.fresh || old.phase != Phase::Idle;
        let (now, later, code) = if first {
            (Some(new), None, flush::FORCE)
        } else {
            match Change::between(old.held, new) {
                // After forced votes the idle one is still to be lowered.
                Change::Same => (
                    old.forced.then_some(new),
                    None,
                    u32::from(old.forced) * flush::UP,
                ),
                Change::Up => (Some(new), None, flush::UP),
                Change::Down => (None, Some(new), flush::DOWN),
                Change::Mixed => (Some(new.both(old.held)), Some(new), flush::UP),
            }
        };
        let slot = &mut self.slots[i];
        (slot.phase, slot.mode, slot.demand) = (Phase::Changing, mode, demand);
        if let Some(v) = now {
            self.vote(h, crm, bus, client, v, first).await?;
            self.slots[i].held = v;
        }
        // linux: "disable hw-sleep at the start of every frame".
        let awake = mode.command() && mode.rules() & ctrl::SLEEP != 0;
        if first {
            self.adjust(client, mode, 0, true)?;
            let keep = if mode.command() { !ctrl::SLEEP } else { !0 };
            self.m
                .clients
                .write(own(SCC_CTRL, client), mode.setup() & keep);
            if matches!(mode, Mode::Video { .. }) {
                self.gate()?;
            }
        } else if awake {
            self.adjust(client, mode, 0, true)?;
        }
        self.drained(client)?;
        let slot = &mut self.slots[i];
        *slot = Slot {
            phase: Phase::Frame,
            later,
            forced: if now.is_some() { first } else { slot.forced },
            relax: first || awake,
            fresh: false,
            ..*slot
        };
        let quiet = code == 0 && matches!(mode, Mode::Video { .. });
        let more = if first {
            flush::SETUP | flush::SETUP_WAIT
        } else {
            flush::CHANNEL_WAIT
        };
        Ok((!quiet).then_some(Flush {
            client,
            word: flush::GO | code | more,
            wait: first,
        }))
    }
    /// Wait until the hardware granted the votes of the last flush. It
    /// holds back the pipes and mixers of a frame by itself, but not an update of the
    /// interface. Call this between the flush and such a frame, which is
    /// every frame of DisplayPort. linux: sde_cesta_poll_handshake.
    pub async fn settle<H: Sleep + Diag + ?Sized>(&self, h: &H, client: u8) -> Result<()> {
        self.slot(client)?;
        let r = own(SCC_STATE, client);
        wait::until(h, Wait::Grant(client), self.timeouts.grant, || {
            match read(&self.m.clients, r) {
                Ok(v) if v >> 4 & 3 == 1 => None,
                r => Some(r.map(|_| ())),
            }
        })
        .await?
    }
    /// The frame is done. Votes that fall do so now. Pass a flush to the
    /// display path right away.
    /// linux: sde_encoder_complete_commit.
    pub async fn complete<H, C, B>(
        &mut self,
        h: &H,
        crm: &mut C,
        bus: &mut B,
        client: u8,
    ) -> Result<Option<Flush>>
    where
        H: Sleep + Diag + ?Sized,
        C: Crm + ?Sized,
        B: Path<C, [Bandwidth; 2]> + ?Sized,
    {
        let old = self.slot(client)?;
        if old.phase != Phase::Frame {
            return Err(Invalid::State.into());
        }
        let i = usize::from(client);
        self.slots[i].phase = Phase::Changing;
        if old.relax {
            self.adjust(client, old.mode, old.mode.rules(), false)?;
        }
        if let Some(v) = old.later {
            self.vote(h, crm, bus, client, v, true).await?;
            self.slots[i].held = v;
            self.slots[i].forced = true;
        }
        self.drained(client)?;
        self.slots[i].phase = Phase::Idle;
        Ok(old.later.map(|_| Flush {
            client,
            word: flush::GO | flush::FORCE,
            wait: true,
        }))
    }
    /// Disconnect a client and withdraw its votes. Its path must be
    /// stopped. Pass the flush to the display path, then release its
    /// clocks. Repeat this after an error.
    /// linux: _sde_encoder_cesta_update with SDE_PERF_DISABLE_COMMIT.
    pub async fn end<H, C, B>(
        &mut self,
        h: &H,
        crm: &mut C,
        bus: &mut B,
        client: u8,
    ) -> Result<Flush>
    where
        H: Sleep + Diag + ?Sized,
        C: Crm + ?Sized,
        B: Path<C, [Bandwidth; 2]> + ?Sized,
    {
        let old = self.slot(client)?;
        if old.phase == Phase::Off {
            return Err(Invalid::State.into());
        }
        let i = usize::from(client);
        self.slots[i].phase = Phase::Changing;
        self.vote(h, crm, bus, client, Votes::default(), true)
            .await?;
        self.m.clients.write(own(SCC_CTRL, client), ctrl::NONE);
        self.m
            .clients
            .write(own(SCC_OVERRIDE_CTRL, client), force::UPDATE);
        self.open &= !(1 << client);
        if old.mode.command() {
            self.gate()?;
        }
        self.drained(client)?;
        self.slots[i] = Slot::OFF;
        Ok(Flush {
            client,
            word: flush::GO | flush::FORCE,
            wait: true,
        })
    }
    /// Reset a client together with its display path. The next frame sets
    /// everything up again. linux: _sde_cesta_hw_reset.
    pub fn recover(&mut self, client: u8) -> Result<()> {
        if self.slot(client)?.phase == Phase::Off {
            return Err(Invalid::State.into());
        }
        let r = own(SCC_OVERRIDE_CTRL, client);
        self.m.clients.write(r, force::RESET);
        read(&self.m.clients, r)?;
        self.m.clients.write(r, 0);
        self.drained(client)?;
        let slot = &mut self.slots[usize::from(client)];
        (slot.phase, slot.fresh, slot.later) = (Phase::Idle, true, None);
        Ok(())
    }
    /// Look at the state machine of a client and restart its counter.
    /// linux: _sde_cesta_hw_get_status.
    pub fn status(&self, client: u8) -> Result<Status> {
        self.slot(client)?;
        let m = &self.m.clients;
        let v = read(m, own(SCC_STATE, client))?;
        let missed = read(m, own(SCC_FLUSH_MISSED, client))?;
        m.write(own(SCC_FLUSH_MISSED_CLEAR, client), 1);
        Ok(Status {
            state: (v & 3) as u8,
            handshake: (v >> 4 & 3) as u8,
            region: (v >> 8 & 3) as u8,
            missed,
        })
    }
    /// Wait for the display to power down after the last client ended, the
    /// hold is zero and the caller released the clocks and power domains.
    /// Lower the supply only after this returned.
    /// linux: _sde_cesta_check_mode2_entry_status.
    pub async fn stop<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        if let Some(i) = self.slots.iter().position(|s| s.phase != Phase::Off) {
            return Err(Invalid::Busy(i as u8).into());
        }
        wait::until(h, Wait::Collapse, self.timeouts.collapse, || {
            match read(&self.m.power, PWR_CTRL_STATUS) {
                Ok(v) if v >> 12 & 1 == 0 => None,
                r => Some(r.map(|_| ())),
            }
        })
        .await??;
        // linux: lets pending bus operations end before the supply drops.
        h.sleep(DRAIN).await;
        enter(h, &mut self.state, State::New);
        Ok(())
    }
}
