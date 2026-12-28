//! Resources outside the register aperture and the order in which the core
//! takes and returns them.
//!
//! linux: `__iris_power_on` in `cvp_hfi.c`,
//! `__power_off_core_kaanapali` and `__power_off_controller_kaanapali` in
//! `cvp_kaanapali_hal.c`, the hardware layer of canoe.
use crate::{Error, Fault, Invalid, Result, Timeouts, Wait, ctrl::read, regs as r};
use core::future::Future;
use hw::{Diag, Kind, Mmio, Reg, Sleep, ignore, wait};

/// Power domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// Firmware processor and its bus, `controller_pd`.
    Controller,
    /// Vision engines, `core_pd`.
    Core,
}
/// Clock branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Clock {
    /// `sleep_clk`.
    Sleep,
    /// `core_axi_clock`.
    CoreBus,
    /// `cvp_axi_clock`.
    ControllerBus,
    /// `cvp_clk`.
    Controller,
    /// `cvp_freerun_clk`.
    ControllerFree,
    /// `eva_cc_mvs0_clk_src`.
    Source,
    /// `core_clk`.
    Core,
    /// `core_freerun_clk`.
    CoreFree,
}
impl Clock {
    const COUNT: usize = 8;
}
/// Lifetime transition of the firmware, done by the secure world.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Firmware {
    /// Load, authenticate, protect the content ranges of the firmware and
    /// release from reset. linux: `load_cvp_fw_impl`.
    Boot,
    /// Remember the state after the firmware agreed to power collapse.
    Suspend,
    /// Restore the state after power returned.
    Resume,
    /// Halt. Success means that all DMA has stopped.
    Shutdown,
}
/// Clock levels in Hz, slowest first. linux: `allowed_clock_rates` of the
/// canoe device tree.
pub const CANOE_LEVELS: [u32; 5] = [
    350_000_000,
    400_000_000,
    450_000_000,
    500_000_000,
    550_000_000,
];

/// One resource operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Memory bandwidth vote in bytes per second, zero to release.
    Bandwidth(u64),
    /// Power domain on or off.
    Domain(Domain, bool),
    /// Give the engine domain to the hardware, or take it back.
    FirmwareControl(bool),
    /// Clock branch on or off.
    Clock(Clock, bool),
    /// Rate of [`Clock::Source`] in Hz, three times the level.
    Rate(u32),
    /// Firmware transition.
    Processor(Firmware),
    /// Activate or release the system cache slices.
    Cache(bool),
}
/// Platform side of the power sequence. Every operation must be idempotent.
/// An enable that failed or was cancelled may be followed by its disable.
pub trait Resources {
    /// Carry out one step or report a bounded error.
    fn change(&mut self, step: Step) -> impl Future<Output = core::result::Result<(), Kind>>;
}
pub(crate) async fn apply(p: &mut impl Resources, step: Step) -> Result<()> {
    p.change(step).await.map_err(|e| Fault::Power(e).into())
}

/// Allowed clock levels and memory bandwidth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Policy<'a> {
    /// Strictly rising clock levels in Hz.
    pub levels: &'a [u32],
    /// Highest memory bandwidth in bytes per second, also the boot vote.
    pub peak: u64,
}
/// Selected level and bandwidth.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Vote {
    /// Index into the levels.
    pub level: usize,
    /// Memory bandwidth in bytes per second.
    pub bandwidth: u64,
}
// linux: msm_cvp_set_clocks_impl multiplies the vote by three.
const SOURCE_FACTOR: u32 = 3;
impl Policy<'_> {
    pub(crate) fn check(self) -> Result<()> {
        if self.peak == 0
            || self.levels.first().is_none_or(|l| *l == 0)
            || self.levels.windows(2).any(|p| p[0] >= p[1])
            || self.levels.iter().any(|l| *l > u32::MAX / SOURCE_FACTOR)
        {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
    /// Highest level and bandwidth.
    pub const fn maximum(self) -> Vote {
        Vote {
            level: self.levels.len().saturating_sub(1),
            bandwidth: self.peak,
        }
    }
    /// Source rate a vote selects.
    pub fn rate(self, vote: Vote) -> Result<u32> {
        if vote.bandwidth == 0 || vote.bandwidth > self.peak {
            return Err(Invalid::Rate.into());
        }
        self.levels
            .get(vote.level)
            .and_then(|l| l.checked_mul(SOURCE_FACTOR))
            .ok_or(Invalid::Rate.into())
    }
}

/// Grants recorded before each request and forgotten after each release,
/// so a cancelled sequence can always be unwound.
#[derive(Default)]
pub(crate) struct Held {
    domains: [bool; 2],
    clocks: [bool; Clock::COUNT],
    pub(crate) vote: Vote,
    pub(crate) firmware: bool,
    pub(crate) cache: bool,
    pub(crate) shared: bool,
}
impl Held {
    async fn domain(&mut self, p: &mut impl Resources, d: Domain) -> Result<()> {
        self.domains[d as usize] = true;
        apply(p, Step::Domain(d, true)).await
    }
    async fn clocks(&mut self, p: &mut impl Resources, clocks: &[Clock]) -> Result<()> {
        for c in clocks {
            self.clocks[*c as usize] = true;
            apply(p, Step::Clock(*c, true)).await?;
        }
        Ok(())
    }
    // A refused release stays in the ledger and is tried again by the next
    // shutdown.
    async fn domain_off(&mut self, h: &(impl Diag + ?Sized), p: &mut impl Resources, d: Domain) {
        if self.domains[d as usize] {
            let result = apply(p, Step::Domain(d, false)).await;
            self.domains[d as usize] = result.is_err();
            // linux: __disable_regulator logs and goes on.
            ignore(h, Wait::Release, result);
        }
    }
    async fn clocks_off(
        &mut self,
        h: &(impl Diag + ?Sized),
        p: &mut impl Resources,
        clocks: &[Clock],
    ) {
        for c in clocks {
            if self.clocks[*c as usize] {
                let result = apply(p, Step::Clock(*c, false)).await;
                self.clocks[*c as usize] = result.is_err();
                // linux: msm_cvp_disable_unprepare_clk results are unused.
                ignore(h, Wait::Release, result);
            }
        }
    }
    /// Nothing is powered or voted for.
    pub(crate) fn idle(&self) -> bool {
        !self.domains.contains(&true)
            && !self.clocks.contains(&true)
            && self.vote.bandwidth == 0
            && !self.firmware
            && !self.cache
    }

    /// Every grant up to the first register access.
    pub(crate) async fn on(
        &mut self,
        h: &(impl Diag + ?Sized),
        p: &mut impl Resources,
        policy: Policy<'_>,
    ) -> Result<()> {
        let vote = policy.maximum();
        self.vote = vote;
        self.shared = false;
        apply(p, Step::Bandwidth(vote.bandwidth)).await?;
        // linux: __power_on_controller_kaanapali
        self.domain(p, Domain::Controller).await?;
        self.clocks(
            p,
            &[
                Clock::Sleep,
                Clock::CoreBus,
                Clock::ControllerBus,
                Clock::Controller,
                Clock::ControllerFree,
            ],
        )
        .await?;
        // linux: __power_on_core_kaanapali
        self.domain(p, Domain::Core).await?;
        self.clocks(p, &[Clock::Source, Clock::Core, Clock::CoreFree])
            .await?;
        let rate = apply(p, Step::Rate(policy.rate(vote)?)).await;
        // linux: __iris_power_on goes on at the reset rate.
        ignore(h, Wait::Rate, rate);
        Ok(())
    }
    pub(crate) async fn scale(
        &mut self,
        p: &mut impl Resources,
        policy: Policy<'_>,
        vote: Vote,
    ) -> Result<()> {
        let rate = policy.rate(vote)?;
        // Bandwidth rises before the clock and falls after it.
        if vote.bandwidth > self.vote.bandwidth {
            self.vote.bandwidth = vote.bandwidth;
            apply(p, Step::Bandwidth(vote.bandwidth)).await?;
        }
        if vote.level != self.vote.level {
            apply(p, Step::Rate(rate)).await?;
            self.vote.level = vote.level;
        }
        if vote.bandwidth < self.vote.bandwidth {
            apply(p, Step::Bandwidth(vote.bandwidth)).await?;
            self.vote.bandwidth = vote.bandwidth;
        }
        Ok(())
    }

    /// Return every grant. Registers are left alone when `regs` is `None`.
    pub(crate) async fn off<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        regs: Option<&impl Mmio>,
        p: &mut impl Resources,
        t: &Timeouts,
    ) -> Result<()> {
        // The registers answer only with these grants in place.
        let mut regs = regs.filter(|_| {
            self.domains[Domain::Core as usize]
                && self.clocks[Clock::Controller as usize]
                && self.clocks[Clock::Core as usize]
        });
        let mut gone = false;
        // linux: __power_off_core_kaanapali
        if let Some(m) = regs
            && quiet_core(h, m, t, self.shared).await.is_err()
        {
            (regs, gone) = (None, true);
        }
        if self.shared {
            let manual = apply(p, Step::FirmwareControl(false)).await;
            self.shared = manual.is_err();
            ignore(h, Wait::Release, manual);
        }
        self.domain_off(h, p, Domain::Core).await;
        self.clocks_off(h, p, &[Clock::Core]).await;
        // linux: __power_off_controller_kaanapali
        if let Some(m) = regs
            && quiet_controller(h, m, t).await.is_err()
        {
            (regs, gone) = (None, true);
        }
        self.clocks_off(
            h,
            p,
            &[
                Clock::CoreFree,
                Clock::ControllerFree,
                Clock::Controller,
                Clock::Sleep,
            ],
        )
        .await;
        self.domain_off(h, p, Domain::Controller).await;
        if let Some(m) = regs {
            // Always-on register, reachable without the controller domain.
            m.write(r::NOC_ARCG, 1);
        }
        self.clocks_off(h, p, &[Clock::CoreBus, Clock::ControllerBus, Clock::Source])
            .await;
        if self.vote.bandwidth != 0 {
            let result = apply(p, Step::Bandwidth(0)).await;
            if result.is_ok() {
                self.vote = Vote::default();
            }
            ignore(h, Wait::Release, result);
        }
        if gone {
            return Err(Error::Gone);
        }
        // Unlike Linux, report a grant that could not be returned, since the
        // next start would otherwise count it twice.
        if self.domains.contains(&true) || self.clocks.contains(&true) || self.vote.bandwidth != 0 {
            return Err(Fault::Power(Kind::Device).into());
        }
        Ok(())
    }
}

/// Registers to set up after every power-up, before the firmware runs.
pub(crate) async fn prepare<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    cfg: &crate::Config<'_>,
) -> Result<()> {
    let t = &cfg.timeouts;
    m.write(r::CPU_FAULT_ENABLE, 1);
    m.write(r::CPU_ERR_CTL, 3);
    m.write(r::SOC_VERSION, cfg.chip);
    m.write(r::SPARE_0, cfg.revision);
    if cfg.revision == 0x2_0000 {
        m.write(r::CC_SPARE_1, 1);
    }
    low_power(h, m, t, Segment::Processor).await?;
    low_power(h, m, t, Segment::Control).await?;
    low_power(h, m, t, Segment::Core).await?;
    // linux: __set_registers_kaanapali
    m.write(r::CORE_CLOCK, 0);
    m.write(r::BRIDGE_RESET, 2);
    m.write(r::BRIDGE_RESET, 0);
    for reg in [r::QOSGEN_A, r::QOSGEN_B, r::QOSGEN_C] {
        let v = read(m, reg)?;
        m.write(reg, v & !(1 << 2));
    }
    m.write(r::RCG_HYSTERESIS, 0xff);
    m.write(r::RCG_WAKEUP, 7);
    m.write(r::RCG_FORCE, 1);
    m.write(r::RCG_ENABLE, 1);
    // The gates must see the forced clock before it is released.
    read(m, r::RCG_ENABLE)?;
    wait::delay(h, t.settle).await;
    m.write(r::RCG_FORCE, 0);
    m.write(r::NOC_ARCG, 0);
    for (offset, value) in cfg.qos {
        m.write(Reg::<u32>::new(*offset as usize), *value);
    }
    for reg in [r::NIU_DEC_0, r::NIU_ENC_0, r::NIU_DEC_1, r::NIU_ENC_1] {
        m.write(reg, 1);
    }
    m.write(r::CORE_ERR_CTL, 3);
    m.write(r::CORE_FAULT_ENABLE, 1);
    // linux: __check_core_power_on_kaanapali, __check_ctl_power_on_kaanapali
    for (switch, branch) in [(r::CORE_GDSCR, r::CORE_CBCR), (r::CTL_GDSCR, r::CTL_CBCR)] {
        let v = read(m, switch)?;
        if v & r::SWITCH_ON == 0 {
            return Err(Fault::Supply(v).into());
        }
        let v = read(m, branch)?;
        if v & r::BRANCH_OFF != 0 {
            return Err(Fault::Supply(v).into());
        }
    }
    Ok(())
}

/// Part of the interconnect with its own low-power handshake.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Segment {
    Processor,
    Control,
    Core,
}
/// Ask one segment to stop. It denies the request while a transfer is
/// active, so the request is withdrawn and repeated.
/// linux: `__enter_cpu_noc_lpi`, `__enter_video_ctl_noc_lpi` and
/// `__enter_core_noc_lpi`.
async fn low_power<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
    segment: Segment,
) -> Result<()> {
    let (control, status) = match segment {
        Segment::Processor => (r::CPU_NOC_LPI, r::CPU_NOC_LPI_STATUS),
        Segment::Control => (r::CTL_NOC_LPI, r::CTL_NOC_LPI_STATUS),
        Segment::Core => (r::CORE_NOC_LPI, r::CORE_NOC_LPI_STATUS),
    };
    // A pending bus error keeps the segment awake.
    let forget = || match segment {
        Segment::Processor => m.write(r::CPU_ERR_CLEAR, 1),
        Segment::Core => m.write(r::CORE_ERR_CLEAR, 1),
        Segment::Control => {}
    };
    forget();
    m.write(control, r::LPI);
    let mut denied = true;
    for _ in 0..t.attempts {
        let v = read(m, status)?;
        denied = v & r::LPI_DENIED != 0 && v & r::LPI == 0;
        if !denied {
            break;
        }
        m.write(control, 0);
        wait::delay(h, t.withdraw).await;
        if segment == Segment::Core {
            let v = read(m, r::CORE_ERR_CTL)?;
            m.write(r::CORE_ERR_CTL, v & !3);
        }
        forget();
        m.write(control, r::LPI);
        read(m, control)?;
        wait::delay(h, t.retry).await;
    }
    if denied {
        // linux: only logged, the reset or the first command follows.
        ignore(h, Wait::Noc, Err::<(), _>(Invalid::Busy));
    }
    m.write(control, 0);
    Ok(())
}
async fn settle<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    what: Wait,
    bound: hw::Bound,
    reg: Reg<u32>,
    bits: u32,
    want: u32,
) -> Result<()> {
    let done = wait::until(h, what, bound, || match read(m, reg) {
        Ok(v) => (v & bits == want).then_some(Ok(())),
        Err(e) => Some(Err(e)),
    })
    .await;
    if let Ok(result) = done {
        result?;
    }
    // linux: these polls are only logged on the way down.
    ignore(h, what, done);
    Ok(())
}
// Ports of the engines on the media NoC. linux: __power_off_core_kaanapali
const RESET_PORTS: u32 = 0x5fbf;
const RESET_WRITE: u32 = 0xffff_0000;
// linux: __power_off_core_kaanapali
async fn quiet_core<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
    shared: bool,
) -> Result<()> {
    let switch = read(m, r::CORE_GDSCR)?;
    // Off already, or the hardware no longer controls the switch.
    if switch & r::SWITCH_ON == 0 || (shared && switch & r::SWITCH_AUTO == 0) {
        return Ok(());
    }
    let gates = read(m, r::CORE_CLOCK)?;
    m.write(r::CORE_CLOCK, 0);
    settle(
        h,
        m,
        Wait::Idle,
        t.idle,
        r::CORE_IDLE,
        r::CORE_IDLE_ALL,
        r::CORE_IDLE_ALL,
    )
    .await?;
    low_power(h, m, t, Segment::Core).await?;
    m.write(r::NOC_RESET_REQ, RESET_WRITE);
    m.write(r::NOC_RESET_REQ, RESET_WRITE | RESET_PORTS);
    let acknowledged = |want| {
        settle(
            h,
            m,
            Wait::NocReset,
            t.noc,
            r::NOC_RESET_ACK,
            RESET_PORTS,
            want,
        )
    };
    acknowledged(RESET_PORTS).await?;
    m.write(r::NOC_RESET_SYNC, RESET_PORTS);
    m.write(r::NOC_RESET_SYNC, 0);
    m.write(r::NOC_RESET_REQ, RESET_WRITE);
    acknowledged(0).await?;
    m.write(r::NOC_RESET_REQ, 0);
    m.write(r::BRIDGE_RESET, 3);
    m.write(r::CORE_CLOCK, gates);
    Ok(())
}
// linux: __power_off_controller_kaanapali
async fn quiet_controller<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
) -> Result<()> {
    m.write(r::X2RPMH, 3);
    low_power(h, m, t, Segment::Processor).await?;
    low_power(h, m, t, Segment::Control).await?;
    m.write(r::BRIDGE_LPI, 0);
    settle(
        h,
        m,
        Wait::Bridge,
        t.bridge,
        r::BRIDGE_LPI_STATUS,
        u32::MAX,
        0,
    )
    .await?;
    let v = read(m, r::CORE_NOC_LPI)? | 1 << 4;
    m.write(r::CORE_NOC_LPI, v);
    read(m, r::CORE_NOC_LPI)?;
    wait::delay(h, t.pulse).await;
    m.write(r::CORE_NOC_LPI, v & !(1 << 4));
    Ok(())
}
