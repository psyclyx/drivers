//! Resources outside the register aperture and the order in which the core
//! takes and returns them.
//!
//! linux: `__power_on_iris4` and `__power_off_iris4` in `msm_vidc_iris4.c`.
use crate::{Error, Fault, Invalid, Result, Timeouts, Wait, ctrl::read, regs as r};
use core::future::Future;
use hw::{Diag, Kind, Mmio, Reg, Sleep, ignore, wait};

/// Power domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Domain {
    /// Firmware processor and its bus, `iris-ctl`.
    Controller,
    /// Bitstream engine, `vcodec`.
    Codec,
    /// Pixel pipe, `vpp0` and `vpp1`.
    Pipe(u8),
    /// Professional video engine, `apv`.
    Apv,
}
/// Clock branch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Clock {
    /// `gcc_video_axi1_clk`.
    ControllerBus,
    /// `video_cc_mvs0c_freerun_clk`.
    ControllerFree,
    /// `video_cc_mvs0c_clk`.
    Controller,
    /// `gcc_video_axi0_clk`.
    CodecBus,
    /// `video_cc_mvs0_freerun_clk`.
    CodecFree,
    /// `video_cc_mvs0_clk`.
    Codec,
    /// `video_cc_mvs0b_clk`.
    Bitstream,
    /// `video_cc_mvs0_vpp0_clk` and `video_cc_mvs0_vpp1_clk`.
    Pipe(u8),
    /// `video_cc_mvs0a_clk`.
    Apv,
}
/// Block reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Line {
    /// `video_axi1_reset`.
    ControllerBus,
    /// `video_axi0_reset`.
    CodecBus,
    /// `video_mvs0c_freerun_reset`.
    ControllerFree,
    /// `video_mvs0_freerun_reset`.
    CodecFree,
}
/// Lifetime transition of the firmware, done by the secure world.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Firmware {
    /// Load, authenticate, protect the content ranges of the firmware and
    /// release from reset. linux: `fw_load`.
    Boot,
    /// Remember the state after the firmware agreed to power collapse.
    Suspend,
    /// Restore the state after power returned.
    Resume,
    /// Halt. Success means that all DMA has stopped.
    Shutdown,
}
/// Source clock rates of one level in Hz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rates {
    /// Pixel pipes.
    pub codec: u32,
    /// Professional video engine.
    pub apv: u32,
    /// Bitstream engine.
    pub bitstream: u32,
    /// Firmware processor.
    pub controller: u32,
}
/// Clock levels of the second canoe revision, slowest first.
/// linux: `canoe_clk_table_v2` in `msm_vidc_canoe.c`.
pub const CANOE_V2_LEVELS: [Rates; 8] = {
    const fn mhz(codec: u32, apv: u32, bitstream: u32, controller: u32) -> Rates {
        Rates {
            codec: codec * 1_000_000,
            apv: apv * 1_000_000,
            bitstream: bitstream * 1_000_000,
            controller: controller * 1_000_000,
        }
    }
    [
        mhz(240, 240, 240, 360),
        mhz(338, 338, 338, 507),
        mhz(420, 420, 420, 630),
        mhz(444, 444, 444, 666),
        mhz(533, 533, 533, 800),
        mhz(630, 630, 630, 1104),
        mhz(800, 630, 630, 1260),
        mhz(1000, 630, 850, 1260),
    ]
};

/// One resource operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Memory bandwidth vote in bytes per second, zero to release.
    Bandwidth(u64),
    /// Power domain on or off.
    Domain(Domain, bool),
    /// Give the codec domains to the firmware, or take them back.
    FirmwareControl(bool),
    /// Clock branch on or off.
    Clock(Clock, bool),
    /// Source rates of the selected level.
    Rate(Rates),
    /// Assert or release a reset.
    Reset(Line, bool),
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
    /// Levels with strictly rising codec rate.
    pub levels: &'a [Rates],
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
impl Policy<'_> {
    pub(crate) fn check(self) -> Result<()> {
        if self.peak == 0
            || self.levels.is_empty()
            || self.levels[0].codec == 0
            || self.levels.windows(2).any(|p| p[0].codec >= p[1].codec)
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
    /// Level a vote selects.
    pub fn rates(self, vote: Vote) -> Result<Rates> {
        if vote.bandwidth == 0 || vote.bandwidth > self.peak {
            return Err(Invalid::Rate.into());
        }
        self.levels
            .get(vote.level)
            .copied()
            .ok_or(Invalid::Rate.into())
    }
}

/// Grants recorded before each request and forgotten after each release,
/// so a cancelled sequence can always be unwound.
#[derive(Default)]
pub(crate) struct Held {
    domains: [bool; 5],
    clocks: [bool; 10],
    pub(crate) vote: Vote,
    pub(crate) firmware: bool,
    pub(crate) cache: bool,
    pub(crate) shared: bool,
}
const fn domain(d: Domain) -> usize {
    match d {
        Domain::Controller => 0,
        Domain::Codec => 1,
        Domain::Pipe(0) => 2,
        Domain::Pipe(_) => 3,
        Domain::Apv => 4,
    }
}
const fn clock(c: Clock) -> usize {
    match c {
        Clock::ControllerBus => 0,
        Clock::ControllerFree => 1,
        Clock::Controller => 2,
        Clock::CodecBus => 3,
        Clock::CodecFree => 4,
        Clock::Codec => 5,
        Clock::Bitstream => 6,
        Clock::Pipe(0) => 7,
        Clock::Pipe(_) => 8,
        Clock::Apv => 9,
    }
}
impl Held {
    async fn domain(&mut self, p: &mut impl Resources, d: Domain) -> Result<()> {
        self.domains[domain(d)] = true;
        apply(p, Step::Domain(d, true)).await
    }
    async fn clock(&mut self, p: &mut impl Resources, c: Clock) -> Result<()> {
        self.clocks[clock(c)] = true;
        apply(p, Step::Clock(c, true)).await
    }
    // A refused release stays in the ledger and is tried again by the next
    // shutdown.
    async fn domain_off(&mut self, h: &(impl Diag + ?Sized), p: &mut impl Resources, d: Domain) {
        if self.domains[domain(d)] {
            let result = apply(p, Step::Domain(d, false)).await;
            self.domains[domain(d)] = result.is_err();
            // linux: every gdsc_off failure in __power_off_iris4_* is logged
            // and cleared.
            ignore(h, Wait::Release, result);
        }
    }
    async fn clock_off(&mut self, h: &(impl Diag + ?Sized), p: &mut impl Resources, c: Clock) {
        if self.clocks[clock(c)] {
            let result = apply(p, Step::Clock(c, false)).await;
            self.clocks[clock(c)] = result.is_err();
            // linux: every clk_disable failure is logged and cleared.
            ignore(h, Wait::Release, result);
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

    /// Everything up to the first register write after power-up.
    pub(crate) async fn on(
        &mut self,
        h: &(impl Diag + ?Sized),
        regs: &impl Mmio,
        p: &mut impl Resources,
        policy: Policy<'_>,
        pipes: u8,
    ) -> Result<()> {
        let vote = policy.maximum();
        self.vote = vote;
        apply(p, Step::Bandwidth(vote.bandwidth)).await?;
        // linux: __power_on_iris4_controller
        self.domain(p, Domain::Controller).await?;
        for c in [
            Clock::ControllerBus,
            Clock::ControllerFree,
            Clock::Controller,
        ] {
            self.clock(p, c).await?;
        }
        // linux: __power_on_iris4_hardware
        self.domain(p, Domain::Codec).await?;
        let fuses = read(regs, r::EFUSE)?;
        let first = fuses & r::NO_PIPE0 == 0;
        if first {
            self.domain(p, Domain::Pipe(0)).await?;
        }
        if pipes > 1 {
            self.domain(p, Domain::Pipe(1)).await?;
        }
        self.shared = false;
        apply(p, Step::FirmwareControl(false)).await?;
        for c in [
            Clock::CodecBus,
            Clock::CodecFree,
            Clock::Codec,
            Clock::Bitstream,
        ] {
            self.clock(p, c).await?;
        }
        if first {
            self.clock(p, Clock::Pipe(0)).await?;
        }
        if pipes > 1 {
            self.clock(p, Clock::Pipe(1)).await?;
        }
        // linux: __power_on_iris4_apv. The engine is not used, but the
        // firmware expects its domain.
        if pipes > 1 && fuses & r::NO_APV == 0 {
            self.domain(p, Domain::Apv).await?;
            apply(p, Step::FirmwareControl(false)).await?;
            self.clock(p, Clock::Apv).await?;
        }
        let rate = apply(p, Step::Rate(policy.rates(vote)?)).await;
        // linux: __power_on_iris4 goes on at the reset rate.
        ignore(h, Wait::Rate, rate);
        Ok(())
    }
    pub(crate) async fn scale(
        &mut self,
        p: &mut impl Resources,
        policy: Policy<'_>,
        vote: Vote,
    ) -> Result<()> {
        let rates = policy.rates(vote)?;
        // Bandwidth rises before the clock and falls after it.
        if vote.bandwidth > self.vote.bandwidth {
            self.vote.bandwidth = vote.bandwidth;
            apply(p, Step::Bandwidth(vote.bandwidth)).await?;
        }
        if vote.level != self.vote.level {
            apply(p, Step::Rate(rates)).await?;
            self.vote.level = vote.level;
        }
        if vote.bandwidth < self.vote.bandwidth {
            apply(p, Step::Bandwidth(vote.bandwidth)).await?;
            self.vote.bandwidth = vote.bandwidth;
        }
        Ok(())
    }

    /// Return every grant. Registers are left alone when `regs` is `None`.
    /// linux: `__power_off_iris4`.
    pub(crate) async fn off<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        regs: Option<&impl Mmio>,
        p: &mut impl Resources,
        policy: Policy<'_>,
        t: &Timeouts,
        pipes: u8,
    ) -> Result<()> {
        // The registers answer only with these grants in place.
        let mut regs = regs.filter(|_| {
            self.domains[domain(Domain::Codec)] && self.clocks[clock(Clock::Controller)]
        });
        let mut gone = false;
        if regs.is_some() {
            let low = apply(p, Step::Rate(policy.levels[0])).await;
            ignore(h, Wait::Rate, low);
            let manual = apply(p, Step::FirmwareControl(false)).await;
            ignore(h, Wait::Release, manual);
        }
        if self.domains[domain(Domain::Apv)]
            && let Some(m) = regs
            && quiet_apv(h, m, t).await.is_err()
        {
            (regs, gone) = (None, true);
        }
        self.domain_off(h, p, Domain::Apv).await;
        self.clock_off(h, p, Clock::Apv).await;
        if let Some(m) = regs
            && quiet_codec(h, m, t, self.shared, pipes).await.is_err()
        {
            (regs, gone) = (None, true);
        }
        for i in [1, 0] {
            self.domain_off(h, p, Domain::Pipe(i)).await;
            self.clock_off(h, p, Clock::Pipe(i)).await;
        }
        self.domain_off(h, p, Domain::Codec).await;
        self.clock_off(h, p, Clock::Codec).await;
        self.clock_off(h, p, Clock::Bitstream).await;
        if let Some(m) = regs
            && quiet_controller(h, m, t).await.is_err()
        {
            (regs, gone) = (None, true);
        }
        let reset = self.domains[domain(Domain::Controller)] && pipes > 1;
        self.domain_off(h, p, Domain::Controller).await;
        if let Some(m) = regs {
            // Always-on register, reachable without the controller domain.
            match read(m, r::NOC_ARCG) {
                Ok(gates) => m.write(r::NOC_ARCG, gates | 1),
                Err(_) => gone = true,
            }
        }
        for c in [
            Clock::ControllerBus,
            Clock::CodecBus,
            Clock::ControllerFree,
            Clock::CodecFree,
            Clock::Controller,
        ] {
            self.clock_off(h, p, c).await;
        }
        if reset {
            const LINES: [Line; 4] = [
                Line::ControllerBus,
                Line::CodecBus,
                Line::ControllerFree,
                Line::CodecFree,
            ];
            for line in LINES {
                let result = apply(p, Step::Reset(line, true)).await;
                ignore(h, Wait::Release, result);
            }
            wait::delay(h, t.reset).await;
            for line in LINES.into_iter().rev() {
                let result = apply(p, Step::Reset(line, false)).await;
                ignore(h, Wait::Release, result);
            }
        }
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

// linux: the masked writes of AON_WRAPPER_*_LPI_CONTROL
fn mask(regs: &impl Mmio, reg: Reg<u32>, set: bool) -> Result<()> {
    let value = read(regs, reg)?;
    regs.write(reg, if set { value | r::LPI } else { value & !r::LPI });
    Ok(())
}
/// Ask one network-on-chip segment to stop. It denies the request while a
/// transfer is active, so the request is withdrawn and repeated.
async fn low_power<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
    control: Reg<u32>,
    status: Reg<u32>,
    denied: u32,
) -> Result<()> {
    mask(m, control, true)?;
    for _ in 0..t.attempts {
        let value = read(m, status)?;
        if value & r::LPI != 0 || value & denied == 0 {
            break;
        }
        mask(m, control, false)?;
        wait::delay(h, t.retry).await;
        mask(m, control, true)?;
    }
    let idle = wait::until(h, Wait::Noc, t.noc, || match read(m, status) {
        Ok(v) => (v & r::LPI != 0).then_some(Ok(())),
        Err(e) => Some(Err(e)),
    })
    .await;
    if let Ok(result) = idle {
        result?;
    }
    // linux: only logged in every caller, the reset follows either way.
    ignore(h, Wait::Noc, idle);
    mask(m, control, false)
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
    // linux: __read_register_with_poll_timeout results are only logged here.
    ignore(h, what, done);
    Ok(())
}
async fn reset_noc<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
    segments: u32,
) -> Result<()> {
    m.write(r::NOC_RESET_REQ, segments);
    settle(
        h,
        m,
        Wait::NocReset,
        t.noc,
        r::NOC_RESET_ACK,
        u32::MAX,
        segments,
    )
    .await?;
    m.write(r::NOC_RESET_SYNC, segments);
    m.write(r::NOC_RESET_SYNC, 0);
    m.write(r::NOC_RESET_REQ, 0);
    settle(h, m, Wait::NocReset, t.noc, r::NOC_RESET_ACK, u32::MAX, 0).await
}
// The bridges leave reset one side after the other.
fn reset_bridge(m: &impl Mmio, reg: Reg<u32>) {
    for value in [3, 2, 0] {
        m.write(reg, value);
    }
}
fn ungate(m: &impl Mmio, halted: u32) -> Result<()> {
    if read(m, r::CORE_CLOCK)? & halted != 0 {
        m.write(r::CORE_CLOCK, 0);
    }
    Ok(())
}
// linux: __power_off_iris4_apv
async fn quiet_apv<H: Sleep + Diag + ?Sized>(h: &H, m: &impl Mmio, t: &Timeouts) -> Result<()> {
    ungate(m, 1 << 1)?;
    low_power(h, m, t, r::CODEC_NOC_LPI, r::CODEC_NOC_LPI_STATUS, 6).await?;
    reset_noc(h, m, t, 0x0008_0200).await?;
    reset_bridge(m, r::APV_BRIDGE_RESET);
    Ok(())
}
// linux: __power_off_iris4_hardware
async fn quiet_codec<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
    shared: bool,
    pipes: u8,
) -> Result<()> {
    // With the domains under firmware control they are normally off already.
    if shared && read(m, r::CORE_POWER)? & r::POWERED == 0 {
        return Ok(());
    }
    let (idle, segments) = if pipes > 1 {
        (0x7103, 0x0007_0103)
    } else {
        (0x7101, 0x0005_0003)
    };
    ungate(m, 1)?;
    settle(h, m, Wait::Idle, t.idle, r::CODEC_IDLE, idle, idle).await?;
    low_power(h, m, t, r::CODEC_NOC_LPI, r::CODEC_NOC_LPI_STATUS, 6).await?;
    reset_noc(h, m, t, segments).await?;
    reset_bridge(m, r::BRIDGE_RESET);
    Ok(())
}
// linux: __power_off_iris4_controller
async fn quiet_controller<H: Sleep + Diag + ?Sized>(
    h: &H,
    m: &impl Mmio,
    t: &Timeouts,
) -> Result<()> {
    m.write(r::X2RPMH, 3);
    low_power(h, m, t, r::CPU_NOC_LPI, r::CPU_NOC_LPI_STATUS, 2).await?;
    low_power(h, m, t, r::CTL_NOC_LPI, r::CTL_NOC_LPI_STATUS, 6).await?;
    m.write(r::BRIDGE_LPI, 0);
    settle(h, m, Wait::Bridge, t.noc, r::BRIDGE_LPI_STATUS, u32::MAX, 0).await
}
