//! PWM bank and LUT ownership. linux: drivers/pwm/pwm-qti-lpg.c.
use crate::{
    Clock, Error, Fault, Invalid, Ramp, Result, Unsupported,
    error::bus,
    regs::{
        EN_OUT_BIT, EN_RAMP_GEN_MASK, HI_LO_IDX_MASK, LPG_LUT_COUNT_MAX, LUT_VALUE_MSB_MASK,
        PWM_EN_GLITCH_REMOVAL_MASK, PWM_FREQ_EXPONENT_MASK, PWM_FREQ_PREDIV_MASK,
        PWM_SRC_SELECT_MASK, PWM_VALUE_MSB_HI_RES_MASK, PWM_VALUE_MSB_MASK, PWM_VALUE_SYNC,
        REG_ENABLE_CONTROL, REG_HI_INDEX, REG_LO_INDEX, REG_LUT_1_LSB, REG_LUT_RAMP_CONTROL,
        REG_PATTERN_CONFIG, REG_PAUSE_HI_MULTIPLIER, REG_PAUSE_LO_MULTIPLIER, REG_PERPH_SUBTYPE,
        REG_PWM_FREQ_PREDIV_CLK, REG_PWM_SIZE_CLK, REG_PWM_SYNC, REG_PWM_TYPE_CONFIG,
        REG_PWM_VALUE_LSB, REG_PWM_VALUE_MSB, REG_RAMP_STEP_DURATION_LSB,
        REG_RAMP_STEP_DURATION_MSB, SDAM_CHANNEL, SDAM_CHANNEL_STRIDE, SDAM_CHANNELS, SDAM_CONFIG,
        SDAM_COUNTER, SDAM_EN, SDAM_END, SDAM_LUT_COUNT_MAX, SDAM_PAUSE_HI, SDAM_PAUSE_LO,
        SDAM_SEQ_EN, SDAM_START, SDAM_STEP, SDAM_TABLE, SDAM_TABLE_INDEX, SDAM_TRIG_CLR,
        SDAM_TRIG_SET, SUBTYPE_HI_RES, SUBTYPE_PWM,
    },
    wire::{FIRMWARE_PERIOD_NS, level},
};
use hw::{Diag, Sleep, lifecycle::enter};
use pwm::{Pattern, Pwm, Signal};
use spmi::{Peripheral, Spmi};
/// Where the bank keeps its patterns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Memory {
    /// LUT peripheral page with a ramp generator per channel.
    Lut(Peripheral),
    /// Two SDAM pages read by the PMIC firmware. Only the first three
    /// channels have settings there. linux: lpg_init_sdam.
    Sdam {
        /// Channel settings, `lpg_chan_sdam`.
        channels: Peripheral,
        /// Entries, `lut_sdam`.
        table: Peripheral,
    },
}
impl Memory {
    const fn entries(self) -> u8 {
        match self {
            Self::Lut(_) => LPG_LUT_COUNT_MAX,
            Self::Sdam { .. } => SDAM_LUT_COUNT_MAX,
        }
    }
    const fn pages(self) -> [Peripheral; 2] {
        match self {
            Self::Lut(p) => [p, p],
            Self::Sdam { channels, table } => [channels, table],
        }
    }
    fn code(self, clock: Clock, percent: u8) -> Result<u16> {
        match self {
            Self::Lut(_) => clock.entry(percent),
            Self::Sdam { .. } => level(percent).map(u16::from),
        }
    }
}
/// One hardware bank with channels in physical order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<const N: usize> {
    /// Individual channel pages.
    pub pages: [Peripheral; N],
    /// Shared pattern table.
    pub lut: Option<Memory>,
    /// First entry for each ramp.
    pub origin: [u8; N],
    /// Group of channels to synchronize on pattern start. Zero with SDAM.
    pub synchronized: u8,
}

/// Firmware handoff before disabling the outputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected<const N: usize> {
    /// PWM or LPG subtype per page.
    pub subtypes: [u8; N],
    /// Channels initially enabled.
    pub enabled: u8,
}

/// Effective hardware settings for one running output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output {
    /// Actual clock tuple.
    pub clock: Clock,
    /// Fixed duty value, zero for a ramp.
    pub duty: u16,
    /// Modulation settings.
    pub ramp: Option<Ramp>,
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No bus access.
    New,
    /// Bank off.
    Idle,
    /// Applying a change, recover with stop.
    Changing,
    /// One or more outputs running.
    Active,
    /// Bank released.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Idle => Configured,
        Changing => Configured,
        Active => Running,
        Stopped => Stopped,
    }
}
/// One owner for all live LUT references.
pub struct Controller<const N: usize> {
    cfg: Config<N>,
    state: State,
    detected: Option<Detected<N>>,
    outputs: [Option<Output>; N],
    lut: [u16; SDAM_LUT_COUNT_MAX as usize],
}
impl<const N: usize> Controller<N> {
    /// Check page uniqueness, LUT assignments and ramp group.
    pub fn new(cfg: Config<N>) -> Result<Self> {
        if N == 0 || N > 8 || u16::from(cfg.synchronized) >= (1u16 << N) {
            return Err(Invalid::Config.into());
        }
        let entries = cfg.lut.map_or(LPG_LUT_COUNT_MAX, Memory::entries);
        if let Some(Memory::Sdam { channels, table }) = cfg.lut
            && (channels == table || cfg.synchronized != 0)
        {
            return Err(Invalid::Config.into());
        }
        for (i, &p) in cfg.pages.iter().enumerate() {
            if cfg.pages[..i].contains(&p)
                || cfg.lut.is_some_and(|m| m.pages().contains(&p))
                || cfg.origin[i] >= entries
            {
                return Err(Invalid::Config.into());
            }
        }
        Ok(Self {
            cfg,
            state: State::New,
            detected: None,
            outputs: [None; N],
            lut: [u16::MAX; SDAM_LUT_COUNT_MAX as usize],
        })
    }
    /// Lifecycle of the shared bank.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Handoff snapshot.
    pub const fn detected(&self) -> Option<Detected<N>> {
        self.detected
    }
    /// Settings of one running output.
    pub fn output(&self, channel: u8) -> Option<Output> {
        self.outputs.get(usize::from(channel)).copied().flatten()
    }
    /// Read the hardware subtypes, then gate all channels to take ownership.
    /// linux: qpnp_lpg_parse_dt and qpnp_lpg_pwm_disable.
    pub async fn start(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<Detected<N>> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let mut d = Detected {
            subtypes: [0; N],
            enabled: 0,
        };
        for (i, p) in self.cfg.pages.iter().copied().enumerate() {
            d.subtypes[i] = p.byte(b, h, REG_PERPH_SUBTYPE).await.map_err(bus)?;
            if p.byte(b, h, REG_ENABLE_CONTROL).await.map_err(bus)? & EN_OUT_BIT != 0 {
                d.enabled |= 1 << i;
            }
        }
        self.detected = Some(d);
        enter(h, &mut self.state, State::Changing);
        self.quiet(b, h).await?;
        self.lut.fill(u16::MAX);
        self.outputs.fill(None);
        enter(h, &mut self.state, State::Idle);
        Ok(d)
    }
    /// Stop the pattern firmware and gate every channel.
    async fn quiet(
        &self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if let Some(Memory::Sdam { channels, .. }) = self.cfg.lut {
            for i in 0..SDAM_CHANNELS.min(N as u8) {
                set(b, h, channels, sdam(i, SDAM_EN), 0xff, 0).await?;
            }
            firmware(b, h, channels, false).await?;
        }
        for p in self.cfg.pages {
            gate(b, h, p).await?;
        }
        Ok(())
    }
    /// Another channel than `i` runs a pattern.
    fn peer(&self, i: usize) -> Option<Ramp> {
        let mut others = self.outputs.iter().enumerate().filter(|&(j, _)| j != i);
        others.find_map(|(_, out)| out.and_then(|o| o.ramp))
    }
    fn plan(&self, i: usize, signal: Signal<'_>) -> Result<Option<Output>> {
        if !matches!(self.state, State::Active | State::Idle) {
            return Err(Invalid::State.into());
        }
        if i >= N {
            return Err(Invalid::Channel(i as u8).into());
        }
        let subtype = self.detected.ok_or(Invalid::State)?.subtypes[i];
        let output = match signal {
            Signal::Off => return Ok(None),
            Signal::Fixed(p) => {
                let clock = Clock::nearest_for(subtype, p.period_ns)?;
                Output {
                    clock,
                    duty: clock.duty(p)?,
                    ramp: None,
                }
            }
            Signal::Modulated { period_ns, pattern } => {
                let origin = self.cfg.origin[i];
                let memory = self.cfg.lut.ok_or(Unsupported::Pattern)?;
                let ramp = match memory {
                    Memory::Lut(_) if matches!(subtype, SUBTYPE_PWM | SUBTYPE_HI_RES) => {
                        return Err(Unsupported::Pattern.into());
                    }
                    Memory::Lut(_) => Ramp::new(origin, pattern)?,
                    Memory::Sdam { .. } if i >= usize::from(SDAM_CHANNELS) => {
                        return Err(Unsupported::Pattern.into());
                    }
                    Memory::Sdam { .. } if period_ns != FIRMWARE_PERIOD_NS => {
                        return Err(Unsupported::Firmware.into());
                    }
                    Memory::Sdam { .. } => {
                        let ramp = Ramp::firmware(origin, pattern)?;
                        if self.peer(i).is_some_and(|r| r.pace() != ramp.pace()) {
                            return Err(Invalid::Pace.into());
                        }
                        ramp
                    }
                };
                let clock = Clock::nearest_for(subtype, period_ns)?;
                for (index, &percent) in (ramp.low..=ramp.high).zip(pattern.percent) {
                    let live = self.outputs.iter().enumerate().any(|(j, out)| {
                        j != i && out.and_then(|o| o.ramp).is_some_and(|r| r.contains(index))
                    });
                    if live && memory.code(clock, percent)? != self.lut[usize::from(index)] {
                        return Err(Invalid::Conflict(index).into());
                    }
                }
                Output {
                    clock,
                    duty: 0,
                    ramp: Some(ramp),
                }
            }
        };
        Ok(Some(output))
    }
    /// Check a prospective change without altering the bank.
    pub fn check(&self, channel: u8, signal: Signal<'_>) -> Result<Option<Output>> {
        self.plan(usize::from(channel), signal)
    }
    /// Enable, adjust, or release a single PWM. For changes confined to
    /// the fixed duty register use shadow synchronization without gating.
    /// linux: qpnp_lpg_pwm_apply, qpnp_lpg_pwm_set_output_type.
    pub async fn apply(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        channel: u8,
        signal: Signal<'_>,
    ) -> Result<()> {
        let i = usize::from(channel);
        let output = self.plan(i, signal)?;
        let page = self.cfg.pages[i];
        let old = self.outputs[i];
        if old == output && !matches!(signal, Signal::Modulated { .. }) {
            return Ok(());
        }
        enter(h, &mut self.state, State::Changing);
        let live = old.zip(output).is_some_and(|(previous, next)| {
            previous.clock == next.clock && previous.ramp.is_none() && next.ramp.is_none()
        });
        if old.is_some_and(|o| o.ramp.is_some())
            && let Some(Memory::Sdam { channels, .. }) = self.cfg.lut
        {
            set(b, h, channels, sdam(channel, SDAM_EN), 0xff, 0).await?;
            if self.peer(i).is_none() {
                firmware(b, h, channels, false).await?;
            }
        }
        if old.is_some() && !live {
            gate(b, h, page).await?;
        }
        if let Some(out) = output {
            let subtype = self.detected.ok_or(Invalid::State)?.subtypes[i];
            if !live {
                let [size, div] = out.clock.encode(subtype);
                set(
                    b,
                    h,
                    page,
                    REG_PWM_SIZE_CLK,
                    Clock::size_mask(subtype) | Clock::source_mask(subtype),
                    size,
                )
                .await?;
                set(
                    b,
                    h,
                    page,
                    REG_PWM_FREQ_PREDIV_CLK,
                    PWM_FREQ_PREDIV_MASK | PWM_FREQ_EXPONENT_MASK,
                    div,
                )
                .await?;
            }
            if let (Some(ramp), Signal::Modulated { pattern, .. }) = (out.ramp, signal) {
                self.write_table(b, h, out.clock, ramp, pattern).await?;
                if let Some(Memory::Sdam { channels, .. }) = self.cfg.lut {
                    write_firmware(b, h, channels, channel, ramp).await?;
                } else {
                    write_ramp(b, h, page, ramp).await?;
                }
            } else {
                let [lo, hi] = out.duty.to_le_bytes();
                let mask = if subtype == SUBTYPE_HI_RES {
                    PWM_VALUE_MSB_HI_RES_MASK
                } else {
                    PWM_VALUE_MSB_MASK
                };
                set(b, h, page, REG_PWM_VALUE_MSB, mask, hi).await?;
                set(b, h, page, REG_PWM_VALUE_LSB, 0xff, lo).await?;
                page.write(b, h, REG_PWM_SYNC, &[PWM_VALUE_SYNC])
                    .await
                    .map_err(bus)?;
            }
            if !live {
                let src = if out.ramp.is_some() {
                    EN_RAMP_GEN_MASK
                } else {
                    PWM_SRC_SELECT_MASK
                };
                set(
                    b,
                    h,
                    page,
                    REG_PWM_TYPE_CONFIG,
                    PWM_EN_GLITCH_REMOVAL_MASK,
                    PWM_EN_GLITCH_REMOVAL_MASK,
                )
                .await?;
                set(
                    b,
                    h,
                    page,
                    REG_ENABLE_CONTROL,
                    EN_OUT_BIT | PWM_SRC_SELECT_MASK | EN_RAMP_GEN_MASK,
                    EN_OUT_BIT | src,
                )
                .await?;
                if out.ramp.is_some() {
                    self.start_ramps(b, h, i).await?;
                }
            }
        }
        self.outputs[i] = output;
        enter(
            h,
            &mut self.state,
            if self.outputs.iter().any(Option::is_some) {
                State::Active
            } else {
                State::Idle
            },
        );
        Ok(())
    }
    async fn write_table(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        clock: Clock,
        ramp: Ramp,
        pattern: Pattern<'_>,
    ) -> Result<()> {
        let memory = self.cfg.lut.ok_or(Unsupported::Pattern)?;
        for (index, &percent) in (ramp.low..=ramp.high).zip(pattern.percent) {
            let value = memory.code(clock, percent)?;
            let entry = &mut self.lut[usize::from(index)];
            if *entry != value {
                let [lo, hi] = value.to_le_bytes();
                match memory {
                    Memory::Lut(page) => {
                        let offset = REG_LUT_1_LSB + 2 * index;
                        set(b, h, page, offset, 0xff, lo).await?;
                        set(b, h, page, offset + 1, LUT_VALUE_MSB_MASK, hi).await?;
                    }
                    Memory::Sdam { table, .. } => {
                        set(b, h, table, SDAM_TABLE + index, 0xff, lo).await?;
                    }
                }
                *entry = value;
            }
        }
        Ok(())
    }
    /// Re-arm already active synchronized peers and issue one ramp start.
    /// linux: qpnp_lpg_pwm_src_enable.
    async fn start_ramps(
        &self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
        i: usize,
    ) -> Result<()> {
        let page = match self.cfg.lut.ok_or(Unsupported::Pattern)? {
            Memory::Lut(page) => page,
            Memory::Sdam { channels, .. } => {
                if self.peer(i).is_none() {
                    firmware(b, h, channels, true).await?;
                }
                return Ok(());
            }
        };
        let mut mask = 1 << i;
        let group = self.cfg.synchronized;
        if mask & group != 0 {
            for (j, peer) in self.cfg.pages.iter().copied().enumerate() {
                if i != j
                    && group & (1 << j) != 0
                    && self.outputs[j].is_some_and(|o| o.ramp.is_some())
                {
                    set(b, h, peer, REG_ENABLE_CONTROL, EN_OUT_BIT, 0).await?;
                    set(b, h, peer, REG_ENABLE_CONTROL, EN_OUT_BIT, EN_OUT_BIT).await?;
                    mask |= 1 << j;
                }
            }
        }
        page.write(b, h, REG_LUT_RAMP_CONTROL, &[mask])
            .await
            .map_err(bus)
    }
    /// Release all outputs. Safe after a failed write or canceled change.
    pub async fn stop(
        &mut self,
        b: &mut (impl Spmi + ?Sized),
        h: &(impl Sleep + Diag + ?Sized),
    ) -> Result<()> {
        if self.detected.is_some() {
            enter(h, &mut self.state, State::Changing);
            self.quiet(b, h).await?;
            self.outputs.fill(None);
            self.detected = None;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl<B: Spmi + ?Sized, const N: usize> Pwm<B> for Controller<N> {
    type Error = Error;
    async fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        channel: u8,
        signal: Signal<'_>,
    ) -> Result<()> {
        Self::apply(self, b, h, channel, signal).await
    }
}
const fn sdam(channel: u8, register: u8) -> u8 {
    SDAM_CHANNEL + SDAM_CHANNEL_STRIDE * channel + register
}
/// Start or stop the pattern firmware.
/// linux: lpg_set_pbs_trigger, lpg_clear_pbs_trigger.
async fn firmware(
    b: &mut (impl Spmi + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    page: Peripheral,
    on: bool,
) -> Result<()> {
    set(b, h, page, SDAM_SEQ_EN, 0xff, u8::from(on)).await?;
    let trigger = if on { SDAM_TRIG_SET } else { SDAM_TRIG_CLR };
    page.write(b, h, trigger, &[1]).await.map_err(bus)
}
/// Settings of one channel, its enable last because the firmware may
/// already run for a peer. linux: lpg_sdam_apply_lut_control.
async fn write_firmware(
    b: &mut (impl Spmi + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    page: Peripheral,
    channel: u8,
    ramp: Ramp,
) -> Result<()> {
    for (offset, value) in [
        (sdam(channel, SDAM_COUNTER), 0),
        (sdam(channel, SDAM_CONFIG), ramp.control),
        (sdam(channel, SDAM_END), SDAM_TABLE_INDEX + ramp.high),
        (sdam(channel, SDAM_START), SDAM_TABLE_INDEX + ramp.low),
        (SDAM_STEP, ramp.pace()),
        (sdam(channel, SDAM_PAUSE_HI), ramp.pause_high),
        (sdam(channel, SDAM_PAUSE_LO), ramp.pause_low),
        (sdam(channel, SDAM_EN), 1),
    ] {
        set(b, h, page, offset, 0xff, value).await?;
    }
    Ok(())
}
async fn gate(
    b: &mut (impl Spmi + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    p: Peripheral,
) -> Result<()> {
    set(
        b,
        h,
        p,
        REG_ENABLE_CONTROL,
        EN_OUT_BIT | EN_RAMP_GEN_MASK,
        0,
    )
    .await?;
    set(b, h, p, REG_PWM_TYPE_CONFIG, PWM_EN_GLITCH_REMOVAL_MASK, 0).await
}
async fn set(
    b: &mut (impl Spmi + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    p: Peripheral,
    r: u8,
    mask: u8,
    value: u8,
) -> Result<()> {
    if !p.update_checked(b, h, r, mask, value).await.map_err(bus)? {
        return Err(Fault::Readback(r).into());
    }
    Ok(())
}
/// linux: qpnp_lpg_set_ramp_config.
async fn write_ramp(
    b: &mut (impl Spmi + ?Sized),
    h: &(impl Sleep + Diag + ?Sized),
    p: Peripheral,
    ramp: Ramp,
) -> Result<()> {
    let [lo, hi] = ramp.step_ms.to_le_bytes();
    for (offset, mask, value) in [
        (REG_RAMP_STEP_DURATION_LSB, 0xff, lo),
        (REG_RAMP_STEP_DURATION_MSB, 0xff, hi),
        (REG_HI_INDEX, HI_LO_IDX_MASK, ramp.high),
        (REG_LO_INDEX, HI_LO_IDX_MASK, ramp.low),
        (REG_PAUSE_HI_MULTIPLIER, 0xff, ramp.pause_high),
        (REG_PAUSE_LO_MULTIPLIER, 0xff, ramp.pause_low),
        (REG_PATTERN_CONFIG, 0x1f, ramp.control),
    ] {
        set(b, h, p, offset, mask, value).await?;
    }
    Ok(())
}
