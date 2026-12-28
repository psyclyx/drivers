//! Firmware handoff and thermal monitoring.
use crate::{
    Error, Fault, Invalid, Peak, Result, Sample, Trips, Unsupported, Version, Wait, Zero,
    regs::{
        TSENS_CTRL, TSENS_EN, TSENS_HW_VER, TSENS_TM_0C_INT_STATUS, TSENS_TM_0C_THRESHOLDS,
        TSENS_TM_CRITICAL_CYCLE_MONITOR, TSENS_TM_CRITICAL_INT_EN, TSENS_TM_CRITICAL_INT_MASK,
        TSENS_TM_CRITICAL_WD_BARK, TSENS_TM_INT_EN, TSENS_TM_LOWER_INT_EN, TSENS_TM_PERSIST_MAX,
        TSENS_TM_PERSIST_MIN, TSENS_TM_SN_CRITICAL_THRESHOLD, TSENS_TM_SN_STATUS,
        TSENS_TM_SN_UPPER_LOWER_THRESHOLD, TSENS_TM_TRDY, TSENS_TM_UPPER_INT_EN,
        TSENS_TM_UPPER_LOWER_INT_CLEAR, TSENS_TM_UPPER_LOWER_INT_MASK,
    },
    regs::{bitmap, checked, pulse, read},
    wire::{decode, pair},
};
use hw::{
    Barrier, Bound, Diag, Fence, Field, Mmio, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait,
};
/// Controller and group recovery deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// First measurement round.
    pub first: Bound,
    /// Control register responsiveness.
    pub write: Bound,
    /// Firmware group reinitialization.
    pub reinit: Bound,
}

impl Timeouts {
    /// linux: tsens2xxx_get_temp. Five 500 us polls and two 100-attempt loops.
    pub const LINUX: Self = Self {
        first: Bound::new(us(2500), us(500)),
        write: Bound::new(ms(198), ms(2)),
        reinit: Bound::new(ms(198), ms(2)),
    };
}
/// TSENS features.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Freezing monitor wired.
    pub zero: bool,
    /// Report conversion-cycle interrupts.
    pub cycle: bool,
    /// Report watchdog bark.
    pub watchdog: bool,
    /// Wait for the first conversion round before a sample. Only the
    /// driver of the 2.6 blocks knows that bit.
    pub first_round: bool,
    /// Escalation threshold.
    pub watchdog_limit: u32,
    /// Conversion and recovery deadlines.
    pub timeouts: Timeouts,
}

impl Config {
    /// linux: data_tsens26xx. Supply the zero-crossing capability separately.
    pub const V26: Self = Self {
        zero: false,
        cycle: false,
        watchdog: true,
        first_round: true,
        watchdog_limit: 100,
        timeouts: Timeouts::LINUX,
    };
    /// linux: `data_tsens_v2`, `qcom,tsens-v2`: the seven blocks of the
    /// SM8850 (Canoe). Samples rely on their valid bit alone. The phone
    /// does not wire the freezing monitor.
    pub const V2: Self = Self {
        first_round: false,
        ..Self::V26
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No register accesses.
    Attached,
    /// Capturing firmware state.
    Starting,
    /// Monitoring enabled.
    Running,
    /// Group reset in progress.
    Recovering,
    /// Discover or recover again.
    Failed,
    /// Firmware state restored.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Starting => Handoff,
        Running => Running,
        Recovering => Reset,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Capabilities read from SROT.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// Enabled hardware sensor bitmap.
    pub sensors: u16,
}

#[derive(Clone, Copy)]
struct Image {
    en: u32,
    mask: u32,
    critical: u32,
    threshold: [u32; 16],
}
impl Image {
    const EMPTY: Self = Self {
        en: 0,
        mask: u32::MAX,
        critical: 0,
        threshold: [0; 16],
    };
}
/// One SROT and TM pair.
pub struct Controller<M> {
    srot: M,
    pub(crate) tm: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) sensors: u16,
    boot: Option<Image>,
    live: Image,
    pub(crate) generation: u64,
}
impl<M: Mmio> Controller<M> {
    /// Attach without touching either window.
    pub const fn new(srot: M, tm: M, cfg: Config) -> Self {
        Self {
            srot,
            tm,
            cfg,
            state: State::Attached,
            sensors: 0,
            boot: None,
            live: Image::EMPTY,
            generation: 0,
        }
    }
    /// Lifecycle state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Sensor availability, including the snapshot retained through recovery.
    pub fn detected(&self) -> Option<Detected> {
        self.boot.map(|_| Detected {
            sensors: self.sensors,
        })
    }
    pub(crate) fn invalidate_irqs(&mut self) {
        self.generation = self.generation.wrapping_add(1);
    }
    pub(crate) fn active(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else {
            Err(Error::Invalid(Invalid::State))
        }
    }
    fn sensor(&self, id: u8) -> Result<usize> {
        self.active()?;
        if id >= 16 || self.sensors & (1 << id) == 0 {
            return Err(Error::Invalid(Invalid::Sensor(id)));
        }
        Ok(usize::from(id))
    }
    pub(crate) fn discover(&self) -> Result<u16> {
        discover(&self.srot)
    }
    fn capture(&mut self) -> Result<()> {
        self.sensors = self.discover()?;
        let mut img = Image {
            en: read(&self.tm, TSENS_TM_INT_EN)?,
            mask: bitmap(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK)?,
            critical: bitmap(&self.tm, TSENS_TM_CRITICAL_INT_MASK)?,
            ..Image::EMPTY
        };
        for (i, t) in img.threshold.iter_mut().enumerate() {
            if self.sensors & (1 << i) != 0 {
                *t = read(&self.tm, TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(i, 4))?;
            }
        }
        self.boot = Some(img);
        self.live = img;
        self.live.mask |= pair(self.sensors);
        self.live.en |= TSENS_TM_UPPER_INT_EN | TSENS_TM_LOWER_INT_EN | TSENS_TM_CRITICAL_INT_EN;
        let bits = TSENS_TM_CRITICAL_WD_BARK | TSENS_TM_CRITICAL_CYCLE_MONITOR;
        self.live.critical &= !bits;
        if !self.cfg.cycle {
            self.live.critical |= TSENS_TM_CRITICAL_CYCLE_MONITOR;
        }
        if !self.cfg.watchdog {
            self.live.critical |= TSENS_TM_CRITICAL_WD_BARK;
        }
        Ok(())
    }
    fn install(&self, h: &(impl Barrier + ?Sized), img: &Image, restore: bool) -> Result<()> {
        let programmable = pair(self.sensors);
        if restore {
            checked(
                &self.tm,
                TSENS_TM_UPPER_LOWER_INT_MASK,
                img.mask | programmable,
                programmable,
            )?;
            h.fence(Fence::Full);
            for (i, &t) in img.threshold.iter().enumerate() {
                if self.sensors & (1 << i) != 0 {
                    checked(
                        &self.tm,
                        TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(i, 4),
                        t,
                        0x00ff_ffff,
                    )?;
                }
            }
            pulse(&self.tm, TSENS_TM_UPPER_LOWER_INT_CLEAR, pair(self.sensors));
            h.fence(Fence::Full);
        }
        checked(
            &self.tm,
            TSENS_TM_CRITICAL_INT_MASK,
            img.critical,
            u32::from(self.sensors) | TSENS_TM_CRITICAL_WD_BARK | TSENS_TM_CRITICAL_CYCLE_MONITOR,
        )?;
        checked(
            &self.tm,
            TSENS_TM_UPPER_LOWER_INT_MASK,
            img.mask,
            programmable,
        )?;
        h.fence(Fence::Full);
        self.tm.write(TSENS_TM_INT_EN, img.en);
        let got = read(&self.tm, TSENS_TM_INT_EN)?;
        if got != img.en {
            return Err(Error::Device(Fault::Enable(got)));
        }
        Ok(())
    }
    pub(crate) fn restore(&self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        self.install(h, &self.live, true)
    }
    /// Capture the masks and thresholds for later handback.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Detected> {
        if self.boot.is_some() {
            return Err(Error::Invalid(Invalid::State));
        }
        if self.cfg.watchdog && self.cfg.watchdog_limit == 0 {
            return Err(Error::Invalid(Invalid::Config));
        }
        self.invalidate_irqs();
        enter(h, &mut self.state, State::Starting);
        let r = self
            .capture()
            .and_then(|()| self.install(h, &self.live, false));
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        r.map(|()| Detected {
            sensors: self.sensors,
        })
    }
    /// linux: tsens2xxx_get_temp. A stuck converter returns a labelled
    /// timeout so the group owner can perform firmware recovery.
    pub async fn sample<H: Sleep + Diag + ?Sized>(&self, h: &H, id: u8) -> Result<Sample> {
        let i = self.sensor(id)?;
        if !self.cfg.first_round {
            return Sample::read(|| read(&self.tm, TSENS_TM_SN_STATUS.at(i, 4)));
        }
        sample(h, &self.tm, i, self.cfg.timeouts.first).await
    }
    /// Version of the block.
    pub fn version(&self) -> Result<Version> {
        read(&self.srot, TSENS_HW_VER).map(Version::from_bits)
    }
    /// Lowest and highest temperature that the block kept.
    pub fn peaks(&self) -> Result<[Option<Peak>; 2]> {
        self.active()?;
        if !self.version()?.has_peaks() {
            return Err(Unsupported::Peaks.into());
        }
        let peak = |r| read(&self.tm, r).map(Peak::from_bits);
        Ok([peak(TSENS_TM_PERSIST_MIN)?, peak(TSENS_TM_PERSIST_MAX)?])
    }
    /// Write trips, masks and enables again after a suspend that cut the
    /// power. IRQ handles from before are stale. linux: vendor
    /// `tsens_reinit()`, which does not restore the trips.
    pub fn resume<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.active()?;
        self.invalidate_irqs();
        if self.discover()? != self.sensors {
            enter(h, &mut self.state, State::Failed);
            return Err(Fault::Layout.into());
        }
        let r = self.restore(h);
        if r.is_err() {
            enter(h, &mut self.state, State::Failed);
        }
        r
    }
    /// Current zero-crossing state and firmware set points.
    pub fn zero(&self) -> Result<Zero> {
        self.active()?;
        if !self.cfg.zero {
            return Err(Error::Unsupported(Unsupported::Zero));
        }
        let r = read(&self.srot, TSENS_TM_0C_THRESHOLDS)?;
        Ok(Zero {
            status: read(&self.tm, TSENS_TM_0C_INT_STATUS)?,
            set: decode(r >> 12),
            reset: decode(r),
        })
    }
    /// Enabled trip pair. An acknowledged one-shot remains masked until rearmed.
    pub fn trips(&self, id: u8) -> Result<Trips> {
        let i = self.sensor(id)?;
        Ok(Trips::unpack(self.live.threshold[i], self.live.mask, id))
    }
    /// Replace both programmable interrupt levels.
    pub fn set_trips(&mut self, h: &(impl Barrier + ?Sized), id: u8, trips: Trips) -> Result<()> {
        let i = self.sensor(id)?;
        let value = trips.pack(self.live.threshold[i])?;
        let bit = 1u32 << id;
        let both = pair(bit as u16);
        // Another sensor's one-shot may be masked in the top half while
        // its delivery is queued. Preserve the actual register, and only
        // replace the bits belonging to this sensor in the saved image.
        let current = bitmap(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK)?;
        if (current ^ self.live.mask) & both != 0 {
            return Err(Invalid::Pending(id).into());
        }
        let disabled = current | both;
        let mut mask = disabled;
        if trips.low.is_some() {
            mask &= !bit;
        }
        if trips.high.is_some() {
            mask &= !(bit << 16);
        }
        checked(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK, disabled, both)?;
        h.fence(Fence::Full);
        let threshold = TSENS_TM_SN_UPPER_LOWER_THRESHOLD.at(i, 4);
        let update = checked(&self.tm, threshold, value, 0x00ff_ffff).and_then(|()| {
            pulse(&self.tm, TSENS_TM_UPPER_LOWER_INT_CLEAR, both);
            h.fence(Fence::Full);
            checked(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK, mask, both)
        });
        if let Err(error) = update {
            if error != Error::Gone {
                // Do not re-enable either comparator until the old pair
                // is back in hardware. Recover or stop if handback fails.
                let rollback = checked(&self.tm, threshold, self.live.threshold[i], 0x00ff_ffff)
                    .and_then(|()| {
                        h.fence(Fence::Full);
                        checked(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK, current, both)
                    });
                if let Err(e) = rollback {
                    self.state = State::Failed;
                    return Err(e);
                }
            }
            return Err(error);
        }
        self.live.mask = (self.live.mask & !both) | (mask & both);
        self.live.threshold[i] = value;
        Ok(())
    }
    /// Read the firmware-programmed critical threshold.
    pub fn critical(&self, id: u8) -> Result<i32> {
        let i = self.sensor(id)?;
        Ok(decode(read(
            &self.tm,
            TSENS_TM_SN_CRITICAL_THRESHOLD.at(i, 4),
        )?))
    }
    /// Rearm a critical one-shot after the platform has handled it.
    pub fn arm_critical(&mut self, id: u8) -> Result<()> {
        self.sensor(id)?;
        let bit = 1 << id;
        let mask = bitmap(&self.tm, TSENS_TM_CRITICAL_INT_MASK)?;
        if (mask ^ self.live.critical) & bit != 0 {
            return Err(Invalid::Pending(id).into());
        }
        checked(&self.tm, TSENS_TM_CRITICAL_INT_MASK, mask & !bit, bit)?;
        self.live.critical &= !bit;
        Ok(())
    }
    pub(crate) fn handled(&mut self, trips: u32, critical: u16, rearm: u32) -> Result<()> {
        self.live.mask |= trips | rearm;
        self.live.critical |= u32::from(critical);
        if rearm != 0 {
            let mask = bitmap(&self.tm, TSENS_TM_UPPER_LOWER_INT_MASK)?;
            checked(
                &self.tm,
                TSENS_TM_UPPER_LOWER_INT_MASK,
                mask & !rearm,
                rearm,
            )?;
            self.live.mask &= !rearm;
        }
        Ok(())
    }
    /// Return firmware masks and programmable thresholds.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        let boot = self.boot.as_ref().ok_or(Error::Invalid(Invalid::State))?;
        if let Err(e) = self.install(h, boot, true) {
            enter(h, &mut self.state, State::Failed);
            return Err(e);
        }
        self.boot = None;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}

fn discover<M: Mmio>(srot: &M) -> Result<u16> {
    let ctrl = read(srot, TSENS_CTRL)?;
    let sensors = (ctrl >> 3) as u16;
    if ctrl & TSENS_EN == 0 || sensors == 0 {
        return Err(Error::Unsupported(Unsupported::Disabled));
    }
    Ok(sensors)
}
async fn sample<M: Mmio, H: Sleep + Diag + ?Sized>(
    h: &H,
    tm: &M,
    i: usize,
    first: Bound,
) -> Result<Sample> {
    wait::bit(
        h,
        Wait::FirstRound,
        tm,
        TSENS_TM_TRDY,
        Field::bit(3),
        true,
        first,
    )
    .await?;
    Sample::read(|| read(tm, TSENS_TM_SN_STATUS.at(i, 4)))
}

/// Temperatures from a controller that somebody else configures, or that
/// runs as firmware left it. It never writes a register, so the windows
/// can be mapped read-only.
pub struct Reader<M> {
    tm: M,
    sensors: u16,
}
impl<M: Mmio> Reader<M> {
    /// Find the enabled sensors.
    pub fn new(srot: &M, tm: M) -> Result<Self> {
        let sensors = discover(srot)?;
        Ok(Self { tm, sensors })
    }
    /// Enabled hardware sensor bitmap.
    pub const fn sensors(&self) -> u16 {
        self.sensors
    }
    /// As [`Controller::sample`].
    pub async fn sample<H: Sleep + Diag + ?Sized>(
        &self,
        h: &H,
        first: Bound,
        id: u8,
    ) -> Result<Sample> {
        if id >= 16 || self.sensors & (1 << id) == 0 {
            return Err(Error::Invalid(Invalid::Sensor(id)));
        }
        sample(h, &self.tm, usize::from(id), first).await
    }
}

impl<M: Mmio> Reader<M> {
    /// As [`Controller::sample`] with [`Config::V2`]: no wait for the first
    /// round.
    pub fn sample_now(&self, id: u8) -> Result<Sample> {
        if id >= 16 || self.sensors & (1 << id) == 0 {
            return Err(Error::Invalid(Invalid::Sensor(id)));
        }
        Sample::read(|| read(&self.tm, TSENS_TM_SN_STATUS.at(usize::from(id), 4)))
    }
}

/// A calibrated TSENS input borrowed for a generic thermal consumer.
/// Sampling is read-only and can share a controller with other inputs.
pub struct Thermometer<'a, M> {
    controller: &'a Controller<M>,
    id: u8,
}
impl<M: Mmio> Controller<M> {
    /// Bind a discovered hardware sensor to the shared thermal interface.
    pub fn thermometer(&self, id: u8) -> Result<Thermometer<'_, M>> {
        self.sensor(id)?;
        Ok(Thermometer {
            controller: self,
            id,
        })
    }
}
impl<M: Mmio> thermal::Sensor for Thermometer<'_, M> {
    type Error = Error;
    async fn temperature<H: Sleep + Diag + ?Sized>(&mut self, (): &mut (), h: &H) -> Result<i32> {
        let sample = self.controller.sample(h, self.id).await?;
        if sample.quality == crate::Quality::Unstable {
            return Err(Fault::Unstable(self.id).into());
        }
        Ok(sample.milli)
    }
}
