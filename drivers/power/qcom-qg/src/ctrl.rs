//! PMIC5 QG worker. linux: qpnp-qg.c, qg-util.c.
use crate::{
    Batch, Error, Esr, Fault, Invalid, Range, Result, Sample, Sampling, SleepConfig, Wait,
    error::bus, wire,
};
use hw::{Bound, Diag, Sleep, lifecycle::enter, time::ms, wait::Paced};
use spmi::{Peripheral, Spmi};
mod acquisition;
mod sleep;

const TYPE: u8 = 4;
const STATUS: u8 = 8;
const STICKY: u8 = 9;
const COUNT: u8 = 0x0a;
const STATUS4: u8 = 0x0b;
const HOLD: u8 = 0x41;
const BURST: u8 = 0x42;
const MODE: u8 = 0x43;
const EMPTY: u8 = 0x4b;
const S2: u8 = 0x51;
const TRIGGER: u8 = 0x68;
const PRE_ESR: u8 = 0x78;
const AVERAGE: u8 = 0x80;
const ACCUM: u8 = 0x88;
const VOLT: u8 = 0x90;
const CURRENT: u8 = 0xa0;
const SOC: u8 = 0xbf;
const LAST_V: u8 = 0xc0;
const LAST_I: u8 = 0xc6;
/// Timing of the measurement engine.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Completion polling of one ESR pulse.
    pub esr: Bound,
}
impl Timeouts {
    /// linux: qg_esr_estimate.
    pub const LINUX: Self = Self {
        esr: Bound::new(ms(500), ms(50)),
    };
}
/// Timing of a battery insertion or explicit S7 conversion.
#[derive(Debug, Clone, Copy)]
pub struct Restart {
    /// Minimum time with the measurement engine held.
    pub hold: core::time::Duration,
    /// Minimum time after release.
    pub settle: core::time::Duration,
    /// Wait for QG_OK.
    pub ready: Bound,
}
impl Restart {
    /// linux: qg_reset and qg_handle_battery_insertion.
    pub const LINUX: Self = Self {
        hold: ms(20),
        settle: ms(20),
        ready: Bound::new(ms(4000), ms(200)),
    };
}
/// Gauge settings.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// SPMI page of the gauge.
    pub page: Peripheral,
    /// Correct 32 kHz timing to 32764 Hz. PM6150 uses the correction.
    pub clock_adjust: bool,
    /// Hardware deadlines.
    pub timeouts: Timeouts,
}
/// Open-circuit sample register pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Origin {
    /// S7 power-on measurement.
    PowerOn,
    /// Qualified S3 measurement.
    Sleep,
}
/// STATUS1, sticky STATUS2 and current IRQ lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    /// STATUS1.
    pub status: u8,
    /// STATUS2 just before clear.
    pub sticky: u8,
    /// Live interrupt bits.
    pub lines: u8,
}
impl Events {
    /// Current physical presence.
    pub const fn present(self) -> bool {
        self.status & 1 != 0
    }
    /// Good open-circuit voltage available.
    pub const fn good_ocv(self) -> bool {
        self.sticky & 2 != 0
    }
    /// A removal occurred.
    pub const fn removed(self) -> bool {
        self.sticky & 8 != 0
    }
    /// Gauge ready after pack insertion or reset.
    pub const fn ready(self) -> bool {
        self.status & 0x80 != 0
    }
    /// Empty comparator line.
    pub const fn empty(self) -> bool {
        self.lines & 4 != 0
    }
    /// FIFO update done.
    pub const fn fifo(self) -> bool {
        self.lines & 8 != 0
    }
    /// Battery below low threshold.
    pub const fn low(self) -> bool {
        self.lines & 2 != 0
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Gauge unprobed.
    Attached,
    /// Checking the ADC range and releasing stale holds.
    Probing,
    /// Gauge available.
    Running,
    /// Measurement or configuration in progress.
    Holding,
    /// Bus released during host sleep. Background sampling continues.
    Suspended,
    /// Sampling continues in hardware.
    Stopped,
    /// Start again before accessing the gauge.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Probing => Handoff,
        Running => Running,
        Holding => Configured,
        Suspended => Stopped,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Exclusive owner of the gauge and its latches.
pub struct Controller {
    cfg: Config,
    state: State,
    range: Option<Range>,
    pending: Option<Batch>,
}
impl Controller {
    /// Attach without a transaction.
    pub const fn new(cfg: Config) -> Self {
        Self {
            cfg,
            state: State::Attached,
            range: None,
            pending: None,
        }
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    fn active(&self) -> Result<Range> {
        self.range
            .filter(|_| self.state == State::Running)
            .ok_or(Error::Invalid(Invalid::State))
    }
    async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        bytes: &mut [u8],
    ) -> Result<()> {
        self.cfg.page.read(b, h, r, bytes).await.map_err(bus)
    }
    async fn update<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        r: u8,
        mask: u8,
        v: u8,
    ) -> Result<()> {
        self.cfg.page.update(b, h, r, mask, v).await.map_err(bus)?;
        Ok(())
    }
    async fn present<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.cfg.page.byte(b, h, STATUS).await.map_err(bus)? & 1 == 0 {
            return Err(Error::Device(Fault::Missing));
        }
        Ok(())
    }
    async fn same_pack<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut pair = [0; 2];
        self.read(b, h, STATUS, &mut pair).await?;
        let [status, sticky] = pair;
        let events = Events {
            status,
            sticky,
            lines: 0,
        };
        if !events.present() || events.removed() {
            return Err(Fault::Missing.into());
        }
        Ok(())
    }
    /// Read the battery identification pin between two presence checks.
    /// A sticky removal invalidates the result, even after reinsertion.
    /// Drain prior removal events and discard old pack data first. This
    /// call leaves all sticky flags intact. The ADC owns recovery from
    /// an interrupted or timed-out conversion.
    pub async fn battery_id<
        B: Spmi + ?Sized,
        H: Sleep + Diag + ?Sized,
        A: adc::Voltage<B> + ?Sized,
    >(
        &mut self,
        b: &mut B,
        h: &H,
        adc: &mut A,
        channel: A::Channel,
    ) -> Result<Option<crate::lut::BatteryId>> {
        self.active()?;
        self.same_pack(b, h).await?;
        let uv = adc.microvolts(b, h, channel).await.map_err(bus)?;
        self.same_pack(b, h).await?;
        Ok(crate::lut::BatteryId::from_uv(uv))
    }
    async fn begin<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        r: u8,
    ) -> Result<()> {
        enter(h, &mut self.state, State::Holding);
        // QG master hold requires a new rising edge.
        if r == HOLD {
            self.checked(b, h, HOLD, 1, 0).await?;
        }
        self.checked(b, h, r, 1, 1).await
    }
    async fn finish<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized, T>(
        &mut self,
        b: &mut B,
        h: &H,
        r: u8,
        result: Result<T>,
    ) -> Result<T> {
        let cleanup = if matches!(result, Err(Error::Gone)) {
            Err(Error::Gone)
        } else {
            self.checked(b, h, r, 1, 0).await
        };
        enter(
            h,
            &mut self.state,
            if cleanup.is_ok() && result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        cleanup?;
        result
    }
    /// Probe type and ADC subtype before clearing abandoned holds.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Range> {
        self.range = None;
        enter(h, &mut self.state, State::Probing);
        let result = async {
            let mut data = [0; 2];
            self.read(b, h, TYPE, &mut data).await?;
            let range = Range::detect(data)?;
            self.checked(b, h, BURST, 1, 0).await?;
            self.checked(b, h, HOLD, 1, 0).await?;
            self.range = Some(range);
            Ok(range)
        }
        .await;
        enter(
            h,
            &mut self.state,
            if result.is_ok() {
                State::Running
            } else {
                State::Failed
            },
        );
        result
    }
    /// Apply S2 and optional S3 settings under master hold. Changes to
    /// the parallel current path share the same hold interval.
    pub async fn configure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        sampling: Sampling,
        sleep: Option<SleepConfig>,
        parallel: bool,
    ) -> Result<()> {
        self.active()?;
        let [mode, period] = sampling.encode()?;
        let fields = sleep.map(|s| s.encode(sampling)).transpose()?;
        let result = async {
            self.begin(b, h, HOLD).await?;
            self.checked(b, h, S2, 0x3f, mode).await?;
            self.checked(b, h, S2 + 1, u8::MAX, period).await?;
            self.checked(b, h, MODE, 128, if parallel { 128 } else { 0 })
                .await?;
            if let Some([timer, trend, len, start, end]) = fields {
                self.checked(b, h, 0x59, 7, timer).await?;
                self.checked(b, h, 0x5c, 0x3f, trend).await?;
                self.checked(b, h, 0x5d, 7, len).await?;
                self.write_pair(b, h, 0x5e, [start, end]).await?;
            }
            Ok(())
        }
        .await;
        self.finish(b, h, HOLD, result).await
    }
    /// Set low and empty thresholds for the active temperature band.
    pub async fn thresholds<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        empty_mv: u16,
        low_mv: u16,
    ) -> Result<()> {
        self.active()?;
        if low_mv > 12_750 || empty_mv / 50 >= low_mv / 50 {
            return Err(Error::Invalid(Invalid::Voltage));
        }
        let thresholds = [(empty_mv / 50) as u8, (low_mv / 50) as u8];
        self.write_pair(b, h, EMPTY, thresholds).await
    }
    /// Mirror a qualified SOC into the monotonic gauge register.
    pub async fn set_soc<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        percent: u8,
    ) -> Result<()> {
        self.active()?;
        let value = wire::monotonic(percent).ok_or(Error::Invalid(Invalid::Soc))?;
        self.cfg.page.write(b, h, SOC, &[value]).await.map_err(bus)
    }
    /// The SOC percentage last mirrored with [`Self::set_soc`]. It may
    /// be an earlier owner's value. The gauge itself never updates it.
    pub async fn soc<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u8> {
        self.active()?;
        let raw = self.cfg.page.byte(b, h, SOC).await.map_err(bus)?;
        Ok(wire::percent(raw))
    }
    /// Read events, clearing the sticky flags with zero after all reads.
    pub async fn events<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        self.active()?;
        let value = self.read_events(b, h).await?;
        self.clear_events(b, h, value).await?;
        Ok(value)
    }
    async fn read_events<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Events> {
        let p = self.cfg.page;
        let lines = p.byte(b, h, 0x10).await.map_err(bus)?;
        let status = p.byte(b, h, STATUS).await.map_err(bus)?;
        let sticky = p.byte(b, h, STICKY).await.map_err(bus)?;
        Ok(Events {
            status,
            sticky,
            lines,
        })
    }
    async fn clear_events<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        value: Events,
    ) -> Result<()> {
        if value.sticky != 0 {
            self.cfg.page.write(b, h, STICKY, &[0]).await.map_err(bus)?;
        }
        Ok(())
    }
    /// Latest voltage with held burst-average current.
    pub async fn latest<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let range = self.active()?;
        self.present(b, h).await?;
        let result = async {
            self.begin(b, h, BURST).await?;
            let mut v = [0; 2];
            let mut i = [0; 2];
            self.read(b, h, LAST_V, &mut v).await?;
            self.read(b, h, LAST_I, &mut i).await?;
            range.sample(u16::from_le_bytes(v), u16::from_le_bytes(i))
        }
        .await;
        self.finish(b, h, BURST, result).await
    }
    /// Combine the current pack's retained OCV and resistance with a
    /// fresh held burst current for downstream flash power calculations.
    /// Linux `qpnp-qg.c` supplies these IIO channels via `qg_sdam_read`
    /// and `qg_get_battery_current` in `qg-util.c`.
    ///
    /// The owner verifies pack identity and serializes updates of the
    /// retention page. Provide RTC seconds and the allowed age in seconds.
    /// Missing, stale, future or zero-source records yield `None`.
    /// Sample before enabling a pulse and discard on any pack change.
    pub async fn flash_supply<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        storage: &crate::Storage,
        now: u32,
        max_age: u32,
    ) -> Result<Option<charger::Battery>> {
        self.active()?;
        let Some(record) = storage
            .load(b, h)
            .await?
            .filter(|r| r.recent(now, max_age) && r.ocv != 0 && r.resistance != 0)
        else {
            return Ok(None);
        };
        let current = self.latest(b, h).await?.current_ua;
        Ok(Some(charger::Battery {
            ocv_uv: record.ocv,
            resistance_uohm: u32::from(record.resistance) * 1000,
            load_ua: current,
        }))
    }

    /// S2 average with the latest burst as fallback for reset current.
    pub async fn average<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let range = self.active()?;
        self.present(b, h).await?;
        let mut bytes = [0; 4];
        self.read(b, h, AVERAGE, &mut bytes).await?;
        let [v0, v1, i0, i1] = bytes;
        let v = u16::from_le_bytes([v0, v1]);
        let i = u16::from_le_bytes([i0, i1]);
        if i == 0x8000 {
            let mut value = range.sample(v, 0)?;
            value.current_ua = self.latest(b, h).await?.current_ua;
            Ok(value)
        } else {
            range.sample(v, i)
        }
    }
    /// [`Self::average`] for a client that must not write, such as one on a
    /// bus it can only observe. Both averages are reset until the first FIFO
    /// after a restart is complete. Then the latest voltage and burst current
    /// stand in. They go on changing without the hold, so read them until two
    /// reads agree.
    pub async fn observe<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let range = self.active()?;
        self.present(b, h).await?;
        let mut bytes = [0; 4];
        self.read(b, h, AVERAGE, &mut bytes).await?;
        let [v0, v1, i0, i1] = bytes;
        if let Ok(sample) = range.sample(u16::from_le_bytes([v0, v1]), u16::from_le_bytes([i0, i1]))
        {
            return Ok(sample);
        }
        // LAST_V to LAST_I in one transfer.
        let mut last = [0; 8];
        self.read(b, h, LAST_V, &mut last).await?;
        for _ in 0..4 {
            let before = last;
            self.read(b, h, LAST_V, &mut last).await?;
            if last == before {
                let [v0, v1, _, _, _, _, i0, i1] = last;
                return range.sample(u16::from_le_bytes([v0, v1]), u16::from_le_bytes([i0, i1]));
            }
        }
        Err(Fault::Sample.into())
    }
    /// S7 power-on or S3 qualified voltage and current.
    pub async fn ocv<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        origin: Origin,
    ) -> Result<Sample> {
        let range = self.active()?;
        self.present(b, h).await?;
        let offset = match origin {
            Origin::PowerOn => 0x70,
            Origin::Sleep => 0x74,
        };
        self.read_ocv(b, h, range, offset).await
    }
    /// Drain a completed FIFO. Invoke from the FIFO update worker.
    pub async fn fifo<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Batch> {
        let range = self.active()?;
        self.present(b, h).await?;
        self.drain(b, h, range, false).await
    }
    /// Capture the partial FIFO and accumulator, including samples
    /// preceding suspend or a reconfiguration.
    pub async fn snapshot<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Batch> {
        let range = self.active()?;
        self.present(b, h).await?;
        let result = async {
            self.begin(b, h, HOLD).await?;
            self.drain(b, h, range, true).await
        }
        .await;
        self.finish(b, h, HOLD, result).await
    }
    /// The entries completed since an earlier call, for a client that must
    /// not write. Begin with the position of a first call and drop its batch.
    /// The hardware fills the FIFO from entry 0 again after the last one, with
    /// or without anybody who reads it. Call again before a whole FIFO has
    /// passed, or as many entries are missing.
    pub async fn since<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        position: u8,
    ) -> Result<(Batch, u8)> {
        let range = self.active()?;
        self.present(b, h).await?;
        let sampling = self.sampling(b, h).await?;
        let length = sampling.length;
        let count = self.cfg.page.byte(b, h, COUNT).await.map_err(bus)? & 15;
        if count > length {
            return Err(Error::Device(Fault::Count(count)));
        }
        let mut out = self.batch(sampling);
        let mut at = position % length;
        while at != count % length {
            self.entry(b, h, range, at, &mut out).await?;
            at = (at + 1) % length;
        }
        self.present(b, h).await?;
        Ok((out, at))
    }
    async fn sampling<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Sampling> {
        let mut setup = [0; 2];
        self.read(b, h, S2, &mut setup).await?;
        Sampling::decode(setup)
    }
    fn batch(&self, sampling: Sampling) -> Batch {
        Batch {
            sampling,
            interval_ms: sampling.period(self.cfg.clock_adjust),
            samples: [Sample::default(); 8],
            len: 0,
            tail: None,
        }
    }
    async fn entry<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        range: Range,
        index: u8,
        out: &mut Batch,
    ) -> Result<()> {
        let mut v = [0; 2];
        let mut i = [0; 2];
        self.read(b, h, VOLT + 2 * index, &mut v).await?;
        self.read(b, h, CURRENT + 2 * index, &mut i).await?;
        out.samples[usize::from(out.len)] =
            range.sample(u16::from_le_bytes(v), u16::from_le_bytes(i))?;
        out.len += 1;
        Ok(())
    }
    async fn drain<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        range: Range,
        realtime: bool,
    ) -> Result<Batch> {
        let sampling = self.sampling(b, h).await?;
        let len = if realtime {
            self.cfg.page.byte(b, h, COUNT).await.map_err(bus)? & 15
        } else {
            sampling.length
        };
        if len > sampling.length {
            return Err(Error::Device(Fault::Count(len)));
        }
        let mut out = self.batch(sampling);
        for index in 0..len {
            self.entry(b, h, range, index, &mut out).await?;
        }
        if realtime {
            let mut data = [0; 7];
            self.read(b, h, ACCUM, &mut data).await?;
            out.tail = range.partial(data)?;
        }
        self.present(b, h).await?;
        Ok(out)
    }
    /// One ESR excitation and acquisition. Enforce minimum temperature,
    /// charge conditions, cooldown and pulse budget in the caller.
    pub async fn esr<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Esr> {
        let range = self.active()?;
        self.present(b, h).await?;
        let result = async {
            self.begin(b, h, HOLD).await?;
            self.cfg
                .page
                .write(b, h, TRIGGER, &[1])
                .await
                .map_err(bus)?;
            let mut poll = Paced::start(h, Wait::Esr, self.cfg.timeouts.esr);
            loop {
                poll.not_yet_unread().await?;
                let status = self.cfg.page.byte(b, h, STATUS).await.map_err(bus)?;
                let busy = self.cfg.page.byte(b, h, STATUS4).await.map_err(bus)?;
                if status & 1 == 0 {
                    return Err(Error::Device(Fault::Missing));
                }
                if busy & 16 == 0 && status & 16 != 0 {
                    poll.ready(());
                    break;
                }
            }
            let mut bytes = [0; 8];
            self.read(b, h, PRE_ESR, &mut bytes).await?;
            let word = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
            Ok(Esr {
                before: range.sample(word(0), word(2))?,
                after: range.sample(word(4), word(6))?,
            })
        }
        .await;
        self.finish(b, h, HOLD, result).await
    }
    /// Release any holds. Background monitoring remains active.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.range.is_none() {
            return Err(Error::Invalid(Invalid::State));
        }
        self.checked(b, h, BURST, 1, 0).await?;
        self.checked(b, h, HOLD, 1, 0).await?;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
