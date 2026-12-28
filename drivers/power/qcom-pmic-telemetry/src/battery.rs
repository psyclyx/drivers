//! Histogram of the battery temperature. linux: drivers/hwmon/qti_btl.c.
//! All temperatures are ADC5 Gen4 thermistor codes, which fall with heat.
use crate::{Invalid, Result, State, error::bus, read, set};
use hw::{Diag, Sleep, lifecycle::enter};
use spmi::{Peripheral, Spmi};

const CUSTOM: u8 = 0x48;
const CONFIG: u8 = 0x49;
const ENABLE: u8 = 0x4a;
const INTERVAL: u8 = 0x4b;
const THRESHOLDS: u8 = 0x4c;
const EXTREMES: u8 = 0x5c;
const COUNTS: u8 = 0x60;
const TRIGGER: u8 = 0xe5;

/// Pull-up of the thermistor, which selects the temperature curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PullUp {
    /// 100 kOhm.
    Ohm100k,
    /// 10 kOhm.
    Ohm10k,
}
/// Contents of the record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Log {
    /// The firmware may log.
    pub allowed: bool,
    /// Thermistor pull-up.
    pub pull_up: PullUp,
    /// Time between samples in milliseconds.
    pub interval_ms: u16,
    /// Limits between the eight ranges, coldest first.
    pub thresholds: [u16; 7],
    /// Samples in each range, coldest first.
    pub counts: [u32; 8],
    /// Coldest code, zero before the first sample.
    pub coldest: u16,
    /// Hottest code, 0xffff before the first sample.
    pub hottest: u16,
}
/// The battery temperature record. It runs without the CPU, so `stop` is
/// only needed to end it.
pub struct Battery {
    page: Peripheral,
    state: State,
}
impl Battery {
    /// The `btl-sdam` page. No transfer.
    #[must_use]
    pub const fn new(page: Peripheral) -> Self {
        Self {
            page,
            state: State::New,
        }
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Take the record as the boot firmware set it up. linux: btl_config.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Log> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let log = self.read(b, h).await?;
        enter(h, &mut self.state, State::Running);
        Ok(log)
    }
    /// Read the whole record. linux: btl_read_temp_counts,
    /// btl_read_temp_thresholds, btl_read_temp_record.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Log> {
        let mut head = [0; 3];
        read(b, h, self.page, CONFIG, &mut head).await?;
        let mut limits = [0; 14];
        read(b, h, self.page, THRESHOLDS, &mut limits).await?;
        let mut extremes = [0; 4];
        read(b, h, self.page, EXTREMES, &mut extremes).await?;
        let mut raw = [0; 32];
        read(b, h, self.page, COUNTS, &mut raw).await?;
        // Both tables start with the hottest range.
        let mut thresholds = [0; 7];
        for (slot, &code) in thresholds.iter_mut().rev().zip(limits.as_chunks().0) {
            *slot = u16::from_le_bytes(code);
        }
        let mut counts = [0; 8];
        for (slot, &count) in counts.iter_mut().rev().zip(raw.as_chunks().0) {
            *slot = u32::from_le_bytes(count);
        }
        let [cold, cold_high, hot, hot_high] = extremes;
        Ok(Log {
            allowed: head[0] & 2 != 0,
            pull_up: if head[0] >> 4 == 1 {
                PullUp::Ohm10k
            } else {
                PullUp::Ohm100k
            },
            interval_ms: u16::from(head[2]) * 100,
            thresholds,
            counts,
            coldest: u16::from_le_bytes([cold, cold_high]),
            hottest: u16::from_le_bytes([hot, hot_high]),
        })
    }
    async fn switch<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        set(b, h, self.page, ENABLE, u8::from(on)).await?;
        let page = self.page;
        page.write(b, h, TRIGGER, &[1]).await.map_err(bus)
    }
    /// Clear the record and set new ranges, coldest first, and the time
    /// between samples in steps of 100 ms.
    /// linux: btl_set_temp_thresholds, btl_set_sample_interval_ms.
    pub async fn configure<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        thresholds: [u16; 7],
        interval_ms: u16,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        if !thresholds.is_sorted_by(|a, b| a > b) {
            return Err(Invalid::Thresholds.into());
        }
        if !(100..=25_500).contains(&interval_ms) {
            return Err(Invalid::Interval(interval_ms).into());
        }
        let page = self.page;
        let config = page.byte(b, h, CONFIG).await.map_err(bus)?;
        enter(h, &mut self.state, State::Changing);
        self.switch(b, h, false).await?;
        for i in 0..32 {
            set(b, h, page, COUNTS + i, 0).await?;
        }
        for (i, value) in (0..).zip([0, 0, 0xff, 0xff]) {
            set(b, h, page, EXTREMES + i, value).await?;
        }
        for (i, code) in (0..).step_by(2).zip(thresholds.iter().rev()) {
            let [low, high] = code.to_le_bytes();
            set(b, h, page, THRESHOLDS + i, low).await?;
            set(b, h, page, THRESHOLDS + i + 1, high).await?;
        }
        set(b, h, page, INTERVAL, (interval_ms / 100) as u8).await?;
        // Tells the next boot to keep these settings.
        set(b, h, page, CUSTOM, 1).await?;
        if config & 2 != 0 {
            self.switch(b, h, true).await?;
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// End the record, also after a failed or dropped call.
    /// linux: btl_disable_logging.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::New {
            enter(h, &mut self.state, State::Changing);
            self.switch(b, h, false).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
