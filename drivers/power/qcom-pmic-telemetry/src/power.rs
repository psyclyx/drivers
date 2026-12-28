//! Accumulated power of up to 23 rails.
//! linux: drivers/powercap/qcom/qti_power_telemetry.c.
use crate::{Fault, Invalid, Result, State, error::bus, read, set};
use hw::{Diag, Sleep, lifecycle::enter};
use spmi::{Peripheral, Spmi};

/// Rails in one record.
pub const CHANNELS: usize = 23;
/// Bytes of the configuration record.
pub const CONFIG_LEN: usize = 8 + 3 * CHANNELS;
const BASE: u8 = 0x45;
const ENABLE: u8 = BASE;
const READY_COUNT: u8 = BASE + 2;
const CLOCK: u8 = BASE + 4;
const CODES: u8 = BASE + 8;
const TRIGGER: u8 = 0xe5;
const ON: u8 = 0x80;
const TRIES: usize = 8;

/// The rail a channel measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Channel {
    /// PMIC bus address.
    pub sid: u8,
    /// Peripheral page of the regulator.
    pub page: u8,
}
/// What the firmware was told to measure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Accumulation period in nanoseconds.
    pub period_ns: u64,
    /// Periods between two data interrupts.
    pub ready_count: u8,
    /// Firmware version.
    pub version: u8,
    /// Microwatts per code.
    pub scale_uw: u32,
    /// Enabled rails.
    pub channels: [Option<Channel>; CHANNELS],
}
impl Config {
    /// linux: qti_qpt_sync_common_telemetry_config,
    /// get_tperiod_from_config, get_scaling_factor_from_config,
    /// qti_qpt_config_sdam_initialize.
    pub fn decode(raw: &[u8; CONFIG_LEN]) -> Result<Self> {
        let [ready_count, _, version, spare, low, high, config, shift, ..] = *raw;
        let timer = u64::from(u16::from_le_bytes([low, high]));
        // A 10 Hz or a 32 kHz timer.
        let tick = if config & 8 != 0 { 100_000_000 } else { 31_250 };
        if timer == 0 || shift > 15 {
            return Err(Fault::Timer.into());
        }
        let mut channels = [None; CHANNELS];
        for (slot, rail) in channels.iter_mut().zip(raw[8..].as_chunks::<3>().0) {
            let [first, page, second] = *rail;
            if first & 0x80 != 0 && second & 8 != 0 {
                let sid = first & 0x1f;
                *slot = Some(Channel { sid, page });
            }
        }
        Ok(Self {
            period_ns: (timer * tick) << shift,
            ready_count,
            version,
            scale_uw: if spare == 0 {
                400 << (config & 7)
            } else {
                6400
            },
            channels,
        })
    }
    /// Energy in microjoules of an accumulated code.
    #[must_use]
    pub const fn energy_uj(&self, code: u64) -> u128 {
        code as u128 * self.scale_uw as u128 * self.period_ns as u128 / 1_000_000_000
    }
    /// Mean power in microwatts of a code gained in some milliseconds.
    #[must_use]
    pub const fn average_uw(&self, gained: u64, elapsed_ms: u32) -> Option<u128> {
        if elapsed_ms == 0 {
            return None;
        }
        let sum = gained as u128 * self.scale_uw as u128 * self.period_ns as u128;
        Some(sum / (elapsed_ms as u128 * 1_000_000))
    }
}
/// The three pages of the record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pages {
    /// `qpt-config-sdam`.
    pub config: Peripheral,
    /// `qpt-frac-sdam`.
    pub fraction: Peripheral,
    /// `qpt-data-sdam`.
    pub data: Peripheral,
}
/// One reading of all codes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Record {
    clock_ms: u32,
    codes: [u64; CHANNELS],
}
/// The rail power record.
pub struct Power {
    pages: Pages,
    state: State,
    config: Option<Config>,
    last: Option<Record>,
    /// Codes from before the last overflow.
    base: [u64; CHANNELS],
    average: [Option<u128>; CHANNELS],
}
impl Power {
    /// No transfer.
    #[must_use]
    pub const fn new(pages: Pages) -> Self {
        Self {
            pages,
            state: State::New,
            config: None,
            last: None,
            base: [0; CHANNELS],
            average: [None; CHANNELS],
        }
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Settings read by `start`.
    #[must_use]
    pub const fn config(&self) -> Option<Config> {
        self.config
    }
    /// Energy of a channel in microjoules since the firmware started to
    /// count, across overflows. `None` without a rail or a reading.
    #[must_use]
    pub fn energy_uj(&self, channel: usize) -> Option<u128> {
        let config = self.config?;
        (*config.channels.get(channel)?)?;
        let code = self.last?.codes[channel];
        Some(config.energy_uj(self.base[channel].saturating_add(code)))
    }
    /// Mean power of a channel in microwatts between the last two readings.
    #[must_use]
    pub fn average_uw(&self, channel: usize) -> Option<u128> {
        *self.average.get(channel)?
    }
    async fn switch<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        value: u8,
    ) -> Result<()> {
        let page = self.pages.data;
        set(b, h, page, ENABLE, value).await?;
        page.write(b, h, TRIGGER, &[1]).await.map_err(bus)
    }
    /// Read the settings and turn the record on.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Config> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let mut raw = [0; CONFIG_LEN];
        read(b, h, self.pages.config, BASE, &mut raw).await?;
        let config = Config::decode(&raw)?;
        self.config = Some(config);
        self.last = None;
        self.base = [0; CHANNELS];
        self.average = [None; CHANNELS];
        enter(h, &mut self.state, State::Changing);
        self.switch(b, h, ON).await?;
        enter(h, &mut self.state, State::Running);
        Ok(config)
    }
    /// The count falls when the firmware restarts the record. Linux repeats
    /// a reading then, without a limit. linux: qti_qpt_read_all_data.
    async fn record<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Record> {
        let page = self.pages.data;
        let mut before = page.byte(b, h, READY_COUNT).await.map_err(bus)?;
        for _ in 0..TRIES {
            let mut raw = [0; 5 * CHANNELS];
            read(b, h, page, CODES, &mut raw).await?;
            let mut clock = [0; 4];
            page.read(b, h, CLOCK, &mut clock).await.map_err(bus)?;
            let after = page.byte(b, h, READY_COUNT).await.map_err(bus)?;
            if after >= before {
                let mut codes = [0; CHANNELS];
                for (code, &[a, b, c, d, e]) in codes.iter_mut().zip(raw.as_chunks::<5>().0) {
                    *code = u64::from_le_bytes([a, b, c, d, e, 0, 0, 0]);
                }
                return Ok(Record {
                    clock_ms: u32::from_le_bytes(clock),
                    codes,
                });
            }
            before = after;
        }
        Err(Fault::Torn.into())
    }
    /// Take a reading, on the data interrupt or at any other time.
    /// linux: qpt_channel_avg_data_update.
    pub async fn update<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let config = self.config.ok_or(Invalid::State)?;
        let next = self.record(b, h).await?;
        self.average = [None; CHANNELS];
        if let Some(old) = self.last {
            let elapsed = next.clock_ms.wrapping_sub(old.clock_ms);
            for (i, average) in self.average.iter_mut().enumerate() {
                if config.channels[i].is_some()
                    && let Some(gained) = next.codes[i].checked_sub(old.codes[i])
                {
                    *average = config.average_uw(gained, elapsed);
                }
            }
        }
        self.last = Some(next);
        Ok(())
    }
    /// Handle the overflow interrupt: take a last reading, keep its codes
    /// and let the firmware count from zero.
    /// linux: qpt_sdam_overflow_irq_handler.
    pub async fn overflow<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.update(b, h).await?;
        // A dropped call cannot tell whether the counters restarted.
        enter(h, &mut self.state, State::Changing);
        let page = self.pages.fraction;
        page.write(b, h, TRIGGER, &[1]).await.map_err(bus)?;
        if let Some(last) = &mut self.last {
            for (base, code) in self.base.iter_mut().zip(&mut last.codes) {
                *base = base.saturating_add(*code);
                *code = 0;
            }
        }
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Turn the record off, also after a failed or dropped call.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::New {
            enter(h, &mut self.state, State::Changing);
            self.switch(b, h, 0).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
