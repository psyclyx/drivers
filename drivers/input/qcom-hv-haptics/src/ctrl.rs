//! Playback over SPMI. linux: drivers/input/misc/qcom-hv-haptics.c, the
//! HAP530_HV paths.
use crate::{
    Config, Fault, Invalid, Pages, Rate, Result, Unsupported, Wait,
    error::bus,
    wire::{CLAMPED_MV, Drive, FIFO, FIRST, STEP, refill},
};
use core::time::Duration;
use hw::{
    Diag, Sleep,
    lifecycle::enter,
    time::{ms, us},
    wait::{Bound, Paced, delay},
};
use spmi::{Peripheral, Spmi};

// HAPTICS_CFG.
const STATUS: u8 = 0x09;
const SUPPLY: u8 = 0x0b;
const HARDWARE: u8 = 0x0d;
const INTERRUPTS: u8 = 0x10;
const ENABLE: u8 = 0x46;
const VMAX: u8 = 0x48;
const WAVE: u8 = 0x49;
const SHUTDOWN: u8 = 0x4a;
const PRIORITY: u8 = 0x4b;
const PLAY: u8 = 0x4c;
const LINK: u8 = 0x4e;
const BRAKE: u8 = 0x50;
const PERIOD: u8 = 0x5c;
const DUTY: u8 = 0x60;
const TRACKING: u8 = 0x63;
const CLEAR: u8 = 0x66;
const HEADROOM: u8 = 0x67;
const FORCE: u8 = 0x68;
const CROSSING: u8 = 0x6f;
const SELECT: u8 = 0x70;
const CLOCK: u8 = 0x72;
const RAMP: u8 = 0x86;
// HAPTICS_PATTERN.
const DATA: u8 = 0x20;
const RATE: u8 = 0x24;
const LEVEL: u8 = 0x26;
const EMPTY: u8 = 0x2a;
const DATA_BYTE: u8 = 0x2c;
const MEMORY: u8 = 0x2d;
const CLOSED_LOOP: u8 = 0x4a;
const BRAKE_AMP: u8 = 0x70;
const MAP: u8 = 0xa0;
// HAPTICS_HBOOST.
const BOOST_ENABLE: u8 = 0x46;
const CLAMP: u8 = 0x70;

const ON: u8 = 0x80;
const SOURCE_FIFO: u8 = 0;
const SOURCE_LEVEL: u8 = 1;
const BRAKE_ON: u8 = 8;
const IGNORE_LINK: u8 = 0x10;
const DEFAULT_HEADROOM_MV: u16 = 1500;

/// Delays and limits.
#[derive(Clone, Copy, Debug)]
pub struct Timeouts {
    /// Wait for the supply after a voltage change.
    pub supply: Bound,
    /// Discharge time of the supply and pause before an enable.
    pub settle: Duration,
}
impl Timeouts {
    /// linux: haptics_check_hpwr_status, haptics_module_enable.
    pub const LINUX: Self = Self {
        supply: Bound::new(ms(10), ms(1)),
        settle: us(500),
    };
}
/// What `start` found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Info {
    /// Revision of the configuration block.
    pub config: u16,
    /// Revision of the pattern block.
    pub pattern: u16,
    /// Highest voltage.
    pub max_mv: u16,
}
/// What an interrupt did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// Not from this block.
    None,
    /// The waveform goes on.
    Playing,
    /// All samples were played and the block is off.
    Done,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No transfers.
    New,
    /// Partial update. Only `halt` and `stop` are accepted.
    Changing,
    /// Ready to play.
    Ready,
    /// Constant vibration.
    Steady,
    /// A waveform.
    Wave,
    /// Block off.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Ready => Running,
        Steady => Running,
        Wave => Running,
        Stopped => Stopped,
    }
}
/// The SPMI side of the block.
pub struct Controller {
    pages: Pages,
    config: Config,
    timeouts: Timeouts,
    state: State,
    info: Option<Info>,
    /// The voltage step is 50 mV instead of 32 mV.
    high: bool,
    clamped: bool,
    /// Samples of the waveform.
    total: usize,
    /// Samples already in the FIFO.
    written: usize,
}
async fn set<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    register: u8,
    mask: u8,
    value: u8,
) -> Result<()> {
    if page
        .update_checked(b, h, register, mask, value)
        .await
        .map_err(bus)?
    {
        Ok(())
    } else {
        Err(Fault::Latch(register).into())
    }
}
/// linux: haptics_update_memory_data.
async fn samples<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
    b: &mut B,
    h: &H,
    page: Peripheral,
    data: &[i8],
) -> Result<()> {
    let (groups, rest) = data.as_chunks::<4>();
    for group in groups {
        let raw = group.map(i8::cast_unsigned);
        page.write(b, h, DATA, &raw).await.map_err(bus)?;
    }
    for &sample in rest {
        let raw = [sample.cast_unsigned()];
        page.write(b, h, DATA_BYTE, &raw).await.map_err(bus)?;
    }
    Ok(())
}
impl Controller {
    /// Check the settings. No transfer.
    pub fn new(pages: Pages, config: Config, timeouts: Timeouts) -> Result<Self> {
        config.check()?;
        Ok(Self {
            pages,
            config,
            timeouts,
            state: State::New,
            info: None,
            high: false,
            clamped: false,
            total: 0,
            written: 0,
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Turn the block on after the pause its supply needs.
    /// linux: haptics_module_enable.
    async fn enable<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        if on {
            delay(h, self.timeouts.settle).await;
        }
        let value = if on { ON } else { 0 };
        set(b, h, self.pages.config, ENABLE, ON, value).await
    }
    /// Identify the block and set it up for the actuator.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Info> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let Pages {
            config,
            pattern,
            boost,
        } = self.pages;
        let mut raw = [0; 2];
        config.read(b, h, 0, &mut raw).await.map_err(bus)?;
        let revision = u16::from_le_bytes(raw);
        pattern.read(b, h, 0, &mut raw).await.map_err(bus)?;
        let pattern_revision = u16::from_le_bytes(raw);
        if revision >> 8 != 5 || pattern_revision >> 8 != 5 {
            return Err(Unsupported::Revision(revision, pattern_revision).into());
        }
        self.clamped = boost.byte(b, h, CLAMP).await.map_err(bus)? & 1 != 0;
        self.high = config.byte(b, h, HARDWARE).await.map_err(bus)? & 2 != 0;
        let info = Info {
            config: revision,
            pattern: pattern_revision,
            max_mv: if self.high { 10_000 } else { 6000 },
        };
        self.info = Some(info);
        self.limit(self.config.steady_mv)?;
        self.limit(self.config.link_mv)?;
        enter(h, &mut self.state, State::Changing);
        self.quiet(b, h).await?;
        self.enable(b, h, true).await?;
        self.voltage(b, h, self.config.steady_mv).await?;
        self.headroom(b, h, DEFAULT_HEADROOM_MV).await?;
        // Signed samples.
        let shape = self.config.drive as u8;
        set(b, h, config, WAVE, 0x13, shape).await?;
        // Open-loop brake, gain 1.
        let shape = self.config.brake as u8;
        set(b, h, config, BRAKE, 0xcf, shape).await?;
        // 62.5 percent, adaptive in both phases.
        set(b, h, config, DUTY, 0xff, 0xd5).await?;
        set(b, h, config, CLOCK, 0x0c, 0x04).await?;
        let period = self.config.period();
        config.write(b, h, PERIOD, &period).await.map_err(bus)?;
        // End a waveform when the FIFO runs dry.
        set(b, h, config, SHUTDOWN, 4, 0).await?;
        // All memory for the FIFO.
        let map = ON | (FIFO / STEP - 1) as u8;
        set(b, h, pattern, MAP, 0xff, map).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(info)
    }
    fn limit(&self, mv: u16) -> Result<()> {
        if self.info.is_none_or(|i| mv > i.max_mv) {
            return Err(Invalid::Voltage(mv).into());
        }
        Ok(())
    }
    async fn headroom<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mv: u16,
    ) -> Result<()> {
        let code = (mv / 50) as u8;
        set(b, h, self.pages.config, HEADROOM, 0xff, code).await
    }
    /// linux: haptics_set_vmax_mv, haptics_check_hpwr_status.
    async fn voltage<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        mv: u16,
    ) -> Result<()> {
        let Pages {
            config, pattern, ..
        } = self.pages;
        let mut mv = if self.clamped { mv.min(CLAMPED_MV) } else { mv };
        if let Some(ohm) = self.config.ohm {
            let drive = Drive::new(mv, ohm);
            self.headroom(b, h, drive.headroom_mv).await?;
            mv = drive.mv;
        }
        // A missing zero crossing resets the supply control meanwhile.
        set(b, h, config, CROSSING, 4, 4).await?;
        let closed = pattern.byte(b, h, CLOSED_LOOP).await.map_err(bus)?;
        set(b, h, pattern, CLOSED_LOOP, ON, 0).await?;
        config.write(b, h, CLEAR, &[0x17]).await.map_err(bus)?;
        let code = mv / if self.high { 50 } else { 32 };
        set(b, h, config, VMAX, 0xff, code as u8).await?;
        let mut wait = Paced::start(h, Wait::Supply, self.timeouts.supply);
        loop {
            let status = config.byte(b, h, SUPPLY).await.map_err(bus)? & 3;
            if matches!(status, 0 | 3) {
                wait.ready(());
                break;
            }
            wait.not_yet(status).await?;
        }
        delay(h, self.timeouts.settle).await;
        set(b, h, config, CROSSING, 4, 0).await?;
        set(b, h, pattern, CLOSED_LOOP, ON, closed & ON).await
    }
    /// Force the supply handshake while something else holds the boost
    /// converter on. The charger firmware owns it at the 5 V clamp.
    /// linux: haptics_open_loop_drive_config.
    async fn handshake<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        playing: bool,
    ) -> Result<()> {
        if self.clamped {
            return Ok(());
        }
        let boost = self.pages.boost;
        let force = playing && boost.byte(b, h, BOOST_ENABLE).await.map_err(bus)? & ON != 0;
        let value = if force { 3 } else { 0 };
        set(b, h, self.pages.config, FORCE, 3, value).await
    }
    /// Common part of both ways to play.
    async fn prepare<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mv: u16,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.limit(mv)?;
        enter(h, &mut self.state, State::Changing);
        let config = self.pages.config;
        set(b, h, config, PRIORITY, IGNORE_LINK, IGNORE_LINK).await?;
        self.voltage(b, h, mv).await?;
        // No frequency tracking, as Oplus sets it.
        set(b, h, config, TRACKING, ON, 0).await
    }
    async fn go<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        source: u8,
    ) -> Result<()> {
        let config = self.pages.config;
        config.write(b, h, CLEAR, &[0x17]).await.map_err(bus)?;
        self.handshake(b, h, true).await?;
        set(b, h, config, PLAY, 0x8f, ON | source).await
    }
    /// Vibrate at the steady voltage until `halt`. `amplitude` scales it.
    /// linux: haptics_load_constant_effect, haptics_playback.
    pub async fn vibrate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        amplitude: u8,
    ) -> Result<()> {
        self.prepare(b, h, self.config.steady_mv).await?;
        let pattern = self.pages.pattern;
        let mut source = SOURCE_LEVEL;
        if self.config.brake_halves() != 0 {
            let brake = &self.config.brake_pattern;
            pattern.write(b, h, BRAKE_AMP, brake).await.map_err(bus)?;
            source |= BRAKE_ON;
        }
        set(b, h, pattern, LEVEL, 0xff, amplitude).await?;
        self.go(b, h, source).await?;
        enter(h, &mut self.state, State::Steady);
        Ok(())
    }
    /// Start a waveform at its own voltage, `qcom,wf-vmax-mv` or
    /// `qcom,fifo-vmax-mv`. The first 320 samples are written before the
    /// start, the others by `interrupt`. The brake is off.
    /// linux: haptics_load_custom_effect, haptics_set_fifo.
    pub async fn play<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        mv: u16,
        rate: Rate,
        wave: &[i8],
    ) -> Result<()> {
        if wave.is_empty() {
            return Err(Invalid::Samples.into());
        }
        self.prepare(b, h, mv).await?;
        let pattern = self.pages.pattern;
        set(b, h, pattern, RATE, 0x0f, rate as u8).await?;
        for value in [1, 0] {
            pattern.write(b, h, MEMORY, &[value]).await.map_err(bus)?;
        }
        let written = refill(wave.len(), FIRST);
        samples(b, h, pattern, &wave[..written]).await?;
        self.threshold(b, h, written == wave.len()).await?;
        self.go(b, h, SOURCE_FIFO).await?;
        (self.total, self.written) = (wave.len(), written);
        enter(h, &mut self.state, State::Wave);
        Ok(())
    }
    async fn threshold<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        last: bool,
    ) -> Result<()> {
        let steps = if last {
            0
        } else {
            self.config.threshold / STEP
        };
        set(b, h, self.pages.pattern, EMPTY, 0x7f, steps as u8).await
    }
    /// Samples in the FIFO. linux: haptics_get_fifo_fill_status.
    async fn fill<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        let config = self.pages.config;
        config.write(b, h, SELECT + 1, &[0x80]).await.map_err(bus)?;
        config.write(b, h, SELECT, &[5]).await.map_err(bus)?;
        let mut raw = [0; 2];
        config.read(b, h, STATUS, &mut raw).await.map_err(bus)?;
        let [high, low] = raw;
        // The count has 13 bits and cannot say 8192.
        if high & 0x20 != 0 {
            return Ok(FIFO);
        }
        Ok(u16::from_be_bytes([high & 0x1f, low]))
    }
    /// Refill the FIFO or end the waveform. `wave` is the slice given to
    /// `play`. An interrupt without a waveform is ignored.
    /// linux: fifo_empty_irq_handler.
    pub async fn interrupt<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        wave: &[i8],
    ) -> Result<Event> {
        if self.state != State::Wave {
            return Ok(Event::None);
        }
        let (total, written) = (self.total, self.written);
        if wave.len() != total {
            return Err(Invalid::Samples.into());
        }
        let config = self.pages.config;
        if config.byte(b, h, INTERRUPTS).await.map_err(bus)? & 2 == 0 {
            return Ok(Event::None);
        }
        let filled = self.fill(b, h).await?;
        if written == total {
            // The threshold is a whole step above empty.
            if filled != 0 {
                return Ok(Event::Playing);
            }
            self.halt(b, h).await?;
            return Ok(Event::Done);
        }
        let count = refill(total - written, FIFO - filled);
        if count != 0 {
            enter(h, &mut self.state, State::Changing);
            let next = written + count;
            samples(b, h, self.pages.pattern, &wave[written..next]).await?;
            if next == total {
                self.threshold(b, h, true).await?;
            }
            self.written = next;
            enter(h, &mut self.state, State::Wave);
        }
        Ok(Event::Playing)
    }
    /// End every kind of play and let SoundWire play again.
    /// linux: haptics_enable_play, haptics_stop_fifo_play, haptics_erase.
    async fn quiet<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let Pages {
            config, pattern, ..
        } = self.pages;
        // 120 us before the outputs float.
        set(b, h, config, RAMP, 7, 7).await?;
        self.handshake(b, h, false).await?;
        let was = config.byte(b, h, PLAY).await.map_err(bus)?;
        set(b, h, config, PLAY, ON, 0).await?;
        if was & ON != 0 {
            self.settled(b, h, was & BRAKE_ON != 0).await?;
        }
        set(b, h, pattern, RATE, 0x0f, Rate::Resonance as u8).await?;
        set(b, h, config, CLOCK, 0x0c, 0x04).await?;
        set(b, h, config, TRACKING, ON, 0).await?;
        set(b, h, config, PRIORITY, IGNORE_LINK, 0).await
    }
    /// Wait until the brake is over and the supply is off. A block that
    /// does not get there is turned off and on, as in Linux.
    /// linux: haptics_wait_brake_complete.
    async fn settled<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        brake: bool,
    ) -> Result<()> {
        let half = us(u64::from(self.config.period_us)) / 2;
        let halves = if brake { self.config.brake_halves() } else { 0 };
        for _ in 0..halves + 3 {
            delay(h, half).await;
            let status = self.pages.config.byte(b, h, SUPPLY).await;
            if status.map_err(bus)?.trailing_zeros() >= 2 {
                delay(h, self.timeouts.settle).await;
                return Ok(());
            }
        }
        self.enable(b, h, false).await?;
        self.enable(b, h, true).await
    }
    /// End a vibration or a waveform, also after a failed or dropped call.
    pub async fn halt<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        match self.state {
            State::New | State::Stopped => return Err(Invalid::State.into()),
            State::Ready => return Ok(()),
            _ => {}
        }
        enter(h, &mut self.state, State::Changing);
        self.quiet(b, h).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// Make the block listen to SoundWire. Do this before the SoundWire
    /// manager looks for it, and again before play after `vibrate` or
    /// `play` changed the voltage. linux: swr_slave_reg_enable,
    /// haptics_swr_play_preparation.
    pub async fn open_link<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Changing);
        set(b, h, self.pages.config, LINK, 0xe0, 0xe0).await?;
        self.headroom(b, h, DEFAULT_HEADROOM_MV).await?;
        self.voltage(b, h, self.config.link_mv).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    /// End everything and turn the block off, also after a failed or
    /// dropped call. linux: haptics_suspend_config.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            enter(h, &mut self.state, State::Changing);
            self.quiet(b, h).await?;
            self.enable(b, h, false).await?;
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
