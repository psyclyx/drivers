//! Four-channel MVFLASH of PMH0101. Several channels feed one LED and two
//! LEDs can share channels. linux: drivers/leds/flash/leds-qcom-flash.c,
//! QCOM_MVFLASH_4CH.
use crate::{
    Fault, Invalid, Mode, Result, Unsupported,
    ctrl::Timeouts,
    error::bus,
    regs::{CURRENT_MASK, FLASH_SUBTYPE_4CH_VAL, FLASH_TYPE_VAL, MOD_ENABLE, REG_MOD_CTRL},
};
use hw::{Diag, Sleep, lifecycle::enter, wait::delay};
use spmi::{Peripheral, Spmi};

const REVISION: u8 = 0;
const TYPE: u8 = 4;
const STATUS1: u8 = 0x06;
const STATUS2: u8 = 0x07;
const STATUS3: u8 = 0x09;
const TIMER: u8 = 0x3e;
const TARGET: u8 = 0x42;
const RESOLUTION: u8 = 0x49;
const STROBE: u8 = 0x4a;
const ENABLE: u8 = 0x4e;
const MITIGATION: u8 = 0x65;
const TRIP2: u8 = 0x78;
const TRIP1: u8 = 0x7a;
const TORCH_CLAMP: u8 = 0xed;

const CHANNELS: u8 = 15;
const OTST2: u8 = 0x10;
const OTST1: u8 = 0x20;

/// Highest total of all LEDs in milliamperes.
pub const MAX_TOTAL_MA: u16 = 2000;
/// Total from which the battery limiter is told in advance.
pub const MITIGATE_MA: u16 = 1000;
/// Headroom above the LED voltage for [`crate::Power::budget_at`]. Linux
/// has a table by current, but its search always ends at this last entry.
/// linux: qcom_flash_led_voltage_headroom_get.
pub const HEADROOM_UV: u32 = 400_000;

/// One LED and the channels that feed it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Led {
    /// Channel bitmap, bit 0 for `led-sources` 1.
    pub channels: u8,
    /// `led-max-microamp` in milliamperes.
    pub torch_ma: u16,
    /// `flash-max-microamp` in milliamperes.
    pub flash_ma: u16,
    /// `flash-max-timeout-us` in milliseconds.
    pub max_ms: u16,
}
impl Led {
    const fn count(self) -> u16 {
        self.channels.count_ones() as u16
    }
    /// linux: qcom_flash_register_led_device.
    fn check(self) -> Result<()> {
        if self.channels == 0 || self.channels > CHANNELS {
            return Err(Invalid::Channel.into());
        }
        if self.torch_ma == 0
            || self.torch_ma > 500 * self.count()
            || self.flash_ma > (1500 * self.count()).min(MAX_TOTAL_MA)
        {
            return Err(Invalid::Current.into());
        }
        if self.flash_ma != 0 && Mode::Flash(self.max_ms).timer().is_none() {
            return Err(Invalid::Duration.into());
        }
        Ok(())
    }
}
/// Per-channel target code for a current split over `count` channels, in
/// steps of 12.5 mA for a flash and 5 mA for the torch. It never exceeds the
/// request except for a request below one step.
/// linux: set_flash_current.
#[must_use]
pub fn target(ma: u16, count: u16, torch: bool) -> u8 {
    let step = if torch { 5000 } else { 12_500 };
    let ua = u32::from(ma) * 1000 / u32::from(count.max(1)) + 1;
    (ua / step).saturating_sub(1).min(u32::from(CURRENT_MASK)) as u8
}
/// How a flash starts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Trigger {
    /// With the enable write.
    Now,
    /// While the camera strobe pin is high.
    Pin,
}
/// What one LED should do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Light {
    /// Continuous light in milliamperes.
    Torch(u16),
    /// A pulse in milliamperes and milliseconds.
    Flash(u16, u16, Trigger),
}
/// Fault report of one LED. linux: qcom_flash_fault_get.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Faults {
    /// A channel is shorted.
    pub short: bool,
    /// The safety timer ended the pulse.
    pub timeout: bool,
    /// Die or converter over temperature.
    pub thermal: bool,
    /// Converter or battery current limit.
    pub current: bool,
    /// Supply voltage too low.
    pub voltage: bool,
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No transfers.
    New,
    /// Partial update. Only `stop` is accepted.
    Changing,
    /// Accepting requests.
    Ready,
    /// All channels off.
    Stopped,
}
hw::staged! {
    State {
        New => Attached,
        Changing => Configured,
        Ready => Running,
        Stopped => Stopped,
    }
}
/// The converter with up to four LEDs.
pub struct Controller {
    page: Peripheral,
    leds: [Option<Led>; 4],
    timeouts: Timeouts,
    state: State,
    revision: u8,
    /// Current of each LED that is on.
    used: [u16; 4],
    trips: Option<[u8; 2]>,
    mitigated: bool,
}
impl Controller {
    /// Check the LEDs. No transfer.
    pub fn new(page: Peripheral, leds: [Option<Led>; 4], timeouts: Timeouts) -> Result<Self> {
        if leds.iter().all(Option::is_none) {
            return Err(Invalid::Channel.into());
        }
        for led in leds.iter().flatten() {
            led.check()?;
        }
        Ok(Self {
            page,
            leds,
            timeouts,
            state: State::New,
            revision: 0,
            used: [0; 4],
            trips: None,
            mitigated: false,
        })
    }
    /// Current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// Current of each LED in milliamperes. An expired pulse stays until
    /// its LED is turned off.
    #[must_use]
    pub const fn used_ma(&self) -> [u16; 4] {
        self.used
    }
    async fn set<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        register: u8,
        mask: u8,
        value: u8,
    ) -> Result<()> {
        if self
            .page
            .update_checked(b, h, register, mask, value)
            .await
            .map_err(bus)?
        {
            Ok(())
        } else {
            Err(Fault::Readback(register).into())
        }
    }
    async fn dark<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        self.set(b, h, ENABLE, CHANNELS, 0).await?;
        self.set(b, h, REG_MOD_CTRL, MOD_ENABLE, 0).await?;
        self.set(b, h, MITIGATION, 3, 0).await?;
        self.mitigated = false;
        self.used = [0; 4];
        Ok(())
    }
    /// Identify the block, turn inherited light off and set the torch
    /// clamp. linux: qcom_flash_led_probe.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if !matches!(self.state, State::New | State::Stopped) {
            return Err(Invalid::State.into());
        }
        let mut id = [0; 2];
        self.page.read(b, h, TYPE, &mut id).await.map_err(bus)?;
        let [kind, subtype] = id;
        if kind != FLASH_TYPE_VAL {
            return Err(Unsupported::Type(kind).into());
        }
        if subtype != FLASH_SUBTYPE_4CH_VAL {
            return Err(Unsupported::Subtype(subtype).into());
        }
        self.revision = self.page.byte(b, h, REVISION).await.map_err(bus)?;
        enter(h, &mut self.state, State::Changing);
        self.dark(b, h).await?;
        let clamp = self
            .leds
            .iter()
            .flatten()
            .map(|l| target(l.torch_ma, l.count(), true))
            .max()
            .unwrap_or(0);
        self.set(b, h, TORCH_CLAMP, CURRENT_MASK, clamp).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(())
    }
    async fn trip<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        [first, second]: [u8; 2],
    ) -> Result<()> {
        self.set(b, h, TRIP1, 7, first).await?;
        self.set(b, h, TRIP2, 7, second).await
    }
    /// Current allowed by the die temperature. The trips are moved to
    /// their lowest levels for one look, so that a die near its normal trip
    /// already limits the new request.
    /// linux: update_allowed_flash_current.
    async fn thermal<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<u16> {
        let trips = [
            self.page.byte(b, h, TRIP1).await.map_err(bus)? & 7,
            self.page.byte(b, h, TRIP2).await.map_err(bus)? & 7,
        ];
        self.trips = Some(trips);
        let lowest = [if self.revision == 1 { 3 } else { 0 }, 0];
        self.trip(b, h, lowest).await?;
        let status = self.page.byte(b, h, STATUS2).await.map_err(bus)?;
        self.trip(b, h, trips).await?;
        self.trips = None;
        Ok(if status & OTST2 != 0 {
            500
        } else if status & OTST1 != 0 {
            1000
        } else {
            MAX_TOTAL_MA
        })
    }
    async fn mitigate<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        on: bool,
    ) -> Result<()> {
        if self.mitigated != on {
            self.set(b, h, MITIGATION, 3, u8::from(on)).await?;
            self.mitigated = on;
            if on {
                delay(h, self.timeouts.mitigation).await;
            }
        }
        Ok(())
    }
    fn led(&self, index: usize) -> Result<Led> {
        if self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        Ok(self
            .leds
            .get(index)
            .copied()
            .flatten()
            .ok_or(Invalid::Channel)?)
    }
    async fn release<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: usize,
        led: Led,
    ) -> Result<()> {
        self.set(b, h, ENABLE, led.channels, 0).await?;
        self.used[index] = 0;
        let total: u16 = self.used.iter().sum();
        if total == 0 {
            self.set(b, h, REG_MOD_CTRL, MOD_ENABLE, 0).await?;
        }
        if total < MITIGATE_MA {
            self.mitigate(b, h, false).await?;
        }
        Ok(())
    }
    /// Turn an LED on or change it. Returns the current in milliamperes,
    /// which the die temperature, the other LEDs and `supply_ma` can lower.
    /// `supply_ma` is what the battery can give now, for example from
    /// [`crate::Power::budget_at`]. After an error or a dropped call only
    /// `stop` is accepted, except where the request itself is refused.
    /// linux: qcom_flash_strobe_set, qcom_flash_led_brightness_set,
    /// qcom_flash_external_strobe_set.
    pub async fn light<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: usize,
        light: Light,
        supply_ma: u16,
    ) -> Result<u16> {
        let led = self.led(index)?;
        let shared = self
            .leds
            .iter()
            .enumerate()
            .filter(|&(i, _)| i != index && self.used[i] != 0)
            .filter_map(|(_, l)| *l)
            .any(|l| l.channels & led.channels != 0);
        if shared {
            return Err(Invalid::Pair.into());
        }
        let (ma, max, timer, torch, pin) = match light {
            Light::Torch(ma) => (ma, led.torch_ma, 0, true, false),
            Light::Flash(ma, ms, trigger) => {
                let timer = Mode::Flash(ms).timer().filter(|_| ms <= led.max_ms);
                let timer = timer.ok_or(Invalid::Duration)?;
                (ma, led.flash_ma, timer, false, trigger == Trigger::Pin)
            }
        };
        if ma == 0 || ma > max {
            return Err(Invalid::Current.into());
        }
        enter(h, &mut self.state, State::Changing);
        self.release(b, h, index, led).await?;
        let others: u16 = self.used.iter().sum();
        let limit = self.thermal(b, h).await?.min(supply_ma);
        let ma = ma.min(limit.saturating_sub(others));
        if ma == 0 {
            enter(h, &mut self.state, State::Ready);
            return Err(Invalid::Budget(0).into());
        }
        self.used[index] = ma;
        if others + ma >= MITIGATE_MA {
            self.mitigate(b, h, true).await?;
        }
        let steps = if torch { led.channels } else { 0 };
        self.set(b, h, RESOLUTION, led.channels, steps).await?;
        let code = target(ma, led.count(), torch);
        for i in (0..4).filter(|i| led.channels & (1 << i) != 0) {
            self.set(b, h, TARGET + i, CURRENT_MASK, code).await?;
            self.set(b, h, TIMER + i, 0xff, timer).await?;
            // Level trigger, active high.
            self.set(b, h, STROBE + i, 7, u8::from(pin) << 2 | 1)
                .await?;
        }
        self.set(b, h, REG_MOD_CTRL, MOD_ENABLE, MOD_ENABLE).await?;
        self.set(b, h, ENABLE, led.channels, led.channels).await?;
        enter(h, &mut self.state, State::Ready);
        Ok(ma)
    }
    /// Turn an LED off, also after its pulse expired.
    pub async fn off<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        index: usize,
    ) -> Result<()> {
        let led = self.led(index)?;
        if self.used[index] != 0 {
            enter(h, &mut self.state, State::Changing);
            self.release(b, h, index, led).await?;
            enter(h, &mut self.state, State::Ready);
        }
        Ok(())
    }
    /// Read the faults that concern an LED.
    pub async fn faults<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        index: usize,
    ) -> Result<Faults> {
        let led = self.led(index)?;
        let short = self.page.byte(b, h, STATUS1).await.map_err(bus)?;
        let power = self.page.byte(b, h, STATUS2).await.map_err(bus)?;
        let expired = self.page.byte(b, h, STATUS3).await.map_err(bus)?;
        Ok(Faults::decode(led.channels, [short, power, expired]))
    }
    /// Turn everything off and restore the thermal trips, also after a
    /// failed or dropped call. Repeat it after an error.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        if self.state != State::New {
            enter(h, &mut self.state, State::Changing);
            self.dark(b, h).await?;
            if let Some(trips) = self.trips {
                self.trip(b, h, trips).await?;
                self.trips = None;
            }
        }
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
}
impl Faults {
    /// Decode the three status bytes for a set of channels. The first and
    /// the last have two bits per channel.
    #[must_use]
    pub fn decode(channels: u8, [short, power, expired]: [u8; 3]) -> Self {
        let own = |status: u8| (0..4).any(|i| channels >> i & 1 != 0 && status >> (2 * i) & 1 != 0);
        Self {
            short: own(short),
            timeout: own(expired),
            thermal: power & 0x70 != 0,
            current: power & 0x0e != 0,
            voltage: power & 1 != 0,
        }
    }
}
