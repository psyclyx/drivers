//! Analog headset on the USB-C connector: plug type and buttons.
//! linux: wcd-mbhc-v2.c, wcd-mbhc-adc.c and wcd939x-mbhc.c.
//!
//! The codec has no mechanical switch contact here. The Type-C port
//! controller reports an audio accessory, the caller routes the pins with
//! the USB switch driver, and then calls [`Controller::connect`].
use crate::{
    Bias, BiasMode, Controller, Error, Events, Fault, Invalid, Result, Wait,
    bias::Votes,
    error::STATE,
    io::{Byte, Io},
    regs as r,
};
use hw::{
    Bound, Diag, Sleep,
    wait::{Paced, delay},
};
use soundwire::Bus;
/// Headset converter input selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mux {
    /// Automatic, for buttons.
    Auto = 0,
    /// Headset microphone.
    In2 = 1,
    /// Input three.
    In3 = 2,
    /// Input four.
    In4 = 3,
    /// Left headphone.
    Left = 4,
    /// Right headphone.
    Right = 5,
}
/// Accessory classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Jack {
    /// No plug.
    Absent,
    /// Three-pole headphone.
    Headphone,
    /// Four-pole headset.
    Headset,
    /// Microphone and ground are swapped. Turn the pair around in the USB
    /// switch and connect again.
    Reversed,
    /// High impedance or extension cable.
    LineOut,
}
/// Button event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Button {
    /// Button index pressed.
    Pressed(u8),
    /// Button index released.
    Released(u8),
    /// Press and release observed together.
    Tap(u8),
}
/// Wiring and electrical calibration of the headset contacts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headset {
    /// Left contact uses a normally open switch.
    pub left_open: bool,
    /// Ground contact uses a normally open switch.
    pub ground_open: bool,
    /// Insertion debounce field (four bits).
    pub plug_debounce: u8,
    /// Button debounce field (two bits).
    pub button_debounce: u8,
    /// Number of calibrated buttons, zero through eight.
    pub buttons: u8,
    /// Upper thresholds for the eight buttons.
    pub button_mv: [u16; 8],
    /// Comparator reference, 1400 through 1700 mV in 100 mV steps.
    pub vref_mv: u16,
    /// Inclusive microphone interval, measured at `reference_mv`.
    pub mic_mv: [u16; 2],
    /// Microphone supply the interval belongs to.
    pub reference_mv: u16,
    /// Left and right headphone levels at 1800 mV above which both channels
    /// indicate swapped contacts. None skips the test.
    pub cross_mv: Option<[u16; 2]>,
}
const THRESHOLD: Error = Error::Invalid(Invalid::Threshold);
/// Supply of the Linux default thresholds. linux: WCD_MBHC_ADC_MICBIAS_MV.
const DEFAULT_MV: u16 = 1800;
/// Quantize a button voltage using 12.5 mV steps, shifted into BTNn.
pub const fn button_code(mv: u16) -> Result<u8> {
    if mv >= 800 {
        return Err(THRESHOLD);
    }
    Ok(((mv * 2 / 25) as u8) << 2)
}
/// Convert a sample to millivolts at the supplied microphone bias.
pub const fn millivolts(raw: u8, bias_mv: u16) -> Result<u16> {
    if bias_mv < 1000 || bias_mv > 2850 {
        return Err(Error::Invalid(Invalid::Bias));
    }
    Ok(((raw as u32 * 125 * bias_mv as u32) / 18_000) as u16)
}
const fn scale(mv: u16, bias_mv: u16, reference_mv: u16) -> u32 {
    mv as u32 * bias_mv as u32 / reference_mv as u32
}
impl Headset {
    /// Linux thresholds and debounce of a USB-C headset. Supply the
    /// calibrated button thresholds.
    pub const fn usb(button_mv: [u16; 8]) -> Self {
        Self {
            left_open: false,
            ground_open: false,
            plug_debounce: 4,
            button_debounce: 2,
            buttons: 8,
            button_mv,
            vref_mv: 1700,
            mic_mv: [75, 1700],
            reference_mv: DEFAULT_MV,
            cross_mv: Some([100; 2]),
        }
    }
    /// Check debounce and voltage fields before changing hardware.
    pub fn check(&self) -> Result<()> {
        if self.plug_debounce > 15
            || self.button_debounce > 3
            || self.buttons > 8
            || !(1400..=1700).contains(&self.vref_mv)
            || !self.vref_mv.is_multiple_of(100)
            || self.mic_mv[0] >= self.mic_mv[1]
            || self.mic_mv[1] > self.reference_mv
            || !(1000..=2850).contains(&self.reference_mv)
        {
            return Err(THRESHOLD);
        }
        for v in self.button_mv.into_iter().take(usize::from(self.buttons)) {
            button_code(v)?;
        }
        Ok(())
    }
    /// Classify the microphone contact with thresholds scaled to the
    /// present supply.
    pub const fn classify(&self, mv: u16, bias_mv: u16) -> Jack {
        if (mv as u32) < scale(self.mic_mv[0], bias_mv, self.reference_mv) {
            Jack::Headphone
        } else if mv as u32 > scale(self.mic_mv[1], bias_mv, self.reference_mv) {
            Jack::LineOut
        } else {
            Jack::Headset
        }
    }
    /// Whether both headphone contacts carry the microphone supply.
    pub fn crossed(&self, left: u16, right: u16, bias_mv: u16) -> bool {
        self.cross_mv.is_some_and(|[l, r]| {
            u32::from(left) > scale(l, bias_mv, DEFAULT_MV)
                && u32::from(right) > scale(r, bias_mv, DEFAULT_MV)
        })
    }
}
/// Detector state kept by the controller.
#[derive(Clone, Copy)]
pub(crate) struct Detector {
    pub(crate) cfg: Headset,
    pub(crate) jack: Jack,
    pub(crate) pressed: Option<u8>,
}
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn configure_headset(&mut self, cfg: &Headset) -> Result<()> {
        self.steps(&[
            // The switch drives the contact, so the pull-up is off.
            (r::MECH_DET_CURRENT, 0x1f, 0x18),
            (r::CTL_2, 0x0f, ((cfg.vref_mv - 1400) / 100) as u8),
            (
                r::MBHC_MECH,
                0xbf,
                0x25 | (u8::from(cfg.left_open) << 4) | (u8::from(cfg.ground_open) << 3),
            ),
            (r::PLUG_DETECT_CTL, 0x0f, cfg.plug_debounce),
            (r::CTL_1, 0x9f, cfg.button_debounce),
            (r::MBHC_ELECT, 0xff, 9),
        ])
        .await?;
        for (i, v) in cfg
            .button_mv
            .into_iter()
            .take(usize::from(cfg.buttons))
            .enumerate()
        {
            self.set(r::MBHC_BTN0.at(i, 1), 0xfc, button_code(v)?)
                .await?;
        }
        Ok(())
    }
    async fn save<const N: usize>(&mut self, regs: [Byte; N]) -> Result<[(Byte, u8); N]> {
        let mut saved = regs.map(|reg| (reg, 0));
        for (reg, value) in &mut saved {
            *value = self.read(*reg).await?;
        }
        Ok(saved)
    }
    async fn restore<T>(&mut self, saved: &[(Byte, u8)], mut result: Result<T>) -> Result<T> {
        if matches!(result, Err(Error::Gone)) {
            return result;
        }
        for &(reg, value) in saved {
            match self.write(reg, value).await {
                Ok(()) => {}
                Err(Error::Gone) => return Err(Error::Gone),
                Err(_) => result = Err(Error::Device(Fault::Restore)),
            }
        }
        result
    }
    /// One conversion. linux: wcd_measure_adc_once.
    async fn adc(&mut self, mux: Mux, bound: Bound, bias: u16) -> Result<u16> {
        let saved = self.save([r::CTL_2, r::MBHC_ELECT, r::CTL_1]).await?;
        let result = async {
            self.steps(&[
                (r::CTL_1, 0x18, 0),
                (r::MBHC_ELECT, 0x86, 0),
                (r::CTL_2, 0x70, (mux as u8) << 4),
                (r::MBHC_ELECT, 0x80, 0x80),
                (r::CTL_1, 8, 8),
            ])
            .await?;
            let mut wait = Paced::start(self.h, Wait::Adc, bound);
            delay(self.h, bound.poll.min(bound.limit)).await;
            loop {
                let status = self.read(r::FSM_STATUS).await?;
                if status & 0x80 != 0 {
                    return Err(Error::Device(Fault::Adc));
                }
                if status & 0x40 != 0 {
                    wait.ready(());
                    break;
                }
                wait.not_yet(status).await?;
            }
            let raw = self.read(r::ADC_RESULT).await?;
            self.set(r::CTL_1, 8, 0).await?;
            self.set(r::MBHC_ELECT, 0x80, 0).await?;
            millivolts(raw, bias)
        }
        .await;
        self.restore(&saved, result).await
    }
}
impl Controller {
    /// Current plug classification.
    pub fn jack(&self) -> Jack {
        self.headset.map_or(Jack::Absent, |d| d.jack)
    }
    /// Currently held headset button, if any.
    pub fn pressed(&self) -> Option<u8> {
        self.headset.and_then(|d| d.pressed)
    }
    /// Program the thresholds of the headset block. Its clock stays off
    /// until an accessory is connected. linux: wcd_mbhc_initialise.
    pub async fn arm_headset<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        cfg: Headset,
    ) -> Result<()> {
        cfg.check()?;
        if self.headset.is_some() {
            return Err(crate::error::BUSY);
        }
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx).configure_headset(&cfg).await;
        if result.is_ok() {
            self.headset = Some(Detector {
                cfg,
                jack: Jack::Absent,
                pressed: None,
            });
        }
        self.finish(h, result)
    }
    /// Disconnect and switch the detector off. Other users of the second
    /// microphone supply keep their votes.
    pub async fn disarm_headset<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<()> {
        self.disconnect(tx, h).await?;
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx)
            .steps(&[(r::MBHC_MECH, 0x04, 0), (r::MBHC_ELECT, 1, 0)])
            .await;
        if result.is_ok() {
            self.headset = None;
        }
        self.finish(h, result)
    }
    async fn headset_bias<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        on: bool,
    ) -> Result<()> {
        self.vote(
            io,
            Bias::Two,
            Votes {
                headset: on,
                ..self.bias[1]
            },
        )
        .await
    }
    async fn detect<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        cfg: &Headset,
    ) -> Result<Jack> {
        let t = self.cfg.timeouts;
        let bias = self.cfg.micbias_mv[1] / 50 * 50;
        io.steps(&[
            (r::ZDET_BIAS_CTL, 0x80, 0),
            (r::CTL_1, 0x84, 0x80),
            (r::MBHC_MECH, 0x80, 0x80),
            (r::MBHC_MECH, 0x20, 0),
            (r::MICB2_RAMP, 0x1c, 0x0c),
            (r::MICB2_RAMP, 0x80, 0x80),
        ])
        .await?;
        self.headset_bias(io, true).await?;
        delay(io.h, t.mic_settle).await;
        let mut jack = Jack::Absent;
        if cfg.cross_mv.is_some() && self.playing.is_none() {
            let left = io.adc(Mux::Left, t.adc, bias).await?;
            let right = io.adc(Mux::Right, t.adc, bias).await?;
            if cfg.crossed(left, right, bias) {
                jack = Jack::Reversed;
            }
        }
        if jack == Jack::Absent {
            jack = cfg.classify(io.adc(Mux::In2, t.adc, bias).await?, bias);
        }
        let buttons = jack == Jack::Headset;
        io.bits(r::CTL_1, 4, buttons).await?;
        let elect = if jack == Jack::Reversed { 8 } else { 0x80 };
        io.set(r::MBHC_ELECT, 0xfe, elect).await?;
        if !buttons {
            self.headset_bias(io, false).await?;
        }
        Ok(jack)
    }
    fn headset_events(&self, buttons: bool) -> Events {
        let idle = self.events.without(Events::HEADSET);
        if buttons {
            idle | Events::PRESS | Events::RELEASE
        } else {
            idle
        }
    }
    /// Classify an accessory after the USB switch has routed its pins.
    /// Repeat the call after the contacts settled or to check again after
    /// [`Jack::Reversed`]. While headphones play, the contact order is not
    /// tested. linux: wcd_mbhc_usbc_ana_event_handler, wcd_correct_swch_plug.
    pub async fn connect<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<Jack> {
        let cfg = self.headset.ok_or(STATE)?.cfg;
        let links = self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            // The pull-downs of the outputs would hide a swapped contact.
            let saved = io.save([r::PA_CTL2]).await?;
            let result = async {
                if self.playing.is_none() {
                    io.set(r::PA_CTL2, 0x50, 0).await?;
                }
                self.detect(&mut io, &cfg).await
            }
            .await;
            let jack = io.restore(&saved, result).await?;
            let buttons = jack == Jack::Headset && cfg.buttons > 0;
            let events = self.headset_events(buttons);
            self.mask(&mut io, events).await?;
            self.headset = Some(Detector {
                cfg,
                jack,
                pressed: None,
            });
            Ok(jack)
        }
        .await;
        self.finish(h, result)
    }
    /// The accessory is gone. Mute playback first. Returns the class of the
    /// removed plug. Safe to call without one.
    pub async fn disconnect<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<Jack> {
        let old = self.headset.ok_or(STATE)?;
        let links = self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            let events = self.headset_events(false);
            self.mask(&mut io, events).await?;
            self.headset_bias(&mut io, false).await?;
            io.steps(&[
                (r::MBHC_ELECT, 0xfe, 8),
                (r::CTL_1, 0x1c, 0),
                (r::MBHC_MECH, 0xa0, 0x20),
                (r::MICB2_RAMP, 0x9c, 0),
                (r::CTL_1, 0x80, 0),
                (r::ZDET_BIAS_CTL, 0x80, 0x80),
            ])
            .await?;
            self.headset = Some(Detector {
                jack: Jack::Absent,
                pressed: None,
                ..old
            });
            Ok(old.jack)
        }
        .await;
        self.finish(h, result)
    }
    /// Read one contact voltage. The second microphone supply must be on.
    pub async fn sample<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        mux: Mux,
    ) -> Result<u16> {
        if self.headset.is_none() || self.bias_mode(Bias::Two) != BiasMode::On {
            return Err(STATE);
        }
        let links = self.begin(tx, h)?;
        let bias = self.cfg.micbias_mv[1] / 50 * 50;
        let result = Io::new(tx, h, links.tx)
            .adc(mux, self.cfg.timeouts.adc, bias)
            .await;
        self.finish(h, result)
    }
    /// Decode the button bits of an interrupt snapshot.
    pub async fn buttons<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        events: Events,
    ) -> Result<Option<Button>> {
        let mut state = self.headset.ok_or(STATE)?;
        if state.jack != Jack::Headset {
            return Ok(None);
        }
        let release = events.contains(Events::RELEASE);
        let mut out = None;
        if events.contains(Events::PRESS) && state.pressed.is_none() {
            let links = self.begin(tx, h)?;
            let result = Io::new(tx, h, links.tx).read(r::MBHC_RESULT_3).await;
            let button = self.finish(h, result)? & 7;
            if button < state.cfg.buttons {
                if release {
                    out = Some(Button::Tap(button));
                } else {
                    state.pressed = Some(button);
                    out = Some(Button::Pressed(button));
                }
            }
        } else if release {
            out = state.pressed.take().map(Button::Released);
        }
        self.headset = Some(state);
        Ok(out)
    }
}
