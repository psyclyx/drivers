//! Mechanical and electrical headset detection, moisture, and buttons.
//! linux: wcd-mbhc-v2.c, wcd-mbhc-adc.c and wcd937x-mbhc.c.
//!
//! For a slow or bouncing plug the caller can schedule another
//! [`Controller::report_jack`] after the contacts have settled.
//! External switches (including analog USB adapters) can supply
//! a debounced plug state directly, without enabling the mechanical IRQ.
use crate::{
    Bias, BiasMode, Controller, Error, Events, Fault, Invalid, Result, Wait,
    bias::{Votes, change_voltage},
    error::STATE,
    io::Io,
    regs::{
        ANA_MBHC_BTN0, ANA_MBHC_ELECT, ANA_MBHC_MECH, ANA_MBHC_RESULT_3, ANA_MBHC_ZDET,
        ANA_MICB2_RAMP, HPH_PA_CTL2, MBHC_NEW_ADC_RESULT, MBHC_NEW_CTL_1, MBHC_NEW_CTL_2,
        MBHC_NEW_FSM_STATUS, MBHC_NEW_INT_MECH_DET_CURRENT, MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL,
        MBHC_NEW_PLUG_DETECT_CTL,
    },
};
use hw::{
    Bound, Diag, Sleep,
    wait::{Paced, delay},
};
use soundwire::Bus;
pub(crate) const BOOST: u16 = 2700;
/// Reference resistor for open-switch moisture sensing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Moisture {
    /// No moisture test.
    Off = 0,
    /// 24 kΩ.
    K24 = 1,
    /// 84 kΩ.
    K84 = 2,
    /// 184 kΩ.
    K184 = 3,
}

/// Headset ADC input selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mux {
    /// Automatic.
    Auto = 0,
    /// Input two.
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

/// Debounced accessory classification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Jack {
    /// No plug.
    Absent,
    /// Three-pole headphone.
    Headphone,
    /// Four-pole headset.
    Headset,
    /// Four-pole headset requiring 2.7 V microphone bias.
    Boosted,
    /// Microphone and ground appear swapped.
    Reversed,
    /// High impedance or extension cable.
    LineOut,
    /// Moisture detected, waiting for drain.
    Wet,
}

impl Jack {
    /// Whether microphone and button sensing are active.
    pub const fn microphone(self) -> bool {
        matches!(self, Self::Headset | Self::Boosted)
    }
}
/// Accessory event from a deferred interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JackEvent {
    /// No change, or a suppressed button.
    None,
    /// New plug type, clears any pressed button.
    Changed(Jack),
    /// Button index pressed.
    Pressed(u8),
    /// Button index released.
    Released(u8),
    /// Press and release observed together.
    Tap(u8),
}

/// Jack wiring and electrical calibration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Headset {
    /// Left contact uses a normally open switch.
    pub left_open: bool,
    /// Ground contact uses a normally open switch.
    pub ground_open: bool,
    /// Enable the ground detector.
    pub ground_detect: bool,
    /// Use an externally reported plug state.
    pub external: bool,
    /// Detect electrical changes on an extension cable.
    pub extension: bool,
    /// Reference resistor, requires a normally open left contact.
    pub moisture: Moisture,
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
    /// Inclusive microphone interval at 1800 mV bias.
    pub mic_mv: [u16; 2],
    /// Maximum left and right headphone levels for ground detection.
    pub cross_mv: Option<[u16; 2]>,
    /// Permit a 2700 mV test and sustained bias for threshold microphones.
    pub allow_boost: bool,
    /// If set, measure the muted headphone load after insertion.
    /// Classify a headphone above this threshold on both channels as
    /// a line output. This is independent of the microphone voltage test.
    pub lineout_ohms: Option<u32>,
}

const THRESHOLD: Error = Error::Invalid(Invalid::Threshold);
/// Quantize a button voltage using 12.5 mV steps, shifted into BTNn.
pub const fn button_code(mv: u16) -> Result<u8> {
    if mv >= 800 {
        return Err(THRESHOLD);
    }
    Ok(((mv * 2 / 25) as u8) << 2)
}
/// Convert an ADC sample to millivolts at the supplied microphone bias.
pub const fn millivolts(raw: u8, bias_mv: u16) -> Result<u16> {
    if bias_mv < 1000 || bias_mv > 2850 {
        return Err(Error::Invalid(Invalid::Bias));
    }
    Ok(((raw as u32 * 125 * bias_mv as u32) / 18_000) as u16)
}
impl Headset {
    /// Linux detector thresholds and debounce for a mechanical jack.
    /// Supply the actual contact polarity and calibrated button thresholds.
    pub const fn mechanical(left_open: bool, ground_open: bool, button_mv: [u16; 8]) -> Self {
        Self {
            left_open,
            ground_open,
            ground_detect: false,
            external: false,
            extension: false,
            moisture: Moisture::Off,
            plug_debounce: 6,
            button_debounce: 2,
            buttons: 8,
            button_mv,
            lineout_ohms: None,
            vref_mv: 1700,
            mic_mv: [75, 1700],
            cross_mv: Some([100; 2]),
            allow_boost: false,
        }
    }
    /// Apply a packed, little-endian WCD MBHC v2 calibration record.
    /// Only the headset comparator voltage and the high button
    /// thresholds are consumed on WCD937x. Other fields, including
    /// the software impedance table, are ignored. The host retains
    /// all wiring, ADC and impedance policy.
    ///
    /// linux: wcd-mbhc-v2.h WCD_MBHC_CAL_MIN_SIZE, wcd_mbhc_fw_validate,
    /// wcd_program_hs_vref and wcd937x_mbhc_program_btn_thr.
    pub fn calibrated(mut self, data: &[u8]) -> Result<Self> {
        const PLUG: usize = 16 + 20;
        const BUTTONS: usize = PLUG + 16;
        const DETECT_SIZE: usize = 34;
        const MINIMUM: usize = BUTTONS + DETECT_SIZE + 16 + 4;
        if data.len() < MINIMUM {
            return Err(THRESHOLD);
        }
        let count = data[BUTTONS + 13];
        let n = usize::from(count);
        if n > self.button_mv.len() || data.len() < BUTTONS + DETECT_SIZE + 4 * n {
            return Err(THRESHOLD);
        }
        let reference = u16::from_le_bytes([data[PLUG + 12], data[PLUG + 13]]);
        self.vref_mv = reference / 100 * 100;
        let base = BUTTONS + 28 + 2 * n;
        self.buttons = count;
        for (field, raw) in self.button_mv[..n]
            .iter_mut()
            .zip(data[base..][..n * 2].as_chunks::<2>().0)
        {
            *field = u16::from_le_bytes(*raw);
        }
        self.check()?;
        Ok(self)
    }
    /// Check switch, debounce and voltage fields before changing hardware.
    pub fn check(self) -> Result<()> {
        if (self.moisture != Moisture::Off && (self.external || !self.left_open))
            || self.plug_debounce > 15
            || self.button_debounce > 3
            || self.buttons > 8
            || self.lineout_ohms == Some(0)
            || !(1400..=1700).contains(&self.vref_mv)
            || !self.vref_mv.is_multiple_of(100)
            || self.mic_mv[0] >= self.mic_mv[1]
            || self.mic_mv[1] > 1800
        {
            return Err(THRESHOLD);
        }
        for v in self.button_mv.into_iter().take(usize::from(self.buttons)) {
            button_code(v)?;
        }
        Ok(())
    }
    /// Classify the microphone contact using thresholds scaled to
    /// the current bias voltage.
    pub const fn classify(self, mv: u16, bias_mv: u16) -> Jack {
        let lo = self.mic_mv[0] as u32 * bias_mv as u32 / 1800;
        let hi = self.mic_mv[1] as u32 * bias_mv as u32 / 1800;
        if (mv as u32) < lo {
            Jack::Headphone
        } else if mv as u32 > hi {
            Jack::LineOut
        } else {
            Jack::Headset
        }
    }
    fn events(self, jack: Jack) -> Events {
        let mut enabled = Events::NONE;
        if !self.external {
            enabled |= Events::SWITCH;
        }
        if self.moisture != Moisture::Off {
            enabled |= Events::MOISTURE;
        }
        if jack.microphone() && self.buttons > 0 {
            enabled |= Events::PRESS | Events::RELEASE;
        }
        if self.extension {
            match jack {
                Jack::LineOut => enabled |= Events::LEGACY,
                Jack::Headset | Jack::Boosted | Jack::Headphone => enabled |= Events::ELECTRICAL,
                _ => {}
            }
        }
        enabled
    }
}
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn configure_headset(&mut self, cfg: Headset) -> Result<()> {
        self.set(
            MBHC_NEW_INT_MECH_DET_CURRENT,
            0x1f,
            if cfg.external { 0x18 } else { 8 },
        )
        .await?;
        self.set(
            MBHC_NEW_CTL_2,
            0x0f,
            ((cfg.moisture as u8) << 2) | ((cfg.vref_mv - 1400) / 100) as u8,
        )
        .await?;
        self.set(
            ANA_MBHC_MECH,
            0x3f,
            0x25 | ((cfg.left_open as u8) << 4) | ((cfg.ground_open as u8) << 3),
        )
        .await?;
        if cfg.ground_detect {
            self.set(ANA_MBHC_MECH, 2, 2).await?;
            self.set(ANA_MBHC_MECH, 0x40, 0x40).await?;
        }
        self.bits(ANA_MBHC_MECH, 0x80, !cfg.external).await?;
        self.set(MBHC_NEW_PLUG_DETECT_CTL, 0x0f, cfg.plug_debounce)
            .await?;
        self.set(MBHC_NEW_CTL_1, 0x1f, cfg.button_debounce).await?;
        self.set(ANA_MBHC_ELECT, 0xff, 9).await?;
        self.bits(MBHC_NEW_CTL_1, 0x80, !cfg.external).await?;
        for (i, v) in cfg
            .button_mv
            .into_iter()
            .take(usize::from(cfg.buttons))
            .enumerate()
        {
            self.set(ANA_MBHC_BTN0.at(i, 1), 0xfc, button_code(v)?)
                .await?;
        }
        Ok(())
    }
    async fn adc(&mut self, mux: Mux, bound: Bound, bias: u16) -> Result<u16> {
        let saved = self
            .save([MBHC_NEW_CTL_2, ANA_MBHC_ELECT, MBHC_NEW_CTL_1])
            .await?;
        let result = async {
            self.steps(&[
                (MBHC_NEW_CTL_1, 0x18, 0),
                (ANA_MBHC_ELECT, 0x86, 0),
                (MBHC_NEW_CTL_2, 0x70, (mux as u8) << 4),
                (ANA_MBHC_ELECT, 0x80, 0x80),
                (MBHC_NEW_CTL_1, 8, 8),
            ])
            .await?;
            let mut wait = Paced::start(self.h, Wait::Adc, bound);
            delay(self.h, bound.poll.min(bound.limit)).await;
            loop {
                let status = self.read(MBHC_NEW_FSM_STATUS).await?;
                if status & 0x80 != 0 {
                    return Err(Error::Device(Fault::Adc));
                }
                if status & 0x40 != 0 {
                    wait.ready(());
                    break;
                }
                wait.not_yet(status).await?;
            }
            let raw = self.read(MBHC_NEW_ADC_RESULT).await?;
            self.set(MBHC_NEW_CTL_1, 8, 0).await?;
            self.set(ANA_MBHC_ELECT, 0x80, 0).await?;
            millivolts(raw, bias)
        }
        .await;
        self.restore(&saved, result).await
    }
    async fn wet(&mut self, cfg: Headset) -> Result<bool> {
        if cfg.moisture == Moisture::Off {
            return Ok(false);
        }
        self.set(MBHC_NEW_CTL_2, 0x0c, (cfg.moisture as u8) << 2)
            .await?;
        let wet = self.read(MBHC_NEW_FSM_STATUS).await? & 0x20 == 0;
        if wet {
            self.set(ANA_MBHC_MECH, 0xc0, 0).await?;
        }
        self.bits(MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL, 4, wet)
            .await?;
        if wet {
            self.set(ANA_MBHC_MECH, 0x20, 0x20).await?;
            self.set(ANA_MBHC_MECH, 0x80, 0x80).await?;
            self.bits(ANA_MBHC_MECH, 0x40, cfg.ground_detect).await?;
        } else {
            self.set(MBHC_NEW_CTL_2, 0x0c, 0).await?;
        }
        Ok(wet)
    }
}
impl Controller {
    /// Current plug classification.
    pub const fn jack(&self) -> Jack {
        self.jack
    }
    /// Load observed on the most recent insertion or recheck with
    /// impedance detection enabled. Cleared on unplug or reset.
    pub const fn jack_impedance(&self) -> Option<crate::Impedance> {
        self.load
    }
    /// Currently held headset button, if any.
    pub const fn pressed(&self) -> Option<u8> {
        self.pressed
    }
    /// Start switch detection, clock the headset block and set button
    /// calibration. External mode starts clocking at insertion.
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
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            io.configure_headset(cfg).await?;
            self.mask(&mut io, self.events | cfg.events(Jack::Absent))
                .await?;
            self.delivery.stop_headset();
            self.headset = Some(cfg);
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    /// Stop the detector and release the headset bias request. Other
    /// users of MICB2 retain their votes.
    pub async fn disarm_headset<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
    ) -> Result<()> {
        self.headset.ok_or(STATE)?;
        let links = self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            self.mask(&mut io, self.events.without(Events::HEADSET))
                .await?;
            self.remove_jack(&mut io).await?;
            io.steps(&[
                (ANA_MBHC_MECH, 0xc0, 0),
                (ANA_MBHC_MECH, 0x06, 0),
                (ANA_MBHC_ELECT, 1, 0),
                (MBHC_NEW_CTL_1, 0x80, 0),
                (MBHC_NEW_INT_MECH_DET_CURRENT, 0x1f, 0x18),
            ])
            .await?;
            self.delivery.stop_headset();
            self.headset = None;
            self.jack = Jack::Absent;
            self.inserted = None;
            self.pressed = None;
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    /// Read one ADC voltage, preserving the current detection mode.
    /// MICB2 must be active.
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
        let result = Io::new(tx, h, links.tx)
            .adc(mux, self.cfg.timeouts.adc, self.bias_mv(Bias::Two))
            .await;
        self.finish(h, result)
    }
    async fn jack_bias<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        mode: BiasMode,
    ) -> Result<()> {
        self.vote(
            io,
            Bias::Two,
            Votes {
                headset: mode,
                ..self.bias[1]
            },
        )
        .await
    }
    async fn remove_jack<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
    ) -> Result<()> {
        self.load = None;
        io.steps(&[
            (ANA_MBHC_ELECT, 0xfe, 8),
            (MBHC_NEW_CTL_1, 0x1c, 0),
            (ANA_MBHC_ZDET, 2, 0),
            (ANA_MBHC_MECH, 0x20, 0x20),
            (MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL, 4, 0),
            (MBHC_NEW_CTL_2, 0x0c, 0),
            (ANA_MICB2_RAMP, 0x9c, 0),
        ])
        .await?;
        if self.jack == Jack::Boosted {
            change_voltage(
                io,
                Bias::Two,
                self.cfg.micbias_mv[1],
                self.cfg.timeouts.voltage,
            )
            .await?;
        }
        self.jack_bias(io, BiasMode::Off).await?;
        if self.headset.is_some_and(|cfg| cfg.external) {
            io.set(MBHC_NEW_CTL_1, 0x80, 0).await?;
        }
        Ok(())
    }
    async fn detect<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        cfg: Headset,
    ) -> Result<Jack> {
        let t = self.cfg.timeouts;
        let bias = self.cfg.micbias_mv[1] / 50 * 50;
        if self.jack == Jack::Boosted {
            change_voltage(io, Bias::Two, bias, t.voltage).await?;
        }
        if io.wet(cfg).await? {
            self.load = None;
            self.jack_bias(io, BiasMode::Off).await?;
            io.set(ANA_MBHC_ELECT, 0xfe, 8).await?;
            return Ok(Jack::Wet);
        }
        io.set(ANA_MBHC_MECH, 0x20, 0).await?;
        io.set(MBHC_NEW_CTL_1, 0x84, 0x80).await?;
        io.set(ANA_MICB2_RAMP, 0x1c, 0x0c).await?;
        io.set(ANA_MICB2_RAMP, 0x80, 0x80).await?;
        self.jack_bias(io, BiasMode::On).await?;
        delay(io.h, t.mic_settle).await;
        let mut jack = Jack::Absent;
        if let Some([left, right]) = cfg.cross_mv.filter(|_| self.playing.is_none()) {
            let l = io.adc(Mux::Left, t.adc, bias).await?;
            let r = io.adc(Mux::Right, t.adc, bias).await?;
            if l > left || r > right {
                jack = Jack::Reversed;
            }
        }
        if jack != Jack::Reversed {
            jack = cfg.classify(io.adc(Mux::In2, t.adc, bias).await?, bias);
            if jack == Jack::LineOut
                && cfg.allow_boost
                && bias < BOOST
                && self.bias[1].external != BiasMode::On
                && !self.bias[1].capture
            {
                change_voltage(io, Bias::Two, BOOST, t.voltage).await?;
                delay(io.h, t.mic_settle).await;
                let special = io.adc(Mux::In2, t.adc, BOOST).await;
                if matches!(special,Ok(mv) if cfg.classify(mv,BOOST)==Jack::Headset) {
                    jack = Jack::Boosted;
                } else if !matches!(special, Err(Error::Gone)) {
                    change_voltage(io, Bias::Two, bias, t.voltage).await?;
                    delay(io.h, t.mic_settle).await;
                }
                special?;
            }
        }
        if jack == Jack::Reversed {
            self.load = None;
        } else if let Some(limit) = cfg.lineout_ohms {
            if self.playing.is_none() {
                self.load = None;
                self.load = Some(io.measure(cfg.left_open, &t).await?);
            }
            if jack == Jack::Headphone && self.load.is_some_and(|z| z.line_out(limit)) {
                jack = Jack::LineOut;
            }
        }
        let extension = cfg.extension && jack == Jack::LineOut;
        io.bits(ANA_MBHC_ZDET, 2, extension).await?;
        io.bits(MBHC_NEW_CTL_1, 4, jack.microphone()).await?;
        let elect = if extension {
            0x8e
        } else if jack == Jack::Reversed {
            8
        } else {
            0x80
        };
        io.set(ANA_MBHC_ELECT, 0xfe, elect).await?;
        if !jack.microphone() {
            self.jack_bias(io, BiasMode::Off).await?;
        }
        Ok(jack)
    }
    /// Process insertion, removal, or a scheduled recheck. Also used to
    /// supply an externally debounced plug state.
    pub async fn report_jack<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        present: bool,
    ) -> Result<JackEvent> {
        let cfg = self.headset.ok_or(STATE)?;
        let links = self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            let jack = if present {
                delay(h, self.cfg.timeouts.mechanical).await;
                let saved = io.save([HPH_PA_CTL2]).await?;
                let result = async {
                    if self.playing.is_none() {
                        io.set(HPH_PA_CTL2, 0x50, 0).await?;
                    }
                    self.detect(&mut io, cfg).await
                }
                .await;
                io.restore(&saved, result).await?
            } else {
                self.remove_jack(&mut io).await?;
                Jack::Absent
            };
            self.mask(
                &mut io,
                self.events.without(Events::HEADSET) | cfg.events(jack),
            )
            .await?;
            if jack == self.jack {
                return Ok(JackEvent::None);
            }
            self.jack = jack;
            self.inserted = jack.microphone().then(|| h.now());
            self.pressed = None;
            Ok(JackEvent::Changed(jack))
        }
        .await;
        self.finish(h, result)
    }
    /// Dispatch the enabled accessory bits returned by
    /// [`Controller::interrupts`]. Plug changes supersede button events.
    pub async fn service_jack<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        events: Events,
    ) -> Result<JackEvent> {
        let cfg = self.headset.ok_or(STATE)?;
        self.running()?;
        let links = self.check_tx(tx, h)?;
        let mut io = Io::new(tx, h, links.tx);
        let active = Events(events.0 & cfg.events(self.jack).0);
        if active.intersects(Events::SWITCH) {
            let present = io.read(ANA_MBHC_MECH).await? & 0x20 != 0;
            return self.report_jack(tx, h, present).await;
        }
        if active.intersects(Events::ELECTRICAL | Events::LEGACY | Events::MOISTURE) {
            let present = cfg.external || io.read(ANA_MBHC_RESULT_3).await? & 0x10 == 0;
            return self.report_jack(tx, h, present).await;
        }
        let release = active.contains(Events::RELEASE);
        if active.contains(Events::PRESS)
            && self.pressed.is_none()
            && self
                .inserted
                .is_some_and(|at| h.now().since(at) >= self.cfg.timeouts.button)
        {
            let button = io.read(ANA_MBHC_RESULT_3).await? & 7;
            if button >= cfg.buttons {
                return Ok(JackEvent::None);
            }
            if release {
                return Ok(JackEvent::Tap(button));
            }
            self.pressed = Some(button);
            return Ok(JackEvent::Pressed(button));
        }
        if release && let Some(button) = self.pressed.take() {
            return Ok(JackEvent::Released(button));
        }
        Ok(JackEvent::None)
    }
}
