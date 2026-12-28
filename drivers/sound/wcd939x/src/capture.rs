//! Analog converters and digital microphone clocks.
//! linux: wcd939x_tx_swr_ctrl, wcd939x_codec_enable_adc,
//! wcd939x_enable_req, wcd939x_codec_enable_dmic.
use crate::{
    Bias, Controller, Error, Result, Routes, Signals,
    bias::Votes,
    error::{BUSY, GAIN, INPUTS, STATE, bus},
    io::Io,
    regs::{
        CDC_AMIC_CTL, CDC_ANA_CLK_CTL, CDC_DIG_CLK_CTL, CDC_DMIC_CTL, CDC_DMIC_RATE_1_2,
        CDC_DMIC1_CTL, CDC_REQ_CTL, CDC_TX_ANA_MODE_0_1, SWR_TX_CLK_RATE, TX_CH1, TX_CH12_MUX,
    },
    route::detached,
};
use core::time::Duration;
use hw::{Diag, Sleep, time::us, wait::delay};
use soundwire::{Bus, Direction, Manager, Schedule};
/// Converter power mode. linux: ADC_MODE_HIFI to ADC_MODE_ULP2.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Power {
    /// High fidelity.
    HiFi,
    /// Reduced-power high fidelity.
    LoHiFi,
    /// Normal.
    Normal,
    /// Low power.
    Low,
    /// Ultra-low power, 1.2 MHz.
    Ulp1,
    /// Ultra-low power, 0.6 MHz.
    Ulp2,
}
impl Power {
    /// linux: wcd939x_get_adc_mode.
    const fn code(self) -> u8 {
        match self {
            Self::HiFi => 1,
            Self::LoHiFi => 2,
            Self::Normal => 3,
            Self::Low => 5,
            Self::Ulp1 => 9,
            Self::Ulp2 => 11,
        }
    }
    /// Stream rate of one converter in Hz. linux: wcd939x_get_clk_rate.
    pub const fn rate(self) -> u32 {
        match self {
            Self::HiFi | Self::LoHiFi | Self::Normal => 9_600_000,
            Self::Low => 4_800_000,
            Self::Ulp1 => 1_200_000,
            Self::Ulp2 => 600_000,
        }
    }
}
/// Analog microphone pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Input {
    /// AMIC1.
    In1 = 1,
    /// AMIC2, the headset microphone. Reaches converters one and two.
    In2 = 2,
    /// AMIC3.
    In3 = 3,
    /// AMIC4.
    In4 = 4,
    /// AMIC5.
    In5 = 5,
}
impl Input {
    /// Digital microphone pair on the same pins, if any.
    const fn shared(self) -> u8 {
        match self {
            Self::In1 => 0x03,
            Self::In2 => 0,
            Self::In3 => 0x0c,
            Self::In4 => 0x30,
            Self::In5 => 0xc0,
        }
    }
}
/// One analog converter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Adc {
    /// Microphone pin.
    pub input: Input,
    /// Analog gain index from 0 to 20, 20 is loudest.
    pub gain: u8,
    /// Power mode.
    pub power: Power,
}
/// Input selector field: register index, mask and value.
const fn mux(adc: usize, input: Input) -> Option<(usize, u8, u8)> {
    let code = input as u8;
    let code = match (adc, input) {
        (0 | 1, _) | (_, Input::In1) => code,
        (_, Input::In2) => return None,
        // The upper converters have no AMIC2 position.
        _ => code - 1,
    };
    Some(if adc & 1 == 0 {
        (adc / 2, 0x07, code)
    } else {
        (adc / 2, 0x38, code << 3)
    })
}
/// Rate field of one frame bank. Unlisted rates select full speed.
/// linux: wcd939x_set_swr_clk_rate.
pub(crate) const fn rate_code(hz: u32) -> u8 {
    match hz {
        600_000 => 6,
        1_200_000 => 5,
        2_400_000 => 3,
        4_800_000 => 1,
        _ => 0,
    }
}
/// Capture settings for one SoundWire bank switch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture {
    /// Converters one to four.
    pub analog: [Option<Adc>; 4],
    /// DMIC0 through DMIC7 mask, starting at bit zero. A pair shares its
    /// pins with AMIC1, AMIC3, AMIC4 or AMIC5.
    pub digital: u8,
    /// Send the button current source with AMIC2 on converter two.
    /// It occupies the channel of DMIC2.
    pub button: bool,
    /// Microphone supply mask independent of the converter inputs.
    pub bias: u8,
}
impl Capture {
    /// Validate and expand the capture paths.
    pub fn signals(self) -> Result<Signals> {
        let mut signals = Signals(u32::from(self.digital) << 12);
        for (i, adc) in self.analog.iter().enumerate() {
            let Some(adc) = adc else { continue };
            if adc.gain > 20 {
                return Err(GAIN);
            }
            if mux(i, adc.input).is_none() || adc.input.shared() & self.digital != 0 {
                return Err(INPUTS);
            }
            signals |= Signals(1 << (8 + i));
        }
        if self.button {
            let headset = self.analog[1].is_some_and(|a| a.input == Input::In2);
            if !headset || self.digital & 4 != 0 {
                return Err(INPUTS);
            }
            signals |= Signals::MBHC;
        }
        if signals.is_empty() || self.bias > 15 {
            return Err(INPUTS);
        }
        Ok(signals)
    }
    /// Rate field for both frame banks: the best power mode in use times
    /// the number of converters, up to full speed.
    pub(crate) fn clock(self) -> u8 {
        let active = self.analog.iter().flatten();
        let count = active.clone().count() as u32;
        let hz = active.map(|a| a.power).min().map_or(0, Power::rate) * count;
        rate_code(hz) * 0x11
    }
    fn has_analog(self) -> bool {
        self.analog.iter().any(Option::is_some)
    }
}
/// linux: usleep_range(250, 260) in wcd939x_codec_enable_dmic.
const SHARED_PIN: Duration = us(250);
impl<B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'_, B, H> {
    async fn converter(&mut self, i: usize, adc: Adc) -> Result<()> {
        let (reg, mask, value) = mux(i, adc.input).ok_or(INPUTS)?;
        self.set(TX_CH12_MUX.at(reg, 1), mask, value).await?;
        self.set(TX_CH1.at(i, 1), 0x1f, adc.gain).await?;
        // The even converter of each pair holds both high-pass bits.
        let hold = TX_CH1.at(i | 1, 1);
        let bit = 0x40 >> (i & 1);
        let nibble = 4 * (i & 1);
        self.steps(&[
            (CDC_ANA_CLK_CTL, 0x08, 0x08),
            (CDC_ANA_CLK_CTL, 0x10, 0x10),
            (CDC_REQ_CTL, 0x02, 0x02),
            (CDC_REQ_CTL, 0x01, 0),
            (hold, bit, bit),
            (
                CDC_TX_ANA_MODE_0_1.at(i / 2, 1),
                0x0f << nibble,
                adc.power.code() << nibble,
            ),
            (CDC_DIG_CLK_CTL, 0x10 << i, 0x10 << i),
            (hold, bit, 0),
        ])
        .await
    }
    async fn microphone_pairs(&mut self, digital: u8, on: bool) -> Result<()> {
        for pair in 0..4 {
            let used = digital >> (2 * pair) & 3;
            if used == 0 {
                continue;
            }
            let ctl = CDC_DMIC1_CTL.at(pair, 1);
            let pins = 1 << pair;
            // The left channel of the second pair has its own gate.
            let left = pair == 1 && used & 1 != 0;
            if on {
                self.set(CDC_AMIC_CTL, pins, 0).await?;
                delay(self.h, SHARED_PIN).await;
                if left {
                    self.set(ctl, 0x80, 0x80).await?;
                }
                let nibble = 4 * (pair & 1);
                self.steps(&[
                    (
                        CDC_DMIC_RATE_1_2.at(pair / 2, 1),
                        0x0f << nibble,
                        3 << nibble,
                    ),
                    (ctl, 0x08, 0x08),
                    (CDC_DMIC_CTL, 0x02, 0x02),
                    (CDC_DMIC_CTL, 0x04, 0x04),
                ])
                .await?;
            } else {
                self.set(CDC_AMIC_CTL, pins, pins).await?;
                if left {
                    self.set(ctl, 0x80, 0).await?;
                }
                self.set(ctl, 0x08, 0).await?;
            }
        }
        Ok(())
    }
}
impl Controller {
    async fn capture_votes<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut Io<'_, B, H>,
        mask: u8,
        on: bool,
    ) -> Result<()> {
        for (i, b) in Bias::ALL.into_iter().enumerate() {
            if mask & (1 << i) != 0 {
                let votes = Votes {
                    capture: on,
                    ..self.bias[i]
                };
                self.vote(io, b, votes).await?;
            }
        }
        Ok(())
    }
    /// Power the selected bias supplies, converters and digital microphone
    /// clocks, then install the complete transmit schedule.
    pub async fn record<B: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        capture: Capture,
        routes: Routes<'_>,
    ) -> Result<()> {
        let links = self.running()?;
        if self.recording.is_some() {
            return Err(BUSY);
        }
        let signals = capture.signals()?;
        routes.check(links.tx, Direction::Capture, signals)?;
        self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            self.capture_votes(&mut io, capture.bias, true).await?;
            for (i, adc) in capture.analog.into_iter().enumerate() {
                if let Some(adc) = adc {
                    io.converter(i, adc).await?;
                }
            }
            io.microphone_pairs(capture.digital, true).await?;
            // No codec stream is running, so both banks can change now.
            io.write(SWR_TX_CLK_RATE, capture.clock()).await?;
            io.bus.configure(h, routes.schedule).await.map_err(bus)?;
            self.recording = Some(capture);
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    /// Set the analog gain (0 to 20) of an active converter, numbered
    /// from zero.
    pub async fn adc_gain<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        adc: usize,
        gain: u8,
    ) -> Result<()> {
        if gain > 20 {
            return Err(GAIN);
        }
        let mut path = self.recording.ok_or(STATE)?;
        path.analog
            .get_mut(adc)
            .and_then(Option::as_mut)
            .ok_or(Error::Invalid(crate::Invalid::Inputs))?
            .gain = gain;
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx)
            .latch(TX_CH1.at(adc, 1), 0x1f, gain)
            .await;
        self.finish(h, result)?;
        self.recording = Some(path);
        Ok(())
    }
    /// Disconnect the capture channels after muting upstream, then stop
    /// the converters. Other SoundWire clients and explicit bias requests
    /// stay active.
    pub async fn stop_recording<B: Manager + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        schedule: Schedule<'_>,
    ) -> Result<()> {
        let capture = self.recording.ok_or(STATE)?;
        let links = self.running()?;
        detached(schedule, links.tx)?;
        self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            io.bus.configure(h, schedule).await.map_err(bus)?;
            io.write(SWR_TX_CLK_RATE, 0).await?;
            io.microphone_pairs(capture.digital, false).await?;
            for (i, adc) in capture.analog.iter().enumerate() {
                if adc.is_some() {
                    let mode = CDC_TX_ANA_MODE_0_1.at(i / 2, 1);
                    io.set(mode, 0x0f << (4 * (i & 1)), 0).await?;
                    io.set(CDC_DIG_CLK_CTL, 0x10 << i, 0).await?;
                }
            }
            if capture.has_analog() {
                io.set(CDC_ANA_CLK_CTL, 0x10, 0).await?;
                io.set(CDC_ANA_CLK_CTL, 0x08, 0).await?;
            }
            self.capture_votes(&mut io, capture.bias, false).await?;
            self.recording = None;
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
}
