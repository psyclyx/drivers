//! Analog converters and digital microphone clocks.
//! linux: wcd937x_tx_swr_ctrl, wcd937x_codec_enable_adc,
//! wcd937x_enable_req, wcd937x_codec_enable_dmic.
use crate::{
    Bias, Controller, Error, Invalid, Result, Routes, Signals, Unsupported, Variant,
    bias::Votes,
    error::{BUSY, STATE, bus},
    io::Io,
    regs::{
        ANA_TX_CH1, ANA_TX_CH2, ANA_TX_CH3, ANA_TX_CH3_HPF, DIGITAL_CDC_ANA_CLK_CTL,
        DIGITAL_CDC_DIG_CLK_CTL, DIGITAL_CDC_DMIC1_CTL, DIGITAL_CDC_REQ_CTL, TX_NEW_TX_CH2_SEL,
    },
    route::detached,
};
use hw::{Diag, Sleep};
use soundwire::{Bus, Direction, Manager, Schedule};
/// ADC one and three analog power levels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Power {
    /// Level zero.
    L0 = 0,
    /// Level one.
    L1 = 1,
    /// Level two.
    L2 = 2,
    /// Level three.
    L3 = 3,
}

/// Second analog converter input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Adc2 {
    /// AMIC2 with button current stream.
    In2,
    /// AMIC3.
    In3,
}

/// Capture settings for one SoundWire bank switch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Capture {
    /// ADC1 through ADC3 mask, starting at bit zero.
    pub analog: u8,
    /// DMIC0 through DMIC5 mask, starting at bit zero.
    pub digital: u8,
    /// Input selection when ADC2 is active.
    pub adc2: Adc2,
    /// Analog gains, indices 0 through 20.
    pub gain: [u8; 3],
    /// ADC1 and ADC3 power controls.
    pub power: [Power; 2],
    /// Microphone supply mask independent of the converter inputs.
    pub bias: u8,
}

impl Capture {
    /// Count audio channels before adding the button current source.
    pub const fn channels(self) -> u8 {
        (self.analog.count_ones() + self.digital.count_ones()) as u8
    }
    /// Validate and expand the capture paths for the selected die.
    pub fn signals(self, variant: Variant) -> Result<Signals> {
        if self.analog > 7
            || self.digital > 63
            || self.bias > 7
            || !(1..=4).contains(&self.channels())
        {
            return Err(Error::Invalid(Invalid::Inputs));
        }
        if self.gain.iter().any(|&g| g > 20) {
            return Err(Error::Invalid(Invalid::Gain));
        }
        if variant == Variant::Wcd9370 && (self.analog & 4 != 0 || self.digital != 0) {
            return Err(Error::Unsupported(Unsupported::Capture));
        }
        let mut signals = Signals(u16::from(self.analog) << 6 | u16::from(self.digital) << 10);
        if self.analog & 2 != 0 && self.adc2 == Adc2::In2 {
            signals |= Signals::MBHC;
        }
        Ok(signals)
    }
    async fn prepare<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        io: &mut Io<'_, B, H>,
    ) -> Result<()> {
        io.set(DIGITAL_CDC_DIG_CLK_CTL, 0x80, 0x80).await?;
        if self.analog != 0 {
            io.set(DIGITAL_CDC_ANA_CLK_CTL, 0x08, 0x08).await?;
            io.set(DIGITAL_CDC_ANA_CLK_CTL, 0x10, 0x10).await?;
            if self.analog & 2 != 0 {
                io.bits(TX_NEW_TX_CH2_SEL, 0x80, self.adc2 == Adc2::In3)
                    .await?;
            }
            for (i, reg) in [ANA_TX_CH1, ANA_TX_CH2, ANA_TX_CH3].into_iter().enumerate() {
                if self.analog & (1 << i) != 0 {
                    io.latch(reg, 0x1f, self.gain[i]).await?;
                    if i != 1 {
                        io.latch(reg, 0x60, (self.power[i / 2] as u8) << 5).await?;
                    }
                }
            }
        }
        self.dmic(io, true).await
    }
    async fn dmic<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        self,
        io: &mut Io<'_, B, H>,
        enable: bool,
    ) -> Result<()> {
        for i in 0..3 {
            if self.digital & (3 << (2 * i)) != 0 {
                let reg = DIGITAL_CDC_DMIC1_CTL.at(i, 1);
                if enable {
                    io.steps(&[(reg, 7, 2), (reg, 8, 8), (reg, 0x70, 0x20)])
                        .await?;
                } else {
                    io.set(reg, 8, 0).await?;
                }
            }
        }
        Ok(())
    }
}
async fn request<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut Io<'_, B, H>,
    enable: bool,
) -> Result<()> {
    // The analog request gates the entire converter bank together.
    if enable {
        io.steps(&[
            (DIGITAL_CDC_REQ_CTL, 2, 2),
            (DIGITAL_CDC_REQ_CTL, 1, 0),
            (ANA_TX_CH2, 0x40, 0x40),
            (ANA_TX_CH3_HPF, 0x40, 0x40),
            (DIGITAL_CDC_DIG_CLK_CTL, 0x70, 0x70),
            (ANA_TX_CH1, 0x80, 0x80),
            (ANA_TX_CH2, 0x40, 0),
            (ANA_TX_CH2, 0x80, 0x80),
            (ANA_TX_CH3, 0x80, 0x80),
        ])
        .await
    } else {
        io.steps(&[
            (ANA_TX_CH1, 0x80, 0),
            (ANA_TX_CH2, 0x80, 0),
            (ANA_TX_CH3, 0x80, 0),
            (DIGITAL_CDC_ANA_CLK_CTL, 8, 0),
            (DIGITAL_CDC_REQ_CTL, 2, 0),
        ])
        .await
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
    /// Power capture clocks and selected bias supplies, install the
    /// complete TX schedule and enable the requested converters.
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
        let signals = capture.signals(self.silicon.ok_or(STATE)?.variant)?;
        routes.check(links.tx, Direction::Capture, signals)?;
        self.begin(tx, h)?;
        let result = async {
            let mut io = Io::new(tx, h, links.tx);
            self.capture_votes(&mut io, capture.bias, true).await?;
            capture.prepare(&mut io).await?;
            io.bus.configure(h, routes.schedule).await.map_err(bus)?;
            if capture.analog != 0 {
                request(&mut io, true).await?;
            }
            self.recording = Some(capture);
            Ok(())
        }
        .await;
        self.finish(h, result)
    }
    /// Release an ADC hold after the macro indicates that its decimator
    /// is ready. Use the one-based converter number in the notification.
    pub async fn release_hold<B: Bus + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        tx: &mut B,
        h: &H,
        adc: u8,
    ) -> Result<()> {
        let (reg, mask) = match adc {
            1 => (ANA_TX_CH2, 0x40),
            2 => (ANA_TX_CH2, 0x20),
            3 => (ANA_TX_CH3_HPF, 0x40),
            _ => return Err(Error::Invalid(Invalid::Inputs)),
        };
        if self.recording.ok_or(STATE)?.analog & (1 << (adc - 1)) == 0 {
            return Err(STATE);
        }
        let links = self.begin(tx, h)?;
        let result = Io::new(tx, h, links.tx).latch(reg, mask, 0).await;
        self.finish(h, result)
    }
    /// Disable converters after muting upstream, leaving any other
    /// SoundWire clients and explicit bias requests active.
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
            if capture.analog != 0 {
                request(&mut io, false).await?;
            }
            io.bus.configure(h, schedule).await.map_err(bus)?;
            capture.dmic(&mut io, false).await?;
            self.capture_votes(&mut io, capture.bias, false).await?;
            self.recording = None;
            self.release_clocks(&mut io).await
        }
        .await;
        self.finish(h, result)
    }
}
