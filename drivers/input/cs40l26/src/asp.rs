//! I²S/TDM input, clock switching and optional audio-to-haptics.
//! linux: cs40l26-codec.c cs40l26_pcm_hw_params, cs40l26_swap_ext_clk,
//! cs40l26_asp_rx and cs40l26_dsp_tx.
use crate::{
    Controller, Error, Event, Invalid, Result, Revision, State, Wait,
    ctrl::{BAD_STATE, Runtime, live, mailbox, set},
    effects::STOP,
    error::image,
    irq,
    regs::{
        ASP_CONTROL2, ASP_DATA_CONTROL5, ASP_ENABLES1, ASP_FRAME_CONTROL5, ASPTX1_INPUT,
        DACPCM1_INPUT, MONITOR_FILT, REFCLK_INPUT,
    },
    wire::algorithm::A2H,
};
use cirrus_dsp::{Coefficients, Transport};
use hw::{Diag, Sleep, lifecycle::enter, wait::Paced};
use serial_audio::{Endpoint, Frame, Idle, Timing};
mod parameter;
pub use parameter::Parameter;
const BAD: Error = Error::Invalid(Invalid::Stream);
/// Host framing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// I²S stereo.
    I2s,
    /// DSP mode A.
    DspA,
}

/// ASP signal path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Path {
    /// First ASP receiver directly to DAC.
    Direct,
    /// DSP processed stream.
    Dsp,
    /// Audio-to-haptic conversion.
    AudioHaptics(Audio),
}

/// Audio-to-haptic controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Audio {
    /// A2H volume, 1 to 0x7fffff.
    pub level: u32,
    /// Delay in samples, 0 to 400.
    pub delay: u16,
}

/// Host-clocked PCM input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// Frame format.
    pub format: Format,
    /// Sample rate, 48 or 96 kHz.
    pub rate_hz: u32,
    /// Physical slot width in bits.
    pub width: u8,
    /// PCM width, 16 or 24 bits.
    pub word: u8,
    /// Slots per frame.
    pub slots: u8,
    /// Receive slots.
    pub rx: [u8; 2],
    /// Invert bit clock.
    pub invert_bclk: bool,
    /// Invert frame clock.
    pub invert_frame: bool,
    /// Source routing.
    pub path: Path,
    /// Optional I²S attenuation, 0 to 0x1fffff.
    pub attenuation: Option<u32>,
}

/// Firmware-defined ASP feedback pin settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Feedback {
    /// Slots used by TX1 and TX2.
    pub tx: [u8; 2],
    /// Electrical behavior outside the two driven slots.
    pub idle: Idle,
}

/// Validated register fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fields {
    /// BCLK PLL selector.
    pub clock: u8,
    /// ASP_CONTROL2 bits.
    pub format: u32,
    /// ASP_FRAME_CONTROL5 bits.
    pub rx: u32,
    /// Dual-rate V/I monitor bit.
    pub dual: u32,
}

/// PLL reference code for supported host clocks.
pub const fn clock(hz: u32) -> Option<u8> {
    match hz {
        32_768 => Some(0),
        1_536_000 => Some(0x1b),
        3_072_000 => Some(0x21),
        6_144_000 => Some(0x28),
        9_600_000 => Some(0x30),
        12_288_000 => Some(0x33),
        _ => None,
    }
}
impl Stream {
    /// Check PCM geometry before switching clocks.
    pub fn fields(self) -> Result<Fields> {
        self.compile().map(|(fields, _)| fields)
    }
    /// Check the ASP fields and describe the active pins. Both TX lanes
    /// run during playback. Supply their firmware-selected slots and idle
    /// behavior whenever SDOUT is connected to the shared return line.
    /// Pass `None` only for a physically isolated feedback pin.
    pub fn endpoint(self, feedback: Option<Feedback>) -> Result<Endpoint> {
        let (_, mut ep) = self.compile()?;
        if let Some(feedback) = feedback {
            ep.tx = ep.frame.bitmap(feedback.tx).map_err(|_| BAD)?;
            ep.idle = feedback.idle;
        }
        Ok(ep)
    }
    fn compile(self) -> Result<(Fields, Endpoint)> {
        if !matches!(self.rate_hz, 48_000 | 96_000)
            || !matches!(self.word, 16 | 24)
            || self.width > 32
            || self
                .attenuation
                .is_some_and(|v| !Parameter::Attenuation.valid(v))
            || matches!(self.path,Path::AudioHaptics(a) if !Parameter::Level.valid(a.level)||!Parameter::Delay.valid(u32::from(a.delay)))
        {
            return Err(BAD);
        }
        let timing = match self.format {
            Format::I2s => Timing::I2S,
            Format::DspA => Timing::DSP_A,
        }
        .polarity(self.invert_bclk, self.invert_frame);
        let frame = Frame::new(timing, self.rate_hz, self.slots, self.width).map_err(|_| BAD)?;
        if !frame.fits(self.word) {
            return Err(BAD);
        }
        let receive = frame.bitmap(self.rx).map_err(|_| BAD)?;
        let clock = clock(frame.bclk()).ok_or(BAD)?;
        let format = u32::from(self.width) << 24
            | if self.format == Format::I2s { 0x200 } else { 0 }
            | u32::from(self.invert_bclk) << 6
            | u32::from(self.invert_frame) << 2;
        let rx = u32::from(self.rx[0]) | u32::from(self.rx[1]) << 8;
        let dual = u32::from(self.rate_hz == 96_000) << 16;
        Ok((
            Fields {
                clock,
                format,
                rx,
                dual,
            },
            Endpoint {
                frame,
                provider: false,
                tx: 0,
                rx: receive,
                idle: Idle::Release,
            },
        ))
    }
}
async fn switch<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
    io: &mut T,
    h: &H,
    code: Option<u8>,
) -> Result<()> {
    io.update(h, REFCLK_INPUT, 0x800, 0x800).await?;
    let value = code.map_or(5, |v| u32::from(v) << 5);
    io.update(h, REFCLK_INPUT, 0x7e7, value).await?;
    io.update(h, REFCLK_INPUT, 0x800, 0).await
}
impl Controller<'_> {
    /// Apply trusted A2H coefficients to idle firmware, then request
    /// reinitialization of the A2H algorithm.
    pub async fn tune_audio<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        file: Coefficients<'_>,
    ) -> Result<()> {
        let p = self.ready()?.program;
        p.reg(A2H, b"A2HEN")?;
        p.dir.validate(file).map_err(image)?;
        for block in file.blocks() {
            if block.map_err(image)?.id & 0xffff != A2H & 0xffff {
                return Err(BAD);
            }
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            p.dir.apply(io, h, file).await?;
            mailbox(io, h, 0x0300_0007, self.cfg.timeouts.mailbox).await
        }
        .await;
        self.finish(h, State::Ready, r)
    }
    /// Start with the host serial clock running and input muted. Pass
    /// every message observed during clock handoff to the event sink.
    /// Quiesce external effect triggers. Earlier notifications are
    /// delivered first and cannot satisfy the new handoff.
    pub async fn start_stream<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        stream: Stream,
        mut observe: impl FnMut(Event),
    ) -> Result<()> {
        let rt = self.ready()?;
        let fields = stream.fields()?;
        // linux: cs40l26_asp_start reinitializes i2s_cont. The shared
        // mailbox here has no transaction ID, so drain earlier events
        // before programming the new stream.
        if irq::protection(io, h).await? & irq::MAILBOX != 0 || self.pending {
            let mut pace = Paced::start(h, Wait::Asp, self.cfg.timeouts.asp);
            loop {
                if let Some(event) = self.event(io, h, rt).await? {
                    observe(event);
                }
                if !self.pending {
                    pace.ready(());
                    break;
                }
                pace.not_yet_unread().await?;
            }
            self.ready()?;
        }
        enter(h, &mut self.state, State::Starting);
        let r = self
            .stream_on(io, h, rt, stream, fields, &mut observe)
            .await;
        self.finish(h, State::Streaming, r)
    }
    async fn stream_on<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
        rt: Runtime<'_>,
        s: Stream,
        f: Fields,
        observe: &mut impl FnMut(Event),
    ) -> Result<()> {
        let p = rt.program;
        io.update(h, MONITOR_FILT, 1 << 16, f.dual).await?;
        io.update(h, ASP_DATA_CONTROL5, 0x3f, u32::from(s.word))
            .await?;
        io.update(h, ASP_CONTROL2, 0xff00_0744, f.format).await?;
        io.update(h, ASP_FRAME_CONTROL5, 0x3f3f, f.rx).await?;
        if let Some(level) = s.attenuation {
            Parameter::Attenuation.apply(io, h, p, level).await?;
        }
        self.set_gain(io, h, rt, self.gain, true).await?;
        let bound = self.cfg.timeouts.mailbox;
        mailbox(io, h, STOP, bound).await?;
        mailbox(io, h, 0x0300_0002, bound).await?;
        let mut pace = Paced::start(h, Wait::Asp, self.cfg.timeouts.asp);
        loop {
            if let Some(event) = self.event(io, h, rt).await? {
                observe(event);
                if event == Event::AspTriggered {
                    pace.ready(());
                    break;
                }
            }
            pace.not_yet_unread().await?;
        }
        switch(io, h, Some(f.clock)).await?;
        let src = if s.path == Path::Direct { 8 } else { 0x32 };
        for r in [DACPCM1_INPUT, ASPTX1_INPUT] {
            io.update(h, r, 0x7f, src).await?;
        }
        io.update(h, ASP_ENABLES1, 0x0003_0003, 0x0003_0003).await?;
        if self.part.ok_or(BAD_STATE)?.revision == Revision::B2 {
            let reg = p.reg(p.info.id, b"FLAGS")?;
            let f = live(io.read(h, reg).await?)?;
            self.forced_svc = if f & 1 == 0 { 5 & !f } else { 0 };
            if self.forced_svc != 0 {
                set(io, h, reg, f | self.forced_svc).await?;
            }
        }
        if let Path::AudioHaptics(audio) = s.path {
            Parameter::Level.apply(io, h, p, audio.level).await?;
            Parameter::Delay
                .apply(io, h, p, u32::from(audio.delay))
                .await?;
            set(io, h, p.reg(A2H, b"A2HEN")?, 1).await?;
            self.a2h = true;
        }
        Ok(())
    }
    /// Stop the PCM path and return to the low-frequency master clock.
    /// Leave the host clock enabled until this call returns.
    pub async fn stop_stream<T: Transport<Error = Error> + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        io: &mut T,
        h: &H,
    ) -> Result<()> {
        if self.state != State::Streaming {
            return Err(BAD_STATE);
        }
        let rt = self.active()?;
        let p = rt.program;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            if self.a2h {
                set(io, h, p.reg(A2H, b"A2HEN")?, 0).await?;
                self.a2h = false;
            }
            mailbox(io, h, 0x0300_0003, self.cfg.timeouts.mailbox).await?;
            if self.forced_svc != 0 {
                let reg = p.reg(p.info.id, b"FLAGS")?;
                let f = live(io.read(h, reg).await?)?;
                set(io, h, reg, f & !self.forced_svc).await?;
                self.forced_svc = 0;
            }
            io.update(h, ASP_ENABLES1, 0x0003_0003, 0).await?;
            io.update(h, ASPTX1_INPUT, 0x7f, 0x18).await?;
            switch(io, h, None).await?;
            // A lost live write leaves the level unknown. Restore
            // silence instead of replaying a potentially louder value.
            let gain = if self.gain_pending { 0 } else { self.gain };
            self.set_gain(io, h, rt, gain, false).await?;
            self.gain = gain;
            self.gain_pending = false;
            Ok(())
        }
        .await;
        self.finish(h, State::Ready, r)
    }
}
