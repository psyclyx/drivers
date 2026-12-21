//! DP PCM playback over a caller-selected cyclic [`dma::Channel`].
//! linux: `dp_audio/dp_dma.c` and `exynos_drm_dp.c` dp_audio_config.
use crate::{
    Audio, Controller, Fault, Format, Invalid, Result, State, Wait,
    aux::write_words,
    ctrl::{change, read, verify},
    irq::AUDIO_IRQS,
    regs as r,
    wire::symbol_hz,
};
use dma::{Channel, ChannelError, Cyclic, Direction, Peripheral};
use hw::{BusAddr, Hal, Mmio, Segment, Sleep, wait};

/// Stream parameters and bus mappings owned by the playback client.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Playback {
    /// PCM frame format.
    pub audio: Audio,
    /// Bus address of [`r::AUDIO_FIFO`] as seen from the DMA controller.
    pub fifo: BusAddr,
    /// At least two complete, equally sized periods.
    pub ring: Cyclic,
}
impl Playback {
    /// Validate complete frame and period alignment before any I/O.
    pub fn peripheral(self) -> Result<Peripheral> {
        let p = self.audio.fifo(self.fifo)?;
        if self.ring.periods().map_err(|_| Invalid::Buffer)? < 2
            || !self.ring.period.is_multiple_of(p.burst_bytes())
        {
            return Err(Invalid::Buffer.into());
        }
        p.validate(self.ring.buffer).map_err(|_| Invalid::Buffer)?;
        Ok(p)
    }
}
/// Live AUDIO_BUFFER and AUDIO_DMA_REQUEST_LATENCY_CONFIG telemetry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FifoStatus {
    /// Raw MASTER_AUDIO_BUFFER_LEVEL field.
    pub level: u8,
    /// The stream is asking for a DMA burst.
    pub request: bool,
    /// A DMA acknowledgment is asserted.
    pub acknowledge: bool,
}

impl FifoStatus {
    /// Decode a pair of readings. The two registers can change
    /// independently between samples.
    #[must_use]
    pub const fn decode(buffer: r::Buffer, latency: r::Latency) -> Self {
        Self {
            level: buffer.get(r::Buffer::LEVEL).to_le_bytes()[0],
            request: latency.is_set(r::Latency::REQUEST),
            acknowledge: latency.is_set(r::Latency::ACKNOWLEDGE),
        }
    }
}

/// Audio engine and memory ownership. Keep DMA mappings live in all
/// non-idle states. Retry shutdown after interruption.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AudioState {
    /// Generator stopped and memory released.
    Idle,
    /// Internal test signal without DMA.
    Tone,
    /// Starting the stream or waiting for DMA to start.
    Starting,
    /// Running over the mapped period ring.
    Running(Cyclic),
    /// Awaiting DMA stop.
    Stopping,
    /// DMA halted, local FIFO shutdown pending.
    Draining,
}

impl<M: Mmio> Controller<M> {
    /// Current playback ownership.
    pub const fn audio_state(&self) -> AudioState {
        self.audio
    }

    // linux: dp_hw_init_audio, dp_hw_set_audio_config, dp_hw_start_audio.
    fn enable_audio(&self, fmt: Audio, p: Peripheral, tone: bool) -> Result<()> {
        let m = &self.m;
        let link = self.trained.ok_or(Invalid::State)?.link;
        let [maud, naud] = fmt.rate.mn(link);
        let packet = fmt.packet()?;
        change(m, r::FUNCTION, |v| v.with(r::Function::AUDIO, 1))?;
        change(m, r::FUNCTION, |v| v.with(r::Function::AUDIO_FIFO, 1))?;
        change(m, r::MAIN, |v| v.without(r::Stream::AUDIO_MODE))?;
        m.write(r::MAUD_MASTER, fmt.rate.hz());
        m.write(r::NAUD_MASTER, symbol_hz(link) / 2);
        m.write(r::MAUD, maud);
        m.write(r::NAUD, naud);
        let pack = if fmt.format == Format::Packed16 { 2 } else { 0 };
        change(m, r::AUDIO_CONTROL, |v| {
            v.without(r::Audio::REQUEST)
                .with(r::Audio::BURST, u32::from(p.burst) - 1)
                .with(r::Audio::SIZE, u32::from(fmt.format.code()))
                .with(r::Audio::MAPPING, pack)
                .with(r::Audio::SAME, 1)
        })?;
        let n = u32::from(fmt.channels);
        change(m, r::AUDIO_BUFFER, |v| v.with(r::Buffer::COUNT, n - 1))?;
        let status = read(m, r::AUDIO_STATUS)?
            .with(r::Channel::ACCURACY, 3)
            .with(r::Channel::RATE, fmt.rate as u32)
            .with(r::Channel::NUMBER, n)
            .with(r::Channel::SOURCE, n);
        let word = fmt.format.status();
        m.write(r::AUDIO_STATUS, status);
        change(m, r::AUDIO_STATUS_WORD, |v| r::Word((v.0 & !15) | word))?;
        if tone {
            m.write(r::AUDIO_BIST_STATUS, status.0);
            m.write(r::AUDIO_BIST_STATUS.at(1, 4), word);
            change(m, r::AUDIO_BIST, |v| {
                v.with(r::Tone::AMPLITUDE, 15).with(r::Tone::ENABLE, 1)
            })?;
        }
        m.write(r::AUDIO_IRQ, r::AudioIrq(AUDIO_IRQS));
        m.write(r::AUDIO_MASK, AUDIO_IRQS);
        m.write(r::AUDIO_ENABLE, 1);
        m.write(r::AUDIO_TIMING, 1);
        write_words(m, r::AUDIO_PACKET, &packet);
        change(m, r::INFO_UPDATE, |v| v.with(r::Update::AUDIO, 1))?;
        change(m, r::INFO_SEND, |v| v.with(r::SendFrame::AUDIO, 1))?;
        verify(m, r::AUDIO_ENABLE, 1, 1)
    }
    fn request(&self, on: bool) -> Result<()> {
        change(&self.m, r::AUDIO_CONTROL, |v| {
            v.with(r::Audio::REQUEST, u32::from(on))
        })?;
        verify(&self.m, r::AUDIO_CONTROL, 1 << 30, u32::from(on) << 30)
    }
    async fn drain_audio(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        let m = &self.m;
        m.write(r::AUDIO_MASK, 0);
        if read(m, r::AUDIO_ENABLE)? & 1 != 0 {
            wait::delay(h, self.cfg.timeouts.audio).await;
            m.write(r::AUDIO_TIMING, 0);
            m.write(r::AUDIO_ENABLE, 0);
        }
        change(m, r::AUDIO_BIST, |v| v.without(r::Tone::ENABLE))?;
        change(m, r::FIFO, |v| v.with(r::Fifo::AUDIO_CLEAR, 1))?;
        change(m, r::INFO_SEND, |v| v.without(r::SendFrame::AUDIO))?;
        change(m, r::FUNCTION, |v| v.without(r::Function::AUDIO_FIFO))?;
        change(m, r::FUNCTION, |v| v.without(r::Function::AUDIO))?;
        verify(m, r::FUNCTION, 6, 0)?;
        self.audio = AudioState::Idle;
        Ok(())
    }
    /// Start the built-in test tone without a DMA channel.
    pub fn start_tone(&mut self, fmt: Audio) -> Result<()> {
        if self.state != State::Running || self.audio != AudioState::Idle {
            return Err(Invalid::State.into());
        }
        let p = fmt.fifo(BusAddr(0))?;
        self.audio = AudioState::Tone;
        self.enable_audio(fmt, p, true)
    }
    /// Stop the test tone after an attempted or successful start.
    pub async fn stop_tone(&mut self, h: &(impl Sleep + ?Sized)) -> Result<()> {
        if self.audio != AudioState::Tone {
            return Err(Invalid::State.into());
        }
        self.drain_audio(h).await
    }
    /// Configure LINK, start an idle cyclic channel and enable its DMA
    /// requests. Supply the same channel through teardown, including
    /// after cancellation. The caller synchronizes and publishes payloads.
    pub async fn start_audio(
        &mut self,
        h: &(impl Hal + ?Sized),
        channel: &mut impl Channel,
        play: Playback,
    ) -> Result<()> {
        if self.state != State::Running || self.audio != AudioState::Idle {
            return Err(Invalid::State.into());
        }
        let p = play.peripheral()?;
        self.audio = AudioState::Starting;
        let r = async {
            self.enable_audio(play.audio, p, false)?;
            channel
                .start_cyclic(h, Direction::ToDevice, p, play.ring)
                .await
                .map_err(|e| Fault::Dma(e.kind()))?;
            self.request(true)
        }
        .await;
        if r.is_ok() {
            self.audio = AudioState::Running(play.ring);
        } else {
            // linux: dma_trigger STOP. Never leave a partially started
            // DMA channel unattended after a link configuration error.
            let cleanup = self.stop_audio(h, channel).await;
            hw::ignore(h, Wait::Release, cleanup);
        }
        r
    }
    /// Disable requests before stopping DMA. A failed LINK access never
    /// suppresses the DMA halt. Keep retrying on the same channel until
    /// idle or use external DMA isolation on removal.
    pub async fn stop_audio(
        &mut self,
        h: &(impl Hal + ?Sized),
        channel: &mut impl Channel,
    ) -> Result<()> {
        match self.audio {
            AudioState::Idle => return Ok(()),
            AudioState::Tone => return Err(Invalid::State.into()),
            AudioState::Draining => {}
            AudioState::Starting | AudioState::Stopping | AudioState::Running(_) => {
                self.audio = AudioState::Stopping;
                let request = self.request(false);
                channel.stop(h).await.map_err(|e| Fault::Dma(e.kind()))?;
                request?;
                self.audio = AudioState::Draining;
            }
        }
        self.drain_audio(h).await
    }
    /// Sample the live FIFO level and DMA handshake. Neither read
    /// acknowledges interrupts. Use DMA completion interrupts to
    /// decide when a period is safe to refill.
    pub fn audio_fifo(&self) -> Result<FifoStatus> {
        if !matches!(self.audio, AudioState::Running(_)) {
            return Err(Invalid::State.into());
        }
        Ok(FifoStatus::decode(
            read(&self.m, r::AUDIO_BUFFER)?,
            read(&self.m, r::AUDIO_LATENCY)?,
        ))
    }
    /// Last complete period, after a DMA completion interrupt. Refill it
    /// before the ring wraps. Polling a cursor alone cannot detect laps.
    pub fn completed(&self, channel: &impl Channel) -> Result<Segment> {
        let AudioState::Running(ring) = self.audio else {
            return Err(Invalid::State.into());
        };
        let pos = channel.position().map_err(|e| Fault::Dma(e.kind()))?;
        ring.completed(pos).map_err(|_| Invalid::Buffer.into())
    }
    /// PCM frame position in the period ring.
    pub fn position(&self, channel: &impl Channel) -> Result<u32> {
        let AudioState::Running(ring) = self.audio else {
            return Err(Invalid::State.into());
        };
        let pos = channel.position().map_err(|e| Fault::Dma(e.kind()))?;
        let offset = ring.offset(pos).map_err(|_| Invalid::Buffer)?;
        let entries = read(&self.m, r::AUDIO_CONTROL)?.get(r::Audio::BURST) + 1;
        Ok(offset / (entries * 4))
    }
}
