//! Ring playback and hardware decode offload.
//! linux: aoc_alsa_hw.c, aoc_alsa_pcm.c and aoc_alsa_compr.c.
use crate::{
    Client, Data, Direction, Error, Fault, Invalid, Result, Service, State, Unsupported,
    command::output as o,
    error::{STATE, transport},
    mapped::{Counters, Mapped},
    wire::{Codec, Decoder, Entrypoint, Mode},
};
use hw::{Diag, Sleep, lifecycle::enter};
use ipc::{Packet, Stream};

/// One output service and its command identifiers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlaybackConfig {
    /// Entrypoint format, source and buffer timing.
    pub entry: Entrypoint,
    /// Use the compressed playback API in offload mode.
    pub decoder: Option<Decoder>,
    /// Music injection ring, required only in in-call mode.
    pub incall_ring: Option<u8>,
}

impl PlaybackConfig {
    /// PCM or ring-backed haptics playback.
    pub const fn pcm(entry: Entrypoint) -> Self {
        Self {
            entry,
            decoder: None,
            incall_ring: None,
        }
    }
    const fn frame(self) -> u16 {
        if self.decoder.is_some() {
            1
        } else {
            self.entry.format.frame_bytes()
        }
    }
    fn validate(self) -> Result<()> {
        let e = self.entry;
        match e.mode {
            Mode::Playback
            | Mode::Haptics
            | Mode::Offload
            | Mode::InCall
            | Mode::Voip
            | Mode::HiFi => {}
            _ => return Err(Error::Unsupported(Unsupported::Mode)),
        }
        if self.incall_ring.is_some() != (e.mode == Mode::InCall)
            || self.incall_ring.is_some_and(|n| n >= 3)
        {
            return Err(Error::Invalid(Invalid::Port));
        }
        if let Some(d) = self.decoder {
            if e.mode != Mode::Offload {
                return Err(Error::Invalid(Invalid::Decoder));
            }
            d.encode(e.format)?;
        } else {
            e.format.metadata(false)?;
        }
        if !e.buffer.valid(self.frame()) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        Ok(())
    }
}

/// Output session. Reserve the decoder exclusively while offloading.
/// The client, control queue and stream ring may be released between calls.
pub struct Playback {
    owner: crate::ctrl::Owner,
    cfg: PlaybackConfig,
    state: State,
    sinks: u8,
    source: bool,
    gapless: bool,
    rewind: bool,
    mapped: bool,
}
impl Playback {
    /// Validate without side effects.
    pub fn new(cfg: PlaybackConfig) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            cfg,
            state: State::Attached,
            owner: crate::ctrl::Owner::EMPTY,
            sinks: 0,
            source: false,
            gapless: false,
            rewind: false,
            mapped: false,
        })
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Sink bitmask, including unconfirmed bindings after a failure.
    pub const fn sinks(&self) -> u8 {
        self.sinks
    }
    /// Host accounting for this stream. Use a new or reset instance
    /// after a ring reset.
    pub fn data(&self, capacity: usize) -> Result<Data> {
        if self.mapped {
            return Err(STATE);
        }
        Data::new(
            Direction::Playback,
            self.cfg.entry.buffer,
            self.cfg.frame(),
            capacity,
        )
        .map(|d| d.for_owner(self.owner))
    }
    /// Bind one cyclic output after prepare, before the initial fill.
    /// Any outstanding data must already belong to this stream. For PCM
    /// offload, [Self::start] sets the mapped decoder option.
    pub fn mapped(&mut self, io: &(impl ipc::Cyclic + ?Sized)) -> Result<Mapped> {
        if self.state != State::Prepared || self.mapped || self.rewind {
            return Err(STATE);
        }
        let tracker = Mapped::new(
            self.owner.mapped(io)?,
            Direction::Playback,
            self.cfg.entry.buffer,
            self.cfg.frame(),
            self.cfg.decoder.is_some(),
        )?;
        self.mapped = true;
        Ok(tracker)
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), r: Result<()>, ok: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { ok } else { State::Failed },
        );
        r
    }
    fn configured(&self) -> Result<()> {
        match self.state {
            State::Prepared | State::Running | State::Paused => Ok(()),
            _ => Err(STATE),
        }
    }
    fn decoder(&self) -> Result<Decoder> {
        self.configured()?;
        self.cfg
            .decoder
            .ok_or(Error::Unsupported(Unsupported::Operation))
    }
    /// Program the output service after the host resets its write pointer.
    /// For compressed playback firmware flushes its decoder ring here.
    /// Decoder setup happens at start, after the initial prefill.
    pub async fn prepare<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if !matches!(
            self.state,
            State::Attached | State::Prepared | State::Stopped
        ) {
            return Err(STATE);
        }
        self.owner = c.owner();
        enter(h, &mut self.state, State::Starting);
        let e = self.cfg.entry;
        self.mapped = false;
        let r = async {
            if self.cfg.decoder.is_some() {
                c.simple(h, o::DECODE_FLUSH_RB).await?;
                self.rewind = false;
                return Ok(());
            }
            if matches!(e.mode, Mode::Playback | Mode::Haptics | Mode::Offload) {
                c.set(h, o::EP_SETUP, &e.descriptor()?).await?;
            }
            c.set(h, o::EP_SETUP2, &e.timing()).await
        }
        .await;
        self.finish(h, r, State::Prepared)
    }
    /// Associate a routing sink with the source or remove that association.
    pub async fn bind<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        sink: u8,
        on: bool,
    ) -> Result<()> {
        self.configured()?;
        c.owns(self.owner, Service::Output)?;
        let bit = crate::mixer::sink_bit(sink)?;
        if (self.sinks & bit != 0) == on {
            return Ok(());
        }
        let last = self.state;
        enter(h, &mut self.state, State::Starting);
        // Record intent before the send so close can clean up after a
        // dropped future, a lost reply or a transport failure.
        self.sinks |= bit;
        let r = c.route(h, self.cfg.entry.channel, sink, on).await;
        if r.is_ok() && !on {
            self.sinks &= !bit;
        }
        self.finish(h, r, last)
    }
    /// Program the source contribution in the sink mixer, in firmware
    /// units. Haptic PCM bypasses the volume mixer.
    pub async fn volume<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, P>,
        h: &H,
        sink: u8,
        value: u32,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        self.configured()?;
        if self.cfg.entry.mode == Mode::Haptics {
            return Err(Error::Unsupported(Unsupported::Operation));
        }
        c.volume(h, self.cfg.entry.channel, sink, value).await
    }
    async fn trigger<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        on: bool,
    ) -> Result<()> {
        // The remote may have applied an unacknowledged request.
        self.source = true;
        let e = self.cfg.entry;
        match e.mode {
            Mode::HiFi => {
                c.simple(h, crate::mixer::Gate::UsbPlayback.command(on))
                    .await?;
            }
            Mode::InCall => {
                c.incall_music(h, self.cfg.incall_ring.ok_or(STATE)?, on)
                    .await?;
            }
            Mode::Voip => {} // The shared telephony session owns the source.
            _ => c.set(h, o::SOURCE, &[e.channel, u8::from(on)]).await?,
        }
        self.source = on;
        Ok(())
    }
    /// Start prepared playback or resume a paused decoder.
    /// For VoIP the host controls the shared call separately.
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        let resume = self.state == State::Paused;
        if !resume && (self.state != State::Prepared || self.rewind) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            if let Some(mut d) = self.cfg.decoder.filter(|_| !resume) {
                // linux: PCM_OPTION_INDEX_BITFIELD_1 in aoc_alsa_compr.c.
                if self.mapped && d.codec == Codec::Pcm {
                    d.options[2] = 1;
                }
                self.gapless = d.gapless;
                let cmd = if d.gapless {
                    o::DECODER_CFG_GAPLESS
                } else {
                    o::DECODER_CFG
                };
                c.set(h, cmd, &d.encode(self.cfg.entry.format)?).await?;
            }
            self.trigger(c, h, true).await
        }
        .await;
        self.finish(h, r, State::Running)
    }
    /// Pause the decoder after ramping down its current gain.
    pub async fn pause<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        self.decoder()?;
        c.owns(self.owner, Service::Output)?;
        if self.state != State::Running {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Starting);
        let r = async {
            c.simple(h, o::DEC_RESET_CURRENT_GAIN).await?;
            hw::wait::delay(h, c.timeouts().reset_gain).await;
            self.trigger(c, h, false).await
        }
        .await;
        self.finish(h, r, State::Paused)
    }
    async fn quiesce<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        if self.source {
            self.trigger(c, h, false).await?;
        }
        if self.gapless {
            c.simple(h, o::DECODER_GAPLESS_DEINIT).await?;
            self.gapless = false;
        }
        self.rewind = self.cfg.decoder.is_some();
        Ok(())
    }
    /// Stop the source. Keep sink bindings. Compressed streams require
    /// another write-pointer reset and prepare before restarting.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if !matches!(self.state, State::Running | State::Paused) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.quiesce(c, h).await;
        self.finish(h, r, State::Prepared)
    }
    /// Stop and unbind all owned paths. Safe to retry after a partial
    /// transition while the firmware session is still live.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            self.quiesce(c, h).await?;
            while self.sinks != 0 {
                let sink = self.sinks.trailing_zeros() as u8;
                c.route(h, self.cfg.entry.channel, sink, false).await?;
                self.sinks &= !(1 << sink);
            }
            Ok(())
        }
        .await;
        self.finish(h, r, State::Stopped)
    }
    /// Supply encoder delay and padding in frames before writing a track.
    pub async fn metadata<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, P>,
        h: &H,
        delay: u32,
        padding: u32,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if !self.decoder()?.gapless || self.rewind {
            return Err(STATE);
        }
        if delay == u32::MAX || padding == u32::MAX {
            return Err(Error::Invalid(Invalid::Decoder));
        }
        let mut body = [0; 8];
        body[..4].copy_from_slice(&delay.to_le_bytes());
        body[4..].copy_from_slice(&padding.to_le_bytes());
        c.set(h, o::DECODER_GAPLESS_METADATA, &body).await
    }
    /// Notify firmware of an intermediate track boundary. Full drains
    /// need only wait for the EOF service after the final write.
    pub async fn partial_drain<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if !self.gapless || self.state != State::Running {
            return Err(STATE);
        }
        c.simple(h, o::DECODER_GAPLESS_PARTIAL_DRAIN).await
    }
    /// Consume pending `decoder_eof` bytes. Like Linux, treat any data
    /// as EOF. Drain stale bytes before starting a new track.
    pub fn eof<S: Stream + ?Sized>(&self, io: &mut S, scratch: &mut [u8]) -> Result<bool> {
        self.decoder()?;
        if !self.owner.binding().accepts(io.generation()) {
            return Err(Error::Gone);
        }
        let o = io.occupancy().map_err(transport)?;
        if o.lost != 0 {
            return Err(Error::Device(Fault::Overrun(o.lost)));
        }
        if o.readable == 0 {
            return Ok(false);
        }
        let dst = scratch
            .get_mut(..o.readable)
            .ok_or(Error::Invalid(Invalid::Workspace))?;
        let mut off = 0;
        while off < dst.len() {
            let n = io.try_read(&mut dst[off..]).map_err(transport)?;
            if n > dst.len() - off {
                return Err(Error::Device(Fault::Counter));
            }
            if n == 0 {
                break;
            }
            off += n;
        }
        Ok(off != 0)
    }
    /// Sample the decoder and rendered entrypoint counters in order.
    /// Each reading is a separate command. Use [Counters::since] with
    /// an earlier sample from the same session to obtain frame deltas.
    pub async fn counters<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<Counters> {
        let decoded = self.frames(c, h).await?;
        let samples = self.samples(c, h, true).await?;
        Ok(Counters {
            source: self.cfg.entry.channel,
            rate_hz: self.cfg.entry.format.rate_hz,
            decoded,
            samples,
        })
    }
    /// Total decoded frames from firmware.
    pub async fn frames<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<u64> {
        c.owns(self.owner, Service::Output)?;
        self.decoder()?;
        Ok(u64::from_le_bytes(
            c.query(h, o::GET_DECODER_TOT_FRAMES, [0; 8]).await?,
        ))
    }
    /// Current or cumulative firmware sample count for this source.
    pub async fn samples<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        c: &mut Client<'_, P>,
        h: &H,
        total: bool,
    ) -> Result<u64> {
        c.owns(self.owner, Service::Output)?;
        self.configured()?;
        let cmd = if total {
            o::GET_EP_TOT_SAMPLES
        } else {
            o::GET_EP_CUR_SAMPLES
        };
        let mut body = [0; 9];
        body[0] = self.cfg.entry.channel;
        let reply = c.query(h, cmd, body).await?;
        if reply[0] != body[0] {
            return Err(Error::Device(Fault::Identity));
        }
        Ok(u64::from_le_bytes(
            reply[1..].try_into().map_err(|_| crate::error::LENGTH)?,
        ))
    }
}
