//! Shared recording processor and secondary taps.
//! linux: aoc_alsa_hw.c aoc_audio_capture_set_params,
//! aoc_audio_capture_trigger and ap_record_stop.
use crate::{
    Buffer, Client, Data, Direction, Error, Invalid, Result, Service, State, Unsupported,
    command::input as i,
    error::STATE,
    wire::{CaptureParams, Input, Process},
};
use hw::{Diag, Sleep, lifecycle::enter};
use ipc::Packet;

/// Geometry and source for a shared recording processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CaptureConfig {
    /// Format, microphone order and DSP period.
    pub params: CaptureParams,
    /// Firmware capture channel.
    pub channel: u8,
    /// Main PCM ring timing.
    pub buffer: Buffer,
    /// Input processor source.
    pub source: Input,
    /// Use the independent ultrasonic capture service.
    pub ultrasonic: bool,
}

/// Recording tap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Path {
    /// Processed AP data or ultrasonic samples.
    Normal = 1,
    /// Low-latency raw capture.
    Raw = 2,
    /// Memory-mapped capture.
    Mmap = 4,
}

/// One instance per AP or ultrasonic capture processor. Keep a separate
/// [`Data`] and IPC ring for each tap. Reserve the spatial module for
/// this session if requesting spatial processing.
pub struct Capture {
    owner: crate::ctrl::Owner,
    cfg: CaptureConfig,
    state: State,
    input: bool,
    spatial: bool,
    injecting: bool,
    taps: u8,
}
impl Capture {
    /// Validate without opening the source.
    pub fn new(cfg: CaptureConfig) -> Result<Self> {
        cfg.params.encode()?;
        if !cfg.buffer.valid(cfg.params.format.frame_bytes()) {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        if cfg.source == Input::Mic && cfg.params.pdm.encode()?.0 == 0 {
            return Err(Error::Invalid(Invalid::Microphones));
        }
        if cfg.ultrasonic && (cfg.source != Input::Mic || cfg.params.process != Process::Raw) {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        Ok(Self {
            cfg,
            state: State::Attached,
            owner: crate::ctrl::Owner::EMPTY,
            input: false,
            spatial: false,
            injecting: false,
            taps: 0,
        })
    }
    /// Current stage.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Enabled taps, including unconfirmed requests after a failure.
    pub const fn active(&self, path: Path) -> bool {
        self.taps & (path as u8) != 0
    }
    fn check_tap(&self, path: Path, channels: u8) -> Result<()> {
        if path != Path::Normal && self.cfg.ultrasonic {
            return Err(Error::Unsupported(Unsupported::Operation));
        }
        let valid = match path {
            Path::Normal => channels == self.cfg.params.format.channels,
            Path::Raw | Path::Mmap => (1..=2).contains(&channels),
        };
        if !valid {
            return Err(Error::Invalid(Invalid::Format));
        }
        Ok(())
    }
    /// Host accounting for the main ring.
    pub fn data(&self, capacity: usize) -> Result<Data> {
        self.tap_data(
            Path::Normal,
            self.cfg.params.format.channels,
            self.cfg.buffer,
            capacity,
        )
        .map(|d| d.for_owner(self.owner))
    }
    /// Host accounting for a tap with its own buffer and channel count.
    pub fn tap_data(
        &self,
        path: Path,
        channels: u8,
        buffer: Buffer,
        capacity: usize,
    ) -> Result<Data> {
        Data::new(
            Direction::Capture,
            buffer,
            self.tap_frame(path, channels)?,
            capacity,
        )
    }
    fn tap_frame(&self, path: Path, channels: u8) -> Result<u16> {
        self.check_tap(path, channels)?;
        let mut fmt = self.cfg.params.format;
        fmt.channels = channels;
        Ok(fmt.frame_bytes())
    }
    /// Bind a cleared mapped ring before enabling the tap. Flush any
    /// previous consumer data first so the physical origin is known.
    pub fn mapped(
        &self,
        path: Path,
        channels: u8,
        buffer: Buffer,
        io: &(impl ipc::Cyclic + ?Sized),
    ) -> Result<crate::Mapped> {
        if !matches!(self.state, State::Prepared | State::Running) || self.active(path) {
            return Err(STATE);
        }
        let frame = self.tap_frame(path, channels)?;
        crate::Mapped::new(
            self.owner.mapped(io)?,
            Direction::Capture,
            buffer,
            frame,
            false,
        )
    }
    fn finish(&mut self, h: &(impl Diag + ?Sized), r: Result<()>, ok: State) -> Result<()> {
        enter(
            h,
            &mut self.state,
            if r.is_ok() { ok } else { State::Failed },
        );
        r
    }
    /// Program AP format, buffer timing and routing. Then flush stale
    /// input on each ring before enabling its tap.
    pub async fn prepare<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(STATE);
        }
        self.owner = c.owner();
        enter(h, &mut self.state, State::Starting);
        let cfg = self.cfg;
        let r = async {
            let (params, timing) = if cfg.ultrasonic {
                (i::ULTRASONIC_AP_SET_PARAMS, i::ULTRASONIC_AP_SET_PARAMS2)
            } else {
                (i::MIC_RECORD_AP_SET_PARAMS, i::MIC_RECORD_AP_SET_PARAMS2)
            };
            if cfg.params.process == Process::Spatial {
                self.spatial = true;
                c.simple(h, i::SPATIAL_START).await?;
            }
            c.set(h, params, &cfg.params.encode()?).await?;
            c.set(h, timing, &cfg.buffer.encode(cfg.channel)).await?;
            if cfg.ultrasonic {
                self.input = true;
                c.simple(h, i::ULTRASONIC_CAPTURE_START).await
            } else {
                if cfg.source == Input::Mic {
                    c.mic_mask(h, cfg.params.pdm, false).await?;
                }
                self.input = true;
                c.set(h, i::AP_INPUT_START, &[cfg.source as u8]).await
            }
        }
        .await;
        self.finish(h, r, State::Prepared)
    }
    /// Enable one output tap with the main stream's channel count.
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        path: Path,
    ) -> Result<()> {
        self.start_channels(c, h, path, self.cfg.params.format.channels)
            .await
    }
    /// Enable a tap. The secondary taps accept one or two channels.
    pub async fn start_channels<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        path: Path,
        channels: u8,
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        if !matches!(self.state, State::Prepared | State::Running) || self.active(path) {
            return Err(STATE);
        }
        self.check_tap(path, channels)?;
        enter(h, &mut self.state, State::Starting);
        self.taps |= path as u8;
        let r = async {
            match path {
                Path::Normal if self.cfg.ultrasonic => c.simple(h, i::ULTRASONIC_AP_START).await,
                Path::Normal => {
                    c.set_mic_process(h, self.cfg.params.process).await?;
                    c.simple(h, i::MIC_RECORD_AP_START_DATA).await
                }
                Path::Raw => c.set(h, i::RAW_ENABLE_2, &[channels]).await,
                Path::Mmap => c.set(h, i::MMAP_ENABLE_2, &[channels]).await,
            }
        }
        .await;
        self.finish(h, r, State::Running)
    }
    /// Feed an active recording path instead of live PDM slots.
    /// Supply samples over a dedicated playback ring, using the same
    /// rate and format with one channel for every active PDM slot.
    /// Pass None to restore live capture.
    /// linux: aoc_audio_capture_inject_params_check.
    pub async fn injection<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        format: Option<crate::Format>,
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        if self.state != State::Running || self.injecting == format.is_some() {
            return Err(STATE);
        }
        if let Some(fmt) = format {
            if self.cfg.ultrasonic || self.cfg.source != Input::Mic {
                return Err(Error::Unsupported(Unsupported::Operation));
            }
            let mut expected = self.cfg.params.format;
            expected.channels = self.cfg.params.pdm.encode()?.0.count_ones() as u8;
            if fmt != expected {
                return Err(Error::Invalid(Invalid::Format));
            }
        }
        enter(h, &mut self.state, State::Starting);
        self.injecting = true;
        let cmd = if format.is_some() {
            i::CAPTURE_INJECTION_START
        } else {
            i::CAPTURE_INJECTION_STOP
        };
        let r = c.simple(h, cmd).await;
        if r.is_ok() {
            self.injecting = format.is_some();
        }
        self.finish(h, r, State::Running)
    }
    async fn disable<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        path: Path,
    ) -> Result<()> {
        if self.injecting && self.taps == path as u8 {
            c.simple(h, i::CAPTURE_INJECTION_STOP).await?;
            self.injecting = false;
        }
        match path {
            // START_DATA has no independent stop command. AP_INPUT_STOP
            // would also tear down any raw or memory-mapped streams.
            Path::Normal => {}
            Path::Raw => c.simple(h, i::MIC_RAW_DISABLE).await?,
            Path::Mmap => c.simple(h, i::MIC_MMAP_DISABLE).await?,
        }
        self.taps &= !(path as u8);
        Ok(())
    }
    /// Stop a secondary tap, or release the main tap locally. The main
    /// ring may still receive data until [`Self::close`]. Flush it before
    /// restarting. Close promptly to power down the microphone.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        path: Path,
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        if self.state != State::Running || !self.active(path) {
            return Err(STATE);
        }
        enter(h, &mut self.state, State::Starting);
        let r = self.disable(c, h, path).await;
        self.finish(
            h,
            r,
            if self.taps == 0 {
                State::Prepared
            } else {
                State::Running
            },
        )
    }
    /// Disable all taps, stop the shared source and unload spatial
    /// processing. Retry after a partial transition on a live service.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        enter(h, &mut self.state, State::Starting);
        let r = async {
            for path in [Path::Mmap, Path::Raw, Path::Normal] {
                if self.active(path) {
                    self.disable(c, h, path).await?;
                }
            }
            if self.input {
                c.simple(
                    h,
                    if self.cfg.ultrasonic {
                        i::ULTRASONIC_CAPTURE_STOP
                    } else {
                        i::AP_INPUT_STOP
                    },
                )
                .await?;
                self.input = false;
            }
            if self.spatial {
                c.simple(h, i::SPATIAL_STOP).await?;
                self.spatial = false;
            }
            Ok(())
        }
        .await;
        self.finish(h, r, State::Stopped)
    }
}
