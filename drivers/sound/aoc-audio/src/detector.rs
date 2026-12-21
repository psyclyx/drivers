//! On-device detection lifecycle and hotword preprocessing controls.
//! linux: aoc-interface-zuma.h CMD_AUDIO_INPUT_HOTWORD_*,
//! AMBIENT_MUSIC_*, AMBIENT_MUSIC_BREAK_* and MEDIA_COMMANDS_*.
use crate::{
    Client, Command, Error, Fault, Format, Invalid, Result, Sample, Service, command::input as i,
    error::STATE,
};
use hw::{Diag, Sleep, lifecycle::enter};
use ipc::Packet;

/// Independent input detector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Engine {
    /// Keyword recognition.
    Hotword,
    /// Ambient music recognition.
    Music,
    /// Break in ambient music.
    MusicBreak,
    /// Media command recognition.
    Media,
}

impl Engine {
    /// Decode the source of a DETECTED command on the input service.
    pub const fn detected(id: u16) -> Option<Self> {
        if id == i::HOTWORD_DETECTED.id {
            return Some(Self::Hotword);
        }
        if id == i::AMBIENT_MUSIC_DETECTED.id {
            return Some(Self::Music);
        }
        if id == i::AMBIENT_MUSIC_BREAK_DETECTED.id {
            return Some(Self::MusicBreak);
        }
        if id == i::MEDIA_COMMANDS_DETECTED.id {
            return Some(Self::Media);
        }
        None
    }
    const fn commands(self) -> [Command; 6] {
        match self {
            Self::Hotword => [
                i::HOTWORD_WRITE_MODEL,
                i::HOTWORD_LOAD_MODEL,
                i::HOTWORD_START,
                i::HOTWORD_STOP,
                i::HOTWORD_UNLOAD_MODEL,
                i::HOTWORD_DETECTED,
            ],
            Self::Music => [
                i::AMBIENT_MUSIC_WRITE_MODEL,
                i::AMBIENT_MUSIC_LOAD_MODEL,
                i::AMBIENT_MUSIC_START,
                i::AMBIENT_MUSIC_STOP,
                i::AMBIENT_MUSIC_UNLOAD_MODEL,
                i::AMBIENT_MUSIC_DETECTED,
            ],
            Self::MusicBreak => [
                i::AMBIENT_MUSIC_BREAK_WRITE_MODEL,
                i::AMBIENT_MUSIC_BREAK_LOAD_MODEL,
                i::AMBIENT_MUSIC_BREAK_START,
                i::AMBIENT_MUSIC_BREAK_STOP,
                i::AMBIENT_MUSIC_BREAK_UNLOAD_MODEL,
                i::AMBIENT_MUSIC_BREAK_DETECTED,
            ],
            Self::Media => [
                i::MEDIA_COMMANDS_WRITE_MODEL,
                i::MEDIA_COMMANDS_LOAD_MODEL,
                i::MEDIA_COMMANDS_START,
                i::MEDIA_COMMANDS_STOP,
                i::MEDIA_COMMANDS_UNLOAD_MODEL,
                i::MEDIA_COMMANDS_DETECTED,
            ],
        }
    }
    /// Identifier of the detector's asynchronous 32-byte event.
    pub const fn event(self) -> Command {
        self.commands()[5]
    }
}

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Phase {
    /// No model loaded by this client.
    Empty,
    /// Staging offsets acknowledged.
    Writing,
    /// Model loaded and stopped.
    Loaded,
    /// Detector active.
    Running,
    /// Control change in flight.
    Pending,
    /// Delivery uncertain, reconcile with firmware before reuse.
    Failed,
}
hw::staged! {
    Phase {
        Empty => Attached,
        Writing => Handoff,
        Loaded => Configured,
        Running => Running,
        Pending => Handoff,
        Failed => Failed,
    }
}

#[derive(Clone, Copy)]
#[repr(u8)]
enum Action {
    Write,
    Load,
    Start,
    Stop,
    Unload,
}
impl Action {
    const fn next(self, before: Phase, owned: bool) -> Option<Phase> {
        use Phase::{Empty, Loaded, Running, Writing};
        match (self, before) {
            (Self::Write, Empty | Writing) if owned => Some(Writing),
            (Self::Load, Empty | Writing) if owned => Some(Loaded),
            (Self::Start, Loaded) => Some(Running),
            (Self::Stop, Running) => Some(Loaded),
            (Self::Unload, Writing | Loaded) if owned => Some(Empty),
            _ => None,
        }
    }
}

/// Keep one controller per engine. Retain any staging mappings through
/// unload. After interruption or a lost reply, reconcile with firmware
/// before constructing another controller for this engine.
pub struct Detector {
    owner: crate::ctrl::Owner,
    engine: Engine,
    phase: Phase,
    owned: bool,
}
impl Detector {
    /// Claim an idle detector whose model lifecycle the host controls.
    pub const fn new(engine: Engine) -> Self {
        Self {
            engine,
            phase: Phase::Empty,
            owner: crate::ctrl::Owner::EMPTY,
            owned: true,
        }
    }
    /// Borrow an already loaded model. Closing stops detection and
    /// leaves the pre-existing model installed.
    pub const fn resident(engine: Engine) -> Self {
        Self {
            engine,
            phase: Phase::Loaded,
            owner: crate::ctrl::Owner::EMPTY,
            owned: false,
        }
    }
    /// Associated detector.
    pub const fn engine(&self) -> Engine {
        self.engine
    }
    /// Last acknowledged phase, or a pending or uncertain transition.
    pub const fn phase(&self) -> Phase {
        self.phase
    }
    async fn change<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        op: Action,
        payload: &[u8],
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        let old = self.phase;
        let next = op.next(old, self.owned).ok_or(STATE)?;
        self.owner = c.owner();
        let cmd = self.engine.commands()[op as usize];
        enter(h, &mut self.phase, Phase::Pending);
        let result = c.set(h, cmd, payload).await;
        let phase = match result {
            Ok(()) => next,
            Err(
                Error::Invalid(_)
                | Error::Timeout {
                    waiting_for: crate::Wait::Send,
                    ..
                }
                | Error::Device(Fault::Status(_) | Fault::Short(_)),
            ) => old,
            _ => Phase::Failed,
        };
        enter(h, &mut self.phase, phase);
        result
    }
    /// Submit the firmware-defined WRITE_MODEL offset. The caller stages
    /// and authorizes the corresponding bytes via its model transport.
    pub async fn write<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        offset: u32,
    ) -> Result<()> {
        self.change(c, h, Action::Write, &offset.to_le_bytes())
            .await
    }
    /// Load the staged or firmware-provided model.
    pub async fn load<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        self.change(c, h, Action::Load, &[]).await
    }
    /// Start detection. Drain events with [`Client::event`].
    pub async fn start<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        self.change(c, h, Action::Start, &[]).await
    }
    /// Stop detection. Events already in the queue can still arrive.
    pub async fn stop<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        self.change(c, h, Action::Stop, &[]).await
    }
    /// Release this controller's model or staging offsets.
    pub async fn unload<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        self.change(c, h, Action::Unload, &[]).await
    }
    /// Stop this detector and release only the model owned by it.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Input)?;
        if self.phase == Phase::Running {
            self.stop(c, h).await?;
        }
        match self.phase {
            Phase::Loaded | Phase::Writing if self.owned => self.unload(c, h).await,
            Phase::Loaded | Phase::Empty => Ok(()),
            _ => Err(STATE),
        }
    }
}

/// Input processing controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Switch {
    /// Acoustic echo cancellation.
    Aec,
    /// Neural acoustic echo cancellation.
    NeuralAec,
    /// Swap the primary microphone.
    Swap,
    /// Forward samples to the host hotword tap.
    Tap,
}

impl Switch {
    const fn command(self, on: bool) -> Command {
        let pair = match self {
            Self::Aec => [i::HOTWORD_DISABLE_AEC, i::HOTWORD_ENABLE_AEC],
            Self::NeuralAec => [i::HOTWORD_DISABLE_NEURAL_AEC, i::HOTWORD_ENABLE_NEURAL_AEC],
            Self::Swap => [
                i::HOTWORD_DISABLE_PRIMARY_MIC_SWAP,
                i::HOTWORD_ENABLE_PRIMARY_MIC_SWAP,
            ],
            Self::Tap => [
                i::HOTWORD_DISABLE_HOTWORD_TAP,
                i::HOTWORD_ENABLE_HOTWORD_TAP,
            ],
        };
        pair[on as usize]
    }
}
/// Hotword gains, in centibels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gain {
    /// Before erasing.
    EraserPre,
    /// After erasing.
    EraserPost,
    /// Non-eraser path.
    Bypass,
    /// After cleaning.
    CleanerPost,
}

impl Gain {
    const fn commands(self) -> [Command; 2] {
        match self {
            Self::EraserPre => [
                i::HOTWORD_GET_ERASER_PRE_GAIN,
                i::HOTWORD_SET_ERASER_PRE_GAIN,
            ],
            Self::EraserPost => [
                i::HOTWORD_GET_ERASER_POST_GAIN,
                i::HOTWORD_SET_ERASER_POST_GAIN,
            ],
            Self::Bypass => [
                i::HOTWORD_GET_NON_ERASER_GAIN,
                i::HOTWORD_SET_NON_ERASER_GAIN,
            ],
            Self::CleanerPost => [
                i::HOTWORD_GET_CLEANER_POST_GAIN,
                i::HOTWORD_SET_CLEANER_POST_GAIN,
            ],
        }
    }
}
/// Firmware hotword source geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Source {
    /// Native sample rate.
    pub input_hz: u32,
    /// Tap format.
    pub output: Format,
    /// Active PDM inputs.
    pub pdm_mask: u8,
    /// Firmware input path selector.
    pub path: u8,
}

impl Source {
    /// Decode sample-rate, bit-depth, channel and path replies.
    pub fn decode(rates: [u8; 2], bits: u8, layout: [u8; 2], path: u8) -> Result<Self> {
        let invalid = Error::Device(Fault::Format);
        let sample = match bits {
            0 => Sample::I8,
            1 => Sample::I16,
            2 => Sample::I24,
            3 => Sample::I32,
            _ => return Err(invalid),
        };
        if !(1..=6).contains(&layout[0]) {
            return Err(invalid);
        }
        Ok(Self {
            input_hz: crate::wire::hertz(rates[0]).ok_or(invalid)?,
            output: Format {
                channels: layout[0],
                rate_hz: crate::wire::hertz(rates[1]).ok_or(invalid)?,
                sample,
            },
            pdm_mask: layout[1],
            path,
        })
    }
}
/// Bluetooth decoder output.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Bluetooth {
    /// Telephony input.
    Modem,
    /// Application processor.
    Ap,
    /// Hotword processing.
    Hotword,
}

/// Opaque DSP identity and version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Identity {
    /// Firmware version.
    pub version: u32,
    /// Firmware-defined payload.
    pub payload: [u8; 64],
}

impl<P: Packet + ?Sized> Client<'_, P> {
    /// Get the input DSP identifier.
    pub async fn identity<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Identity> {
        let reply = self.query(h, i::GET_DSP_IDENTIFIER, [0; 68]).await?;
        let (version, payload) = reply.split_first_chunk::<4>().ok_or(crate::error::LENGTH)?;
        Ok(Identity {
            version: u32::from_le_bytes(*version),
            payload: payload.try_into().map_err(|_| crate::error::LENGTH)?,
        })
    }
    /// Route the Bluetooth decoder to one processor.
    pub async fn bluetooth_input<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: Bluetooth,
        on: bool,
    ) -> Result<()> {
        self.set(
            h,
            if on {
                i::BT_DECODER_ENABLE_OUTPUT
            } else {
                i::BT_DECODER_DISABLE_OUTPUT
            },
            &[target as u8],
        )
        .await
    }
    /// Change one hotword control. For the tap, use a separate
    /// [`Data`](crate::Data) instance over the capture ring.
    pub async fn hotword<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        switch: Switch,
        on: bool,
    ) -> Result<()> {
        self.simple(h, switch.command(on)).await
    }
    /// Enable AP offload for the given microphone count. None disables.
    pub async fn hotword_offload<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        mics: Option<u8>,
    ) -> Result<()> {
        if matches!(mics, Some(0 | 5..)) {
            return Err(Error::Invalid(Invalid::Microphones));
        }
        self.set(
            h,
            i::HOTWORD_SET_AP_OFFLOAD,
            &[u8::from(mics.is_some()), mics.unwrap_or(0)],
        )
        .await
    }
    /// Read the buffer timestamp in AoC ticks.
    pub async fn hotword_timestamp<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<u64> {
        Ok(u64::from_le_bytes(
            self.query(h, i::HOTWORD_GET_BUFFER_TIMESTAMP, [0; 8])
                .await?,
        ))
    }
    /// Read all four source selectors. Serialize input path changes
    /// until this call returns.
    pub async fn hotword_source<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Source> {
        let rates = self
            .query(h, i::HOTWORD_SRC_GET_SAMPLE_RATE, [0; 2])
            .await?;
        let [bits] = self.query(h, i::HOTWORD_SRC_GET_BIT_DEPTH, [0]).await?;
        let channels = self.query(h, i::HOTWORD_SRC_GET_CHANNEL, [0; 2]).await?;
        let [path] = self.query(h, i::HOTWORD_SRC_GET_INPUT_PATH, [0]).await?;
        Source::decode(rates, bits, channels, path)
    }
    /// Query a hotword gain in centibels.
    pub async fn hotword_gain<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        gain: Gain,
    ) -> Result<i32> {
        Ok(i32::from_le_bytes(
            self.query(h, gain.commands()[0], [0; 4]).await?,
        ))
    }
    /// Set a hotword gain in centibels.
    pub async fn set_hotword_gain<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        gain: Gain,
        centibels: i32,
    ) -> Result<()> {
        self.set(h, gain.commands()[1], &centibels.to_le_bytes())
            .await
    }
}
