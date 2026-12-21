//! Shared telephony sessions and per-ring call controls.
//! linux: aoc_alsa_hw.c prepare_phonecall, prepare_voipcall and
//! aoc_audio_modem_mic_input.
use crate::{
    Client, Error, Invalid, Result, Service, State,
    command::{input as i, output as o},
    error::STATE,
    mixer::{PORT, VALUE},
    wire::Pdm,
};
use hw::{Diag, Sleep, lifecycle::enter};
use ipc::Packet;

/// Output telephony service.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Call {
    /// Cellular voice.
    Modem,
    /// Voice over IP.
    Voip,
    /// RTP.
    Rtp,
}

/// Call direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Leg {
    /// Transmit.
    Uplink = 1,
    /// Receive.
    Downlink = 2,
}

/// Telephony input selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mic {
    /// Built-in voice array.
    Microphone = 0,
    /// Bluetooth link.
    Bluetooth = 1,
    /// USB link.
    Usb = 2,
    /// In-call injection.
    InCall = 3,
    /// Silence.
    Zero = 4,
}

/// In-call capture mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Record {
    /// Disabled.
    Off = 0,
    /// Local side.
    Uplink = 1,
    /// Remote side.
    Downlink = 2,
    /// Both sides.
    Both = 3,
    /// Three microphones.
    ThreeMic = 4,
}

/// Telephony microphone and echo reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModemInput {
    /// Voice source.
    pub source: Mic,
    /// Echo reference.
    pub reference: Mic,
    /// Required for microphone and in-call sources.
    pub pdm: Option<Pdm>,
}

/// One shared call. Start the firmware task when the first leg becomes
/// ready. Stop it after releasing the last leg. The host owns microphone
/// selection on the input service and routing on the output service.
pub struct Session {
    owner: crate::ctrl::Owner,
    call: Call,
    state: State,
    legs: u8,
}
impl Session {
    /// Unprepared call.
    pub const fn new(call: Call) -> Self {
        Self {
            call,
            state: State::Attached,
            owner: crate::ctrl::Owner::EMPTY,
            legs: 0,
        }
    }
    /// Session lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Is a leg prepared?
    pub const fn active(&self, leg: Leg) -> bool {
        self.legs & (leg as u8) != 0
    }
    async fn switch<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        on: bool,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        self.owner = c.owner();
        let cmd = match (self.call, on) {
            (Call::Modem, true) => o::TELEPHONY_MODEM_START,
            (Call::Modem, false) => o::TELEPHONY_MODEM_STOP,
            (Call::Voip, true) => o::TELEPHONY_VOIP_START,
            (Call::Voip, false) => o::TELEPHONY_VOIP_STOP,
            (Call::Rtp, true) => o::TELEPHONY_RTP_START,
            (Call::Rtp, false) => o::TELEPHONY_RTP_STOP,
        };
        enter(h, &mut self.state, State::Starting);
        let r = c.simple(h, cmd).await;
        let state = if r.is_err() {
            State::Failed
        } else if on {
            State::Running
        } else {
            State::Stopped
        };
        enter(h, &mut self.state, state);
        r
    }
    /// Acquire a leg and start telephony on the first acquisition.
    pub async fn acquire<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        leg: Leg,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if self.active(leg) || matches!(self.state, State::Failed | State::Starting) {
            return Err(STATE);
        }
        if self.legs == 0 {
            self.switch(c, h, true).await?;
        }
        self.legs |= leg as u8;
        Ok(())
    }
    /// Release one leg.
    pub async fn release<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
        leg: Leg,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if !self.active(leg) || self.state != State::Running {
            return Err(STATE);
        }
        if self.legs == leg as u8 {
            self.close(c, h).await?;
        }
        self.legs &= !(leg as u8);
        Ok(())
    }
    /// Stop, including after a lost reply or cancelled transition.
    pub async fn close<P: Packet + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Client<'_, P>,
        h: &H,
    ) -> Result<()> {
        c.owns(self.owner, Service::Output)?;
        if matches!(self.state, State::Attached | State::Stopped) {
            return Ok(());
        }
        self.switch(c, h, false).await?;
        self.legs = 0;
        Ok(())
    }
}
impl<P: Packet + ?Sized> Client<'_, P> {
    /// Start or stop the telephony input path. Stop before switching
    /// sources. Select the same source and reference for the default
    /// echo-reference behavior.
    pub async fn modem_input<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        cfg: Option<ModemInput>,
    ) -> Result<()> {
        let Some(cfg) = cfg else {
            return self.simple(h, i::MODEM_INPUT_STOP).await;
        };
        if matches!(cfg.source, Mic::Microphone | Mic::InCall) {
            self.mic_mask(
                h,
                cfg.pdm.ok_or(Error::Invalid(Invalid::Microphones))?,
                true,
            )
            .await?;
        }
        self.set(
            h,
            i::MODEM_INPUT_START_2,
            &[cfg.source as u8, cfg.reference as u8],
        )
        .await
    }
    /// Set a recording ring mode.
    pub async fn set_incall_capture<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ring: u8,
        mode: Record,
    ) -> Result<()> {
        if ring >= 4 {
            return Err(PORT);
        }
        self.set(h, o::SET_TELE_CAPT, &[ring, mode as u8]).await
    }
    /// Read the current recording mode number.
    pub async fn incall_capture<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ring: u8,
    ) -> Result<u8> {
        if ring >= 4 {
            return Err(PORT);
        }
        self.indexed(h, o::GET_TELE_CAPT, ring).await
    }
    /// Enable one music injection ring.
    pub async fn incall_music<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ring: u8,
        on: bool,
    ) -> Result<()> {
        if ring >= 3 {
            return Err(PORT);
        }
        self.set(h, o::SET_INCALL_MUSIC, &[ring, u8::from(on)])
            .await
    }
    /// Query music injection status.
    pub async fn music_active<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ring: u8,
    ) -> Result<bool> {
        if ring >= 3 {
            return Err(PORT);
        }
        Ok(self.indexed(h, o::GET_INCALL_MUSIC, ring).await? != 0)
    }
    /// Select the injection microphone channel.
    pub async fn set_music_channel<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        ring: u8,
        channel: u8,
    ) -> Result<()> {
        if ring >= 3 {
            return Err(PORT);
        }
        self.set(h, o::SET_INCALL_MUSIC_CHAN, &[ring, channel])
            .await
    }
    /// Read the injection microphone channel.
    pub async fn music_channel<H: Sleep + Diag + ?Sized>(&mut self, h: &H, ring: u8) -> Result<u8> {
        if ring >= 3 {
            return Err(PORT);
        }
        self.indexed(h, o::GET_INCALL_MUSIC_CHAN, ring).await
    }
    /// Choose the feedback processor's acoustic echo reference.
    pub async fn aec_reference<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reference: Mic,
    ) -> Result<()> {
        let n: i32 = match reference {
            Mic::Microphone => 0,
            Mic::Bluetooth => 1,
            Mic::Usb => 2,
            Mic::InCall | Mic::Zero => return Err(VALUE),
        };
        self.set(h, i::HOTWORD_SELECT_AEC_REF, &n.to_le_bytes())
            .await
    }
    /// Enable or disable AP microphone echo cancellation.
    pub async fn capture_aec<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Result<()> {
        self.simple(
            h,
            if on {
                i::MIC_RECORD_AP_ENABLE_AEC
            } else {
                i::MIC_RECORD_AP_DISABLE_AEC
            },
        )
        .await
    }
}

/// Telephony capture on the output service. These selectors differ
/// from the input service's [Record] modes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TeleCapture {
    /// Local speech.
    Uplink = 0,
    /// Remote speech.
    Downlink = 1,
    /// Combined speech.
    Both = 2,
}

impl<P: Packet + ?Sized> Client<'_, P> {
    /// Toggle one output service telephony stream.
    pub async fn set_tele_capture<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        stream: TeleCapture,
        on: bool,
    ) -> Result<()> {
        self.set(h, o::SET_TELE_CAPTURE, &[stream as u8, u8::from(on)])
            .await
    }
    /// Read back the selected stream flag and verify its selector.
    pub async fn tele_capture<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        stream: TeleCapture,
    ) -> Result<bool> {
        match self.indexed(h, o::GET_TELE_CAPTURE, stream as u8).await? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(Error::Device(crate::Fault::Format)),
        }
    }
}
