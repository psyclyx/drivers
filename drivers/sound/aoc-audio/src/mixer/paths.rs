//! AoC signal path controls. linux: aoc_alsa_hw.c aoc_mic_loopback,
//! aoc_audio_hifi_start, aoc_audio_android_aec_start and the CHRE and
//! HD microphone controls in aoc_alsa_ctl.c.
use super::{VALUE, i, o};
use crate::{
    Client, Command, Error, Fault, Result,
    wire::{Process, rate},
};
use hw::{Diag, Sleep};
use ipc::Packet;

/// Independent start and stop commands. The host coordinates concurrent
/// users of a path. Start and stop at the first and last user respectively.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gate {
    /// USB high fidelity playback, also controlled by HiFi playback sessions.
    UsbPlayback,
    /// USB high fidelity microphone.
    UsbCapture,
    /// Direct ultrasonic capture.
    DirectUltrasonic,
    /// Android speaker echo reference.
    SpeakerAec,
    /// Voice CCA processor.
    VoiceCca,
    /// Apply CCA on the VoIP path.
    VoipCca,
    /// Input service Bluetooth capture.
    BluetoothCapture,
    /// Input service Bluetooth decoder.
    BluetoothDecoder,
    /// Microphone compensation.
    MicCompensation,
    /// Wind noise reduction processor.
    WindNoiseReduction,
    /// Spatial microphone capture.
    SpatialCapture,
    /// In-call input selection.
    InCallSelect,
}

impl Gate {
    /// Service and command selected for either transition.
    pub const fn command(self, on: bool) -> Command {
        let (start, stop) = match self {
            Self::UsbPlayback => (o::USB_HIFI_PLAYBACK_START, o::USB_HIFI_PLAYBACK_STOP),
            Self::UsbCapture => (i::USB_HIFI_CAPTURE_START, i::USB_HIFI_CAPTURE_STOP),
            Self::DirectUltrasonic => (
                i::DIRECT_ULTRASONIC_CAPTURE_ENABLE,
                i::DIRECT_ULTRASONIC_CAPTURE_DISABLE,
            ),
            Self::SpeakerAec => (o::SPKR_ANDROID_AEC_START, o::SPKR_ANDROID_AEC_STOP),
            Self::VoiceCca => (o::VOICE_CCA_START, o::VOICE_CCA_STOP),
            Self::VoipCca => (o::VOICE_ENABLE_CCA_ON_VOIP, o::VOICE_DISABLE_CCA_ON_VOIP),
            Self::BluetoothCapture => (i::BT_CAPTURE_START, i::BT_CAPTURE_STOP),
            Self::BluetoothDecoder => (i::BT_DECODER_START, i::BT_DECODER_STOP),
            Self::MicCompensation => (i::MIC_COMPENSATION_ENABLE, i::MIC_COMPENSATION_DISABLE),
            Self::WindNoiseReduction => (i::WNR_START, i::WNR_STOP),
            Self::SpatialCapture => (i::SPATIAL_CAPTURE_START, i::SPATIAL_CAPTURE_STOP),
            Self::InCallSelect => (i::IN_CALL_SELECT_START, i::IN_CALL_SELECT_STOP),
        };
        if on { start } else { stop }
    }
}

/// Digital source gain, separate from the PDM hardware gain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SourceGain {
    /// PDM source routed to the context hub.
    ChrePdm,
    /// Echo reference routed to the context hub.
    ChreAec,
    /// HD microphone processor.
    HdMic,
}

impl SourceGain {
    /// Validate the Linux mixer range in centibels and encode the signed
    /// firmware value. The caller chooses a load-appropriate setting.
    pub const fn encode(self, cb: i32) -> Result<(Command, [u8; 4])> {
        if cb < -1280 || cb > 1280 {
            return Err(VALUE);
        }
        let command = match self {
            Self::ChrePdm => i::SET_CHRE_SRC_PDM_GAIN,
            Self::ChreAec => i::SET_CHRE_SRC_AEC_GAIN,
            Self::HdMic => i::SET_HDMIC_GAIN,
        };
        Ok((command, cb.to_le_bytes()))
    }
}

/// Output firmware haptic generator mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Haptics {
    /// Disable the generator.
    Off = 0,
    /// Stream pulse-code modulated haptics.
    Pcm = 1,
    /// Firmware effects.
    Effects = 2,
}

impl<P: Packet + ?Sized> Client<'_, P> {
    /// Switch an input or output signal path. Bind to the service
    /// selected by [Gate::command]. Do not duplicate transitions already
    /// owned by [crate::Playback].
    pub async fn gate<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: Gate,
        on: bool,
    ) -> Result<()> {
        self.simple(h, path.command(on)).await
    }
    /// Change CHRE or HD microphone source gain in centibels.
    pub async fn set_source_gain<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: SourceGain,
        cb: i32,
    ) -> Result<()> {
        let (cmd, value) = path.encode(cb)?;
        self.set(h, cmd, &value).await
    }
    /// Configure the context hub echo reference hold time. Linux allows
    /// zero through sixty seconds, in milliseconds.
    pub async fn chre_aec_timeout<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        timeout_ms: u32,
    ) -> Result<()> {
        if timeout_ms > 60_000 {
            return Err(VALUE);
        }
        self.set(h, i::SET_CHRE_SRC_AEC_TIMEOUT, &timeout_ms.to_le_bytes())
            .await
    }
    /// Query the current AP microphone processor.
    pub async fn mic_process<H: Sleep + Diag + ?Sized>(&mut self, h: &H) -> Result<Process> {
        match self.query(h, i::GET_AP_MIC_INDEX, [0]).await?[0] {
            0 => Ok(Process::Raw),
            1 => Ok(Process::Spatial),
            2 => Ok(Process::Hd),
            _ => Err(Error::Device(Fault::Format)),
        }
    }
    /// Select the AP processor. The normal capture path calls this when starting.
    pub async fn set_mic_process<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: Process,
    ) -> Result<()> {
        self.set(h, i::SET_AP_MIC_INDEX, &[path as u8]).await
    }
    /// Enable or disable microphone loopback. Linux uses 48 kHz and sends
    /// the rate byte on both edges. For firmware requiring a header-only
    /// stop use [Self::simple] with [crate::command::input::MIC_LOOPBACK_STOP].
    pub async fn mic_loopback<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        on: bool,
        rate_hz: u32,
    ) -> Result<()> {
        let index = rate(rate_hz).ok_or(VALUE)?;
        let cmd = if on {
            i::MIC_LOOPBACK_START
        } else {
            i::MIC_LOOPBACK_STOP_RATE
        };
        self.set(h, cmd, &[index]).await
    }
    /// Select the haptic generator. Coordinate clocking, entrypoint
    /// state and the external actuator independently.
    pub async fn haptics<H: Sleep + Diag + ?Sized>(&mut self, h: &H, mode: Haptics) -> Result<()> {
        self.set(h, o::CFG_HAPTICS, &[mode as u8]).await
    }
}
