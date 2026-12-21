//! Service-controlled paths and mixer state.
use super::{Command, i, o};
use aoc_audio::mixer::Gate;

/// Latest USB configuration in packed firmware order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Usb {
    /// Original device/endpoint format.
    V1([u8; 20]),
    /// Bus, device and endpoint format.
    V2([u8; 30]),
}

/// Accepted microphone and renderer controls.
#[derive(Default)]
pub struct Paths {
    active: u16,
    /// Microphone loopback rate selector while active.
    pub loopback: Option<u8>,
    /// CHRE microphone, CHRE echo reference and HD mic gains in centibels.
    pub gain: [i32; 3],
    /// Context hub echo reference hold time.
    pub timeout_ms: u32,
    /// Selected haptic generator mode.
    pub haptics: u8,
    /// Active uplink, downlink and combined speech taps.
    pub speech: [bool; 3],
    /// Most recent USB PCM configuration.
    pub usb: Option<Usb>,
}

impl Paths {
    /// Is the indicated path active?
    pub const fn enabled(&self, gate: Gate) -> bool {
        self.active & (1 << gate as u8) != 0
    }
    pub(super) fn apply(&mut self, cmd: Command, b: &mut [u8]) -> Option<bool> {
        let (gate, on) = match cmd {
            o::USB_HIFI_PLAYBACK_START => (Gate::UsbPlayback, true),
            o::USB_HIFI_PLAYBACK_STOP => (Gate::UsbPlayback, false),
            i::USB_HIFI_CAPTURE_START => (Gate::UsbCapture, true),
            i::USB_HIFI_CAPTURE_STOP => (Gate::UsbCapture, false),
            i::DIRECT_ULTRASONIC_CAPTURE_ENABLE => (Gate::DirectUltrasonic, true),
            i::DIRECT_ULTRASONIC_CAPTURE_DISABLE => (Gate::DirectUltrasonic, false),
            o::SPKR_ANDROID_AEC_START => (Gate::SpeakerAec, true),
            o::SPKR_ANDROID_AEC_STOP => (Gate::SpeakerAec, false),
            o::VOICE_CCA_START => (Gate::VoiceCca, true),
            o::VOICE_CCA_STOP => (Gate::VoiceCca, false),
            o::VOICE_ENABLE_CCA_ON_VOIP => (Gate::VoipCca, true),
            o::VOICE_DISABLE_CCA_ON_VOIP => (Gate::VoipCca, false),
            i::BT_CAPTURE_START => (Gate::BluetoothCapture, true),
            i::BT_CAPTURE_STOP => (Gate::BluetoothCapture, false),
            i::BT_DECODER_START => (Gate::BluetoothDecoder, true),
            i::BT_DECODER_STOP => (Gate::BluetoothDecoder, false),
            i::MIC_COMPENSATION_ENABLE => (Gate::MicCompensation, true),
            i::MIC_COMPENSATION_DISABLE => (Gate::MicCompensation, false),
            i::WNR_START => (Gate::WindNoiseReduction, true),
            i::WNR_STOP => (Gate::WindNoiseReduction, false),
            i::SPATIAL_CAPTURE_START => (Gate::SpatialCapture, true),
            i::SPATIAL_CAPTURE_STOP => (Gate::SpatialCapture, false),
            i::IN_CALL_SELECT_START => (Gate::InCallSelect, true),
            i::IN_CALL_SELECT_STOP => (Gate::InCallSelect, false),
            _ => return self.set(cmd, b),
        };
        let bit = 1 << gate as u8;
        if on {
            self.active |= bit;
        } else {
            self.active &= !bit;
        }
        Some(true)
    }
    fn set(&mut self, cmd: Command, b: &mut [u8]) -> Option<bool> {
        match cmd {
            i::SET_CHRE_SRC_PDM_GAIN | i::SET_CHRE_SRC_AEC_GAIN | i::SET_HDMIC_GAIN => {
                let cb = i32::from_le_bytes(b.try_into().ok()?);
                if !(-1280..=1280).contains(&cb) {
                    return Some(false);
                }
                self.gain[match cmd {
                    i::SET_CHRE_SRC_PDM_GAIN => 0,
                    i::SET_CHRE_SRC_AEC_GAIN => 1,
                    _ => 2,
                }] = cb;
            }
            i::SET_CHRE_SRC_AEC_TIMEOUT => {
                let ms = u32::from_le_bytes(b.try_into().ok()?);
                if ms > 60_000 {
                    return Some(false);
                }
                self.timeout_ms = ms;
            }
            i::MIC_LOOPBACK_START | i::MIC_LOOPBACK_STOP_RATE => {
                if b[0] > 7 {
                    return Some(false);
                }
                self.loopback = (cmd == i::MIC_LOOPBACK_START).then_some(b[0]);
            }
            i::MIC_LOOPBACK_STOP => self.loopback = None,
            i::SET_AP_MIC_INDEX if b[0] > 2 => return Some(false),
            o::CFG_HAPTICS if b[0] <= 2 => self.haptics = b[0],
            o::CFG_HAPTICS => return Some(false),
            o::SET_TELE_CAPTURE | o::GET_TELE_CAPTURE => {
                let Some(value) = self.speech.get_mut(usize::from(b[0])) else {
                    return Some(false);
                };
                if cmd == o::GET_TELE_CAPTURE {
                    b[1] = u8::from(*value);
                } else if b[1] <= 1 {
                    *value = b[1] != 0;
                } else {
                    return Some(false);
                }
            }
            o::USB_CONFIG => self.usb = Some(Usb::V1(b.try_into().ok()?)),
            o::USB_CONFIG_V2 => self.usb = Some(Usb::V2(b.try_into().ok()?)),
            _ => return None,
        }
        Some(true)
    }
}
