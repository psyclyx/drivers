//! Independent firmware state for audio detection and asynchronous triggers.
use super::{Command, Model, Service, i, o};
use aoc_audio::detector::Engine;
use aoc_command::{Header, Kind as Type};
use hw::Kind;

/// One firmware detector.
#[derive(Debug, Default)]
pub struct Detector {
    /// Offset list from WRITE_MODEL.
    pub offsets: Vec<u32>,
    /// Resident or installed recognition model.
    pub loaded: bool,
    /// Processing active.
    pub running: bool,
}
/// Firmware input processors.
#[derive(Debug)]
pub struct Input {
    /// State indexed by [`Engine`].
    pub detectors: [Detector; 4],
    /// Send this detection before the next START acknowledgement.
    pub early: Option<[u8; 32]>,
    /// Echo, neural, microphone swap and tap.
    pub switches: [bool; 4],
    /// Active Bluetooth processor outputs.
    pub bluetooth: u8,
    /// Number of AP offload microphones.
    pub offload: u8,
    /// AoC ticks of the first sample.
    pub ticks: u64,
    /// Input and output sample rate selectors.
    pub rates: [u8; 2],
    /// Firmware bit depth selector.
    pub bits: u8,
    /// Number of channels and PDM mask.
    pub channels: [u8; 2],
    /// Input path selector.
    pub path: u8,
}
impl Default for Input {
    fn default() -> Self {
        Self {
            detectors: Default::default(),
            early: None,
            switches: [false; 4],
            bluetooth: 0,
            offload: 0,
            ticks: 0,
            rates: [5, 1],
            bits: 1,
            channels: [1, 3],
            path: 1,
        }
    }
}
const OPS: [[Command; 5]; 4] = [
    [
        i::HOTWORD_WRITE_MODEL,
        i::HOTWORD_LOAD_MODEL,
        i::HOTWORD_START,
        i::HOTWORD_STOP,
        i::HOTWORD_UNLOAD_MODEL,
    ],
    [
        i::AMBIENT_MUSIC_WRITE_MODEL,
        i::AMBIENT_MUSIC_LOAD_MODEL,
        i::AMBIENT_MUSIC_START,
        i::AMBIENT_MUSIC_STOP,
        i::AMBIENT_MUSIC_UNLOAD_MODEL,
    ],
    [
        i::AMBIENT_MUSIC_BREAK_WRITE_MODEL,
        i::AMBIENT_MUSIC_BREAK_LOAD_MODEL,
        i::AMBIENT_MUSIC_BREAK_START,
        i::AMBIENT_MUSIC_BREAK_STOP,
        i::AMBIENT_MUSIC_BREAK_UNLOAD_MODEL,
    ],
    [
        i::MEDIA_COMMANDS_WRITE_MODEL,
        i::MEDIA_COMMANDS_LOAD_MODEL,
        i::MEDIA_COMMANDS_START,
        i::MEDIA_COMMANDS_STOP,
        i::MEDIA_COMMANDS_UNLOAD_MODEL,
    ],
];
const EVENTS: [Command; 4] = [
    i::HOTWORD_DETECTED,
    i::AMBIENT_MUSIC_DETECTED,
    i::AMBIENT_MUSIC_BREAK_DETECTED,
    i::MEDIA_COMMANDS_DETECTED,
];
impl Model {
    fn event(&mut self, cmd: Command, counter: u8, body: &[u8]) -> Result<(), Kind> {
        let mut header = Header::command(counter, cmd.id, body.len()).map_err(|_| Kind::Invalid)?;
        header.kind = Type::NoAck;
        let mut bytes = vec![0; usize::from(header.len)];
        header.encode(&mut bytes, body).map_err(|_| Kind::Invalid)?;
        self.pending.push_back(bytes);
        Ok(())
    }
    /// Enqueue a recognition result only while its detector runs.
    pub fn detected(
        &mut self,
        engine: Engine,
        counter: u8,
        payload: &[u8; 32],
    ) -> Result<(), Kind> {
        if self.cfg.service != Service::Input
            || !self.recognition.detectors[engine as usize].running
        {
            return Err(Kind::Invalid);
        }
        self.event(EVENTS[engine as usize], counter, payload)
    }
    /// Enqueue one exposure trigger in the active output monitor.
    pub fn level(&mut self, source: [u8; 2], bits: u32) -> Result<(), Kind> {
        if self.cfg.service != Service::Output || !self.monitoring {
            return Err(Kind::Invalid);
        }
        let mut data = [0; 14];
        data[..8].copy_from_slice(&self.timestamp.to_le_bytes());
        data[8..12].copy_from_slice(&bits.to_le_bytes());
        data[12..].copy_from_slice(&source);
        self.event(o::MEL_TRIGGER, 0, &data)
    }
    fn detector(&mut self, index: usize, op: usize, b: &[u8]) -> bool {
        let d = &mut self.recognition.detectors[index];
        match op {
            0 if !d.loaded => d.offsets.push(u32::from_le_bytes([b[0], b[1], b[2], b[3]])),
            1 if !d.loaded => d.loaded = true,
            2 if d.loaded && !d.running => {
                d.running = true;
                if let Some(payload) = self.recognition.early.take() {
                    return self.event(EVENTS[index], 0, &payload).is_ok();
                }
            }
            3 if d.running => d.running = false,
            4 if !d.running => {
                d.offsets.clear();
                d.loaded = false;
            }
            _ => return false,
        }
        true
    }
    pub(super) fn recognize(&mut self, cmd: Command, b: &mut [u8]) -> Option<bool> {
        for (index, ops) in OPS.iter().enumerate() {
            if let Some(op) = ops.iter().position(|&v| v == cmd) {
                return Some(self.detector(index, op, b));
            }
        }
        let input = &mut self.recognition;
        match cmd {
            i::HOTWORD_ENABLE_AEC | i::HOTWORD_DISABLE_AEC => {
                input.switches[0] = cmd == i::HOTWORD_ENABLE_AEC;
            }
            i::HOTWORD_ENABLE_NEURAL_AEC | i::HOTWORD_DISABLE_NEURAL_AEC => {
                input.switches[1] = cmd == i::HOTWORD_ENABLE_NEURAL_AEC;
            }
            i::HOTWORD_ENABLE_PRIMARY_MIC_SWAP | i::HOTWORD_DISABLE_PRIMARY_MIC_SWAP => {
                input.switches[2] = cmd == i::HOTWORD_ENABLE_PRIMARY_MIC_SWAP;
            }
            i::HOTWORD_ENABLE_HOTWORD_TAP | i::HOTWORD_DISABLE_HOTWORD_TAP => {
                input.switches[3] = cmd == i::HOTWORD_ENABLE_HOTWORD_TAP;
            }
            i::HOTWORD_SET_AP_OFFLOAD => {
                if b[1] > 4 || b[0] != u8::from(b[1] != 0) {
                    return Some(false);
                }
                input.offload = b[1];
            }
            i::HOTWORD_GET_BUFFER_TIMESTAMP => b.copy_from_slice(&input.ticks.to_le_bytes()),
            i::HOTWORD_SRC_GET_SAMPLE_RATE => b.copy_from_slice(&input.rates),
            i::HOTWORD_SRC_GET_BIT_DEPTH => b[0] = input.bits,
            i::HOTWORD_SRC_GET_CHANNEL => b.copy_from_slice(&input.channels),
            i::HOTWORD_SRC_GET_INPUT_PATH => b[0] = input.path,
            i::GET_DSP_IDENTIFIER => {
                b[..4].copy_from_slice(&1_u32.to_le_bytes());
                b[4..].copy_from_slice(&self.identity);
            }
            i::HOTWORD_SET_ERASER_PRE_GAIN => self.store(i::HOTWORD_GET_ERASER_PRE_GAIN, 0, b),
            i::HOTWORD_SET_ERASER_POST_GAIN => self.store(i::HOTWORD_GET_ERASER_POST_GAIN, 0, b),
            i::HOTWORD_SET_NON_ERASER_GAIN => self.store(i::HOTWORD_GET_NON_ERASER_GAIN, 0, b),
            i::HOTWORD_SET_CLEANER_POST_GAIN => self.store(i::HOTWORD_GET_CLEANER_POST_GAIN, 0, b),
            i::BT_DECODER_ENABLE_OUTPUT | i::BT_DECODER_DISABLE_OUTPUT => {
                if b[0] >= 3 {
                    return Some(false);
                }
                if cmd == i::BT_DECODER_ENABLE_OUTPUT {
                    input.bluetooth |= 1 << b[0];
                } else {
                    input.bluetooth &= !(1 << b[0]);
                }
            }
            _ => return None,
        }
        Some(true)
    }
}
