//! Side effects of accepted, size-checked commands.
use super::{Command, Model, Service, i, o};

impl Model {
    pub(super) fn store(&mut self, cmd: Command, key: u8, bytes: &[u8]) {
        self.values.insert((cmd.id, key), bytes.to_vec());
    }
    fn load(&self, cmd: Command, key: u8, bytes: &mut [u8]) {
        if let Some(v) = self.values.get(&(cmd.id, key)) {
            bytes.copy_from_slice(v);
        }
    }
    pub(super) fn process(
        &mut self,
        cmd: Command,
        b: &mut [u8],
        bus: Option<&mut sim::Bus>,
    ) -> bool {
        if let Some(result) = self.paths.apply(cmd, b) {
            return result;
        }
        if let Some(result) = self.processing(cmd, b, bus) {
            return result;
        }
        if matches!(
            cmd,
            i::SET_PARAMETER | i::GET_PARAMETER | o::SET_PARAMETER | o::GET_PARAMETER
        ) {
            let Ok(key) = <[u8; 6]>::try_from(&b[..6]) else {
                return false;
            };
            if matches!(cmd, i::SET_PARAMETER | o::SET_PARAMETER) {
                self.params.insert(key, [b[6], b[7], b[8], b[9]]);
            } else if let Some(v) = self.params.get(&key) {
                b[6..].copy_from_slice(v);
            }
            return true;
        }
        match cmd.service {
            Service::Input => self.record(cmd, b),
            Service::Output => self.render(cmd, b),
        }
    }
    fn record(&mut self, cmd: Command, b: &mut [u8]) -> bool {
        if let Some(result) = self.recognize(cmd, b) {
            return result;
        }
        match cmd {
            i::MIC_POWER_ON | i::MIC_POWER_OFF | i::MIC_GET_POWER_STATE | i::GET_MIC_STATUS => {
                if b[0] >= 4 {
                    return false;
                }
                let mask = 1 << b[0];
                match cmd {
                    i::MIC_POWER_ON => self.power |= mask,
                    i::MIC_POWER_OFF => self.power &= !mask,
                    _ => b[1] = u8::from(self.power & mask != 0),
                }
            }
            i::GET_MIC_CLOCK_FREQUENCY => b.copy_from_slice(&self.clock_hz.to_le_bytes()),
            i::SET_MIC_LOW_POWER_HW_GAIN => self.store(i::GET_MIC_LOW_POWER_HW_GAIN, 0, b),
            i::SET_MIC_HIGH_POWER_HW_GAIN => {
                self.store(i::GET_MIC_CURRENT_HW_GAIN, 0, b);
                self.store(i::GET_MIC_HIGH_POWER_HW_GAIN, 0, b);
            }
            i::SET_MIC_DC_BLOCKER => self.store(i::GET_MIC_DC_BLOCKER, 0, b),
            i::SET_AP_MIC_INDEX => self.store(i::GET_AP_MIC_INDEX, 0, b),
            i::MIC_RECORD_AP_SET_PARAMS | i::ULTRASONIC_AP_SET_PARAMS => {
                if !(1..=4).contains(&b[0]) || b[6] == 0 || b[7] == 0 || b[12] != b[2] {
                    return false;
                }
                let mut mask = 0;
                for &n in &b[8..12] {
                    if n != 255 {
                        if n >= 4 || mask & (1 << n) != 0 {
                            return false;
                        }
                        mask |= 1 << n;
                    }
                }
                if mask != b[5] {
                    return false;
                }
            }
            i::AP_INPUT_START => self.input = Some(b[0]),
            i::ULTRASONIC_CAPTURE_START => self.ultrasonic = true,
            i::MIC_RECORD_AP_START_DATA if self.input.is_some() => self.taps |= 1,
            i::ULTRASONIC_AP_START if self.ultrasonic => self.taps |= 1,
            i::MIC_RECORD_AP_START_DATA | i::ULTRASONIC_AP_START => return false,
            i::RAW_ENABLE_2 | i::MMAP_ENABLE_2 => {
                if self.input.is_none() || !(1..=2).contains(&b[0]) {
                    return false;
                }
                self.taps |= if cmd == i::RAW_ENABLE_2 { 2 } else { 4 };
            }
            i::MIC_RAW_DISABLE => self.taps &= !2,
            i::MIC_MMAP_DISABLE => self.taps &= !4,
            i::AP_INPUT_STOP => {
                self.taps = 0;
                self.input = None;
            }
            i::ULTRASONIC_CAPTURE_STOP => {
                self.taps &= !1;
                self.ultrasonic = false;
            }
            _ => self.load(cmd, 0, b),
        }
        true
    }
    fn render(&mut self, cmd: Command, b: &mut [u8]) -> bool {
        match cmd {
            o::MEL_STATE => self.monitoring = b[0] != 0,
            o::MEL_SET_RS2 => self.store(o::MEL_GET_RS2, 0, b),
            o::MEL_GET_VALUE => {
                b[..8].copy_from_slice(&self.timestamp.to_le_bytes());
                for (dst, v) in b[8..488]
                    .as_chunks_mut::<4>()
                    .0
                    .iter_mut()
                    .zip(&self.levels)
                {
                    *dst = v.to_le_bytes();
                }
                b[488..492].copy_from_slice(&(self.levels.len() as u32).to_le_bytes());
            }
            o::EP_SETUP => {
                if b[12] == 0 || b[13] > 3 || b[14] > 7 || b[18] != 1 {
                    return false;
                }
            }
            o::SOURCE => {
                if b[0] >= 16 {
                    return false;
                }
                let bit = 1 << b[0];
                if b[1] == 0 {
                    self.sources &= !bit;
                } else {
                    self.sources |= bit;
                }
            }
            o::BIND2 => {
                if b[0] >= 16 || b[1] >= 5 {
                    return false;
                }
                let bit = 1 << b[0];
                let dst = &mut self.sinks[usize::from(b[1])];
                if b[2] == 0 {
                    *dst &= !bit;
                } else {
                    *dst |= bit;
                }
            }
            o::SINK2 => self.store(o::GET_SINK_PROCESSING_STATE, b[0], &b[..2]),
            o::GET_SINKS_BITMAPS => {
                for (dst, n) in b.as_chunks_mut::<2>().0.iter_mut().zip(self.sinks) {
                    *dst = n.to_le_bytes();
                }
            }
            o::GET_DSP_STATE => {
                b[0] = if self.calls != 0 {
                    2
                } else {
                    u8::from(self.sources != 0)
                }
            }
            o::GET_SINK_PROCESSING_STATE
            | o::GET_INCALL_MUSIC
            | o::GET_INCALL_MUSIC_CHAN
            | o::GET_TELE_CAPT => self.load(cmd, b[0], b),
            o::SET_INCALL_MUSIC => self.store(o::GET_INCALL_MUSIC, b[0], b),
            o::SET_INCALL_MUSIC_CHAN => self.store(o::GET_INCALL_MUSIC_CHAN, b[0], b),
            o::SET_TELE_CAPT => self.store(o::GET_TELE_CAPT, b[0], b),
            o::DSP_MODE_SET => self.store(o::DSP_MODE_GET, 0, b),
            o::SET_SIDETONE => {
                if !((-96..=0).contains(&b[0].cast_signed()) && (1..=5).contains(&b[1]) && b[2] < 4)
                {
                    return false;
                }
                self.sidetone = [b[0], b[1], b[2]].map(u8::cast_signed);
            }
            o::GET_SIDETONE => b.copy_from_slice(&self.sidetone.map(i8::cast_unsigned)),
            o::DEC_CH_GAIN_SET | o::DEC_CH_GAIN_GET => {
                let mask = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
                if !(1..=3).contains(&mask) {
                    return false;
                }
                for (index, (word, gain)) in b[4..]
                    .as_chunks_mut::<4>()
                    .0
                    .iter_mut()
                    .zip(&mut self.gains)
                    .enumerate()
                {
                    if mask & (1 << index) == 0 {
                        if *word != [0; 4] {
                            return false;
                        }
                        if cmd == o::DEC_CH_GAIN_GET {
                            word.fill(0xee);
                        }
                    } else if cmd == o::DEC_CH_GAIN_SET {
                        *gain = i32::from_le_bytes(*word);
                    } else {
                        *word = gain.to_le_bytes();
                    }
                }
            }
            o::SET_SIDETONE_EQ => self.store(o::GET_SIDETONE_EQ, b[24], b),
            o::GET_SIDETONE_EQ => self.load(cmd, b[24], b),
            o::DECODER_CFG_GAPLESS => self.gapless = true,
            o::DECODER_GAPLESS_PARTIAL_DRAIN if !self.gapless => return false,
            o::DECODER_GAPLESS_DEINIT => self.gapless = false,
            o::GET_DECODER_TOT_FRAMES => b.copy_from_slice(&self.frames.to_le_bytes()),
            o::GET_EP_TOT_SAMPLES => b[1..].copy_from_slice(&self.samples.to_le_bytes()),
            o::GET_EP_CUR_SAMPLES => b[1..].copy_from_slice(&self.queued.to_le_bytes()),
            o::TELEPHONY_MODEM_START => self.calls |= 1,
            o::TELEPHONY_MODEM_STOP => self.calls &= !1,
            o::TELEPHONY_VOIP_START => self.calls |= 2,
            o::TELEPHONY_VOIP_STOP => self.calls &= !2,
            o::TELEPHONY_RTP_START => self.calls |= 4,
            o::TELEPHONY_RTP_STOP => self.calls &= !4,
            _ => self.load(cmd, 0, b),
        }
        true
    }
}
