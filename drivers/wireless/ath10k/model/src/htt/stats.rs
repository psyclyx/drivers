//! Synthetic counters with fragmented legacy and extended confirmations.
use super::{ByteSource, Ctx, Engine, Model, svc};

impl Model {
    pub(super) fn statistics(&mut self, cx: &mut Ctx, eid: u8, b: &[u8]) -> Option<()> {
        match b[0] {
            3 if b.len() == 20 && b[3..5] == [0; 2] && b[7] == 0 && matches!(b[11], 3 | 255) => {
                let upload = b.u16_at(1);
                self.data.cleared |= b.u16_at(5);
                if upload == 0 {
                    return Some(());
                }
                for part in 0..2 {
                    let mut bytes = vec![9, 0, 0, 0];
                    bytes.extend_from_slice(&b[12..20]);
                    for item in 0..16u8 {
                        if upload & (1 << item) != 0 {
                            bytes.extend_from_slice(&[
                                item | if part == 0 { 32 } else { 0 },
                                0,
                                3,
                                0,
                            ]);
                            bytes.extend_from_slice(&[item, part, 100, 0]);
                        }
                    }
                    bytes.extend_from_slice(&[224, 0, 0, 0]);
                    self.message(cx, Engine::Data, eid, &bytes, None);
                }
            }
            0x10 if b.len() == 32 && b[1] != 0 && b[3] == 0 && b[8..24] == [0; 16] => {
                let payload = [1, 0x80, 0, 0, b[1], 0, b[2], 0, b[4], b[5], b[6], b[7]];
                for (part, data) in [&payload[..5], &payload[5..]].into_iter().enumerate() {
                    let mut bytes = vec![0x1c, 0, 0, 0];
                    bytes.extend_from_slice(&b[24..32]);
                    bytes.extend_from_slice(&[
                        b[2],
                        if part == 0 { 1 } else { 8 },
                        data.len() as u8,
                        0,
                    ]);
                    bytes.extend_from_slice(data);
                    self.message(cx, Engine::Data, eid, &bytes, None);
                }
            }
            0x11 if b.len() == 4 && b[1] != 0 => self.data.ppdu = (b[1], b.u16_at(2)),
            _ => return None,
        }
        Some(())
    }
    /// Report one transmitted PPDU when the TX information option is selected.
    pub fn tx_information(&mut self, cx: &mut Ctx, radio: u8, peer: u16, time: u32) {
        if radio >= 8 || self.data.ppdu.0 & (1 << radio) == 0 || self.data.ppdu.1 & (1 << 12) == 0 {
            return;
        }
        if let Some(eid) = self.endpoint(svc::HTT_DATA_MSG) {
            let mut bytes = vec![0x1d, (radio & 3) << 2, 28, 0, 1, 2, 3, 0];
            bytes.extend_from_slice(&time.to_le_bytes());
            for word in [
                0,
                0x0c | 24 << 12,
                1024,
                2048,
                512,
                0x5386 | u32::from(peer) << 16,
                3 << 16 | 1,
                400 << 16 | 2,
            ] {
                bytes.extend_from_slice(&word.to_le_bytes());
            }
            self.message(cx, Engine::Data, eid, &bytes, None);
        }
    }
}
