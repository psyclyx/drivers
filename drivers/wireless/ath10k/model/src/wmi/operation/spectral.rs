//! On-channel measurement commands and synthetic PHYERR delivery.
use super::{ByteSource, Ctx, Model};
impl Model {
    pub(super) fn configure_spectral(&mut self, id: u32, v: &[u8]) -> Option<()> {
        let port = u8::try_from(v.u32_at(0)).ok()?;
        self.radio.ports.get(&port)?.channel?;
        if id == 0x15001 {
            let exp = u8::try_from(v.u32_at(16)).ok()?;
            if !(7..=9).contains(&exp)
                || v.u32_at(60) != 2
                || v.u32_at(64) != 1
                || v.u32_at(72) == 0
            {
                return None;
            }
            self.radio.spectral = Some((port, exp, 0));
        } else {
            let state = match (v.u32_at(4), v.u32_at(8)) {
                (2, 2) => {
                    self.radio.spectral = None;
                    return Some(());
                }
                (2, 1) => 1,
                (1, 1) => 2,
                _ => return None,
            };
            let (active, _, current) = self.radio.spectral.as_mut()?;
            if *active != port || state == 2 && *current != 1 {
                return None;
            }
            *current = state;
        }
        Some(())
    }
    /// Emit one spectral measurement when triggered. Type-specific
    /// data includes a negative peak index, a nonzero noise floor and
    /// a blind DC bin.
    pub fn measurement(&mut self, cx: &mut Ctx, time: u64) {
        let Some((port, exp, 2)) = self.radio.spectral else {
            return;
        };
        let Some(frequency) = self.radio.ports.get(&port).and_then(|p| p.channel) else {
            return;
        };
        let bins = 1usize << (exp - 1);
        let mut bytes = vec![0; 52 + bins];
        let n = bytes.len() as u32;
        let head = [
            time as u32,
            frequency,
            0x26_1456,
            0,
            0,
            0,
            0,
            0xffa0_ffa1,
            0xffa2_ffa3,
            (12 + bins) as u32,
            0xbbfb_0000 | (8 + bins) as u32,
            19 << 23 | 27 << 14 | 1 << 12 | 0xffe,
            9 << 26 | 22 << 18 | 380 << 8 | 3,
        ];
        for (word, dst) in head
            .into_iter()
            .zip(bytes.as_chunks_mut::<4>().0.iter_mut())
        {
            *dst = word.to_le_bytes();
        }
        let mid = 52 + bins / 2;
        bytes[mid - 2] = 95;
        bytes[mid - 1] = 202;
        bytes[mid + 1] = 206;
        self.response(cx, 0x4003, None, |w| {
            w.words(39, &[1, time as u32, (time >> 32) as u32, n])
                .unwrap();
            w.push(17, &bytes).unwrap();
        });
    }
}
