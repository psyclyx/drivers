//! Independent bus format decoding. MIPI row packing is shared with
//! other camera models through the CSI-2 wire specification.
use csi2::Raw;

#[derive(Debug, Clone, Copy)]
pub(crate) enum Codec {
    Scalar { bytes: u8, bits: u8, high: bool },
    Mipi(Raw),
    Triples,
    Swap,
}

impl Codec {
    const fn full(bytes: u8) -> Self {
        Self::Scalar {
            bytes,
            bits: bytes * 8,
            high: false,
        }
    }
    pub(crate) const fn input(word: u32) -> Option<Self> {
        let high = word & 32 != 0;
        Some(match word & 31 {
            0 | 17 => Self::full(16),
            1 => Self::full(1),
            n @ 2..=4 => Self::Scalar {
                bytes: 2,
                bits: 6 + n as u8 * 2,
                high,
            },
            5 => Self::Scalar {
                bytes: 4,
                bits: 20,
                high,
            },
            6..=8 | 10 => Self::full(8),
            9 => Self::full(4),
            11 => Self::Triples,
            12 => Self::Mipi(Raw::Bits8),
            13 => Self::Mipi(Raw::Bits10),
            14 => Self::Mipi(Raw::Bits12),
            15 => Self::Mipi(Raw::Bits14),
            16 => Self::full(2),
            18 => Self::Swap,
            _ => return None,
        })
    }
    pub(crate) const fn output(word: u32) -> Option<Self> {
        let high = word & 16 != 0;
        Some(match word & 15 {
            0 => Self::full(16),
            1 | 3 => Self::full(1),
            2 | 4 => Self::Swap,
            n @ 5..=8 => Self::Scalar {
                bytes: 2,
                bits: n as u8 * 2,
                high,
            },
            9 => Self::full(4),
            10 => Self::full(8),
            11 => Self::Triples,
            12 => Self::Mipi(Raw::Bits10),
            13 => Self::Mipi(Raw::Bits12),
            _ => return None,
        })
    }
    pub(crate) fn bytes(self, n: usize) -> Option<usize> {
        if n == 0 {
            return Some(0);
        }
        match self {
            Self::Scalar { bytes, .. } => n.checked_mul(usize::from(bytes)),
            Self::Mipi(raw) => raw.row_bytes(n as u32).map(|v| v as usize),
            Self::Triples if n.is_multiple_of(3) => Some(n / 3 * 4),
            Self::Swap if n.is_multiple_of(2) => Some(n),
            _ => None,
        }
    }

    pub(crate) fn decode(self, line: &[u8], dst: &mut [u128]) -> Option<()> {
        match self {
            Self::Scalar { bytes, bits, high } => {
                let mask = u128::MAX >> (128 - bits);
                let shift = if high { bytes * 8 - bits } else { 0 };
                for (raw, v) in line.chunks_exact(usize::from(bytes)).zip(dst) {
                    let mut buf = [0; 16];
                    buf[..raw.len()].copy_from_slice(raw);
                    *v = (u128::from_le_bytes(buf) >> shift) & mask;
                }
            }
            Self::Swap => {
                for (i, v) in dst.iter_mut().enumerate() {
                    *v = u128::from(line[i ^ 1]);
                }
            }
            Self::Triples => {
                for (raw, chunk) in line
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .zip(dst.as_chunks_mut::<3>().0)
                {
                    let v = u32::from_le_bytes(*raw);
                    for (i, sample) in chunk.iter_mut().enumerate() {
                        *sample = u128::from((v >> (10 * i)) & 0x3ff);
                    }
                }
            }
            Self::Mipi(raw) => {
                let mut samples = vec![0; dst.len()];
                raw.unpack(line, &mut samples).ok()?;
                for (sample, v) in samples.into_iter().zip(dst) {
                    *v = u128::from(sample);
                }
            }
        }
        Some(())
    }
    pub(crate) fn encode(self, samples: &[u128], dst: &mut [u8]) -> Option<()> {
        match self {
            Self::Scalar { bytes, bits, high } => {
                let mask = u128::MAX >> (128 - bits);
                let shift = if high { bytes * 8 - bits } else { 0 };
                for (raw, &v) in dst.chunks_exact_mut(usize::from(bytes)).zip(samples) {
                    let data = ((v & mask) << shift).to_le_bytes();
                    raw.copy_from_slice(&data[..usize::from(bytes)]);
                }
            }
            Self::Swap => {
                for (i, v) in dst.iter_mut().enumerate() {
                    *v = samples[i ^ 1] as u8;
                }
            }
            Self::Triples => {
                for (raw, chunk) in dst
                    .as_chunks_mut::<4>()
                    .0
                    .iter_mut()
                    .zip(samples.as_chunks::<3>().0)
                {
                    let mut word = 0;
                    for (i, &sample) in chunk.iter().enumerate() {
                        word |= ((sample as u32) & 0x3ff) << (10 * i);
                    }
                    *raw = word.to_le_bytes();
                }
            }
            Self::Mipi(raw) => {
                let mask = u16::MAX >> (16 - raw.bits());
                let samples = samples.iter().map(|&v| v as u16 & mask).collect::<Vec<_>>();
                raw.pack(&samples, dst).ok()?;
            }
        }
        Some(())
    }
}
