//! PHYERR and DFS_RADAR wire reports.
//! linux: ath10k/wmi.c ath10k_wmi_op_pull_phyerr_ev,
//! ath10k/spectral.c ath10k_spectral_process_fft,
//! ath/spectral_common.h, fw-api/fw/wmi_unified.h.
use super::tag;
use crate::{Invalid, Result, error::PROTOCOL, wmi::Message};
use hw::ByteSource;
use qca_fw::wmi::tag::ARRAY_BYTE;

/// WMI_DFS_RADAR_EVENTID notification to the host channel manager.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dfs {
    /// Upload timestamp.
    pub tsf: u64,
    /// Detection timestamp.
    pub timestamp: u32,
    /// Pulse duration in microseconds.
    pub duration: u32,
    /// Pulse center in kHz.
    pub frequency: u32,
    /// Current bandwidth in MHz.
    pub width: u32,
    /// Current channel centers in MHz.
    pub centers: [u16; 2],
    /// Chirp indicator.
    pub chirp: bool,
    /// Primary and extension RSSI.
    pub rssi: [u8; 2],
    /// Target radio identifier.
    pub radio: u8,
    /// Peak index and delta fields.
    pub peak: Option<[i32; 4]>,
    /// Optional pulse flags.
    pub flags: Option<u32>,
}
impl Dfs {
    pub(in crate::wmi) fn parse(m: Message<'_>) -> Result<Self> {
        let v = m.value(tag::DFS_RADAR_EVENT, 32)?;
        Ok(Self {
            tsf: v.u64_at(0),
            timestamp: v.u32_at(8),
            duration: v.u32_at(12),
            frequency: v.u32_at(16),
            width: v.u32_at(20),
            centers: [v.u16_at(24), v.u16_at(26)],
            chirp: v[28] != 0,
            rssi: [v[29], v[30]],
            radio: v[31],
            peak: (v.len() >= 48)
                .then(|| core::array::from_fn(|i| v.u32_at(32 + 4 * i).cast_signed())),
            flags: (v.len() >= 52).then(|| v.u32_at(48)),
        })
    }
}
/// PHY errors carried together with a common timestamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Batch<'a> {
    /// Upper and lower halves of the target TSF.
    pub tsf: u64,
    /// Optional radio identifier.
    pub radio: Option<u32>,
    /// Optional firmware error masks.
    pub masks: Option<[u32; 3]>,
    entries: &'a [u8],
}
impl<'a> Batch<'a> {
    pub(in crate::wmi) fn parse(m: Message<'a>) -> Result<Self> {
        let v = m.value(tag::COMB_PHYERR_RX_HDR, 16)?;
        let len = v.u32_at(12) as usize;
        let bytes = m.value(ARRAY_BYTE, len)?;
        if bytes.len() - len > 3 {
            return Err(PROTOCOL);
        }
        let entries = &bytes[..len];
        let mut data = entries;
        for _ in 0..v.u32_at(0) {
            let event = entry(&mut data)?;
            if !matches!(event.reason, Reason::Other(_)) {
                let mut raw = event.bytes;
                while !raw.is_empty() {
                    report(&mut raw)?;
                }
            }
        }
        if !data.is_empty() {
            return Err(PROTOCOL);
        }
        Ok(Self {
            tsf: v.u64_at(4),
            radio: (v.len() >= 20).then(|| v.u32_at(16)),
            masks: (v.len() >= 32).then(|| core::array::from_fn(|i| v.u32_at(20 + 4 * i))),
            entries,
        })
    }
    /// Each validates its report framing before any entry is exposed.
    pub fn records(mut self) -> impl Iterator<Item = Entry<'a>> + 'a {
        core::iter::from_fn(move || entry(&mut self.entries).ok())
    }
}
/// Meaning of an individual PHYERR event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reason {
    /// Spectral scan.
    Spectral,
    /// DFS pulse event.
    Radar,
    /// Extended event with spectral and pulse information.
    Extended,
    /// Other code. The report body is opaque.
    Other(u8),
}
/// Single combined-header event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry<'a> {
    /// PHY error timestamp.
    pub timestamp: u32,
    /// Center frequencies in MHz.
    pub centers: [u16; 2],
    /// Combined RSSI.
    pub rssi: u8,
    /// Channel width in MHz.
    pub width: u8,
    /// PHY error code.
    pub reason: Reason,
    /// Packed chain RSSI fields.
    pub chains: [u32; 4],
    /// Noise floor per chain.
    pub noise: [i16; 4],
    /// Raw report bytes.
    pub bytes: &'a [u8],
}
fn entry<'a>(data: &mut &'a [u8]) -> Result<Entry<'a>> {
    let b = *data;
    let rest = b.get(40..).ok_or(PROTOCOL)?;
    let (bytes, tail) = rest
        .split_at_checked(b.u32_at(36) as usize)
        .ok_or(PROTOCOL)?;
    *data = tail;
    let reason = match b[10] {
        0x26 => Reason::Spectral,
        0x24 => Reason::Extended,
        5 => Reason::Radar,
        x => Reason::Other(x),
    };
    Ok(Entry {
        timestamp: b.u32_at(0),
        centers: [b.u16_at(4), b.u16_at(6)],
        rssi: b[8],
        width: b[9],
        reason,
        chains: core::array::from_fn(|i| b.u32_at(12 + 4 * i)),
        noise: core::array::from_fn(|i| b.u16_at(28 + 2 * i).cast_signed()),
        bytes,
    })
}
impl<'a> Entry<'a> {
    /// Known report sequences. Other codes have opaque bodies available
    /// from [`Entry::bytes`].
    pub fn reports(self) -> impl Iterator<Item = Report<'a>> + 'a {
        let mut b = if matches!(self.reason, Reason::Other(_)) {
            &[][..]
        } else {
            self.bytes
        };
        core::iter::from_fn(move || report(&mut b).ok())
    }
}
/// A report within a single PHY event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Report<'a> {
    /// Search FFT report.
    Fft(Fft<'a>),
    /// DFS pulse summary, both hardware words.
    Pulse([u32; 2]),
    /// Spectral summary.
    Summary(&'a [u8]),
    /// Target-specific extension.
    Other(u8, &'a [u8]),
}
fn report<'a>(data: &mut &'a [u8]) -> Result<Report<'a>> {
    let b = *data;
    let rest = b.get(4..).ok_or(PROTOCOL)?;
    if b[3] != 0xbb {
        return Err(PROTOCOL);
    }
    let (body, tail) = rest
        .split_at_checked(usize::from(b.u16_at(0)))
        .ok_or(PROTOCOL)?;
    *data = tail;
    Ok(match b[2] {
        0xfb => Report::Fft(Fft::parse(body)?),
        0xf8 => {
            if body.len() < 8 {
                return Err(PROTOCOL);
            }
            Report::Pulse([body.u32_at(0), body.u32_at(4)])
        }
        0xf9 => Report::Summary(body),
        other => Report::Other(other, body),
    })
}
/// SEARCH_FFT_REPORT with a signed 12-bit peak index. Summary-only
/// reports may have no bins.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fft<'a> {
    /// Total gain in dB.
    pub gain: u16,
    /// Base power in dB.
    pub base: u16,
    /// Selected RF chain.
    pub chain: u8,
    /// Peak bin relative to DC.
    pub peak: i16,
    /// Relative power in dB.
    pub relative: u8,
    /// Average power in dB.
    pub average: u8,
    /// Peak magnitude.
    pub magnitude: u16,
    /// Number of strong bins.
    pub strong: u8,
    /// Unmodified FFT bins.
    pub bins: &'a [u8],
}
impl<'a> Fft<'a> {
    fn parse(b: &'a [u8]) -> Result<Self> {
        let bins = b.get(8..).ok_or(PROTOCOL)?;
        let low = b.u32_at(0);
        let high = b.u32_at(4);
        Ok(Self {
            gain: (low >> 23) as u16,
            base: (low >> 14 & 0x1ff) as u16,
            chain: (low >> 12 & 3) as u8,
            peak: ((low as u16) << 4).cast_signed() >> 4,
            relative: (high >> 26) as u8,
            average: (high >> 18) as u8,
            magnitude: (high >> 8 & 0x3ff) as u16,
            strong: high as u8,
            bins,
        })
    }
    /// Peak magnitude right shift if a corresponding bin exists.
    #[must_use]
    pub fn exponent(self) -> Option<u8> {
        let index = (self.bins.len() / 2).checked_add_signed(isize::from(self.peak))?;
        let value = *self.bins.get(index)?;
        (0..=8).find(|&shift| self.magnitude >> shift == u16::from(value))
    }
    /// Encode Linux's packed big-endian fft_sample_ath10k format.
    /// Includes a three-byte TLV prefix. DC is interpolated from its
    /// neighbors, leaving the original report unchanged.
    pub fn sample(self, entry: &Entry<'_>, tsf: u64, dst: &mut [u8]) -> Result<usize> {
        let bins = self.bins.len();
        if !matches!(bins, 64 | 128 | 256) || entry.width == 80 && bins == 64 || self.chain >= 4 {
            return Err(PROTOCOL);
        }
        let out = dst.get_mut(..29 + bins).ok_or(Invalid::Space)?;
        out[0] = 3;
        out[1..3].copy_from_slice(&(26 + bins as u16).to_be_bytes());
        out[3] = match entry.width {
            20 => 22,
            40 => 44,
            80 => 88,
            n => n,
        };
        let noise = entry.noise[usize::from(self.chain)].cast_unsigned();
        for (dst, word) in out[4..16].as_chunks_mut::<2>().0.iter_mut().zip([
            entry.centers[0],
            entry.centers[1],
            noise,
            self.magnitude,
            self.gain,
            self.base,
        ]) {
            *dst = word.to_be_bytes();
        }
        out[16..24].copy_from_slice(&tsf.to_be_bytes());
        out[24..29].copy_from_slice(&[
            self.peak.to_le_bytes()[0],
            entry.rssi,
            self.relative,
            self.average,
            self.exponent().unwrap_or(0),
        ]);
        out[29..].copy_from_slice(self.bins);
        let mid = 29 + bins / 2;
        out[mid] = u8::midpoint(out[mid - 1], out[mid + 1]);
        Ok(out.len())
    }
}
