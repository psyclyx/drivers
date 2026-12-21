//! CSI-2 multiplexed output on one lane group.
//!
//! Frame markers identify a virtual channel. All data types on the
//! channel share that boundary. At most one of the streams on each
//! virtual channel can generate the optional line marker sequence.
use super::{DataType, Error, Layout};

/// A checked set of simultaneous uniform streams. The first occurrence
/// of each virtual channel determines frame marker order. Each stream
/// has its own data type, row count and payload size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Multiplex<const N: usize> {
    streams: [Layout; N],
    size: usize,
    height: u16,
    channels: u32,
}

impl<const N: usize> Multiplex<N> {
    /// Reject duplicate filters, conflicting marker sources, mismatched
    /// physical lanes or a shape too large for an addressable byte slice.
    pub fn new(streams: [Layout; N]) -> Result<Self, Error> {
        let lanes = streams.first().ok_or(Error::Length)?.lanes;
        let mut size = 0usize;
        let mut height = 0;
        let mut channels = 0;
        let mut markers = 0;
        for (index, stream) in streams.iter().enumerate() {
            if stream.lanes != lanes {
                return Err(Error::Lanes);
            }
            let mut bytes = stream.encoded_bytes()?;
            let mask = 1u32 << stream.id.vc();
            if channels & mask != 0 {
                if streams[..index].iter().any(|other| other.id == stream.id)
                    || stream.markers && markers & mask != 0
                {
                    return Err(Error::Ambiguous);
                }
                bytes -= 2 * lanes.header_bytes();
            }
            if stream.markers {
                markers |= mask;
            }
            channels |= mask;
            size = size.checked_add(bytes).ok_or(Error::Length)?;
            height = height.max(stream.rows);
        }
        Ok(Self {
            streams,
            size,
            height,
            channels,
        })
    }
    /// Layouts in stream order.
    #[must_use]
    pub const fn streams(&self) -> &[Layout; N] {
        &self.streams
    }
    /// One bit per active virtual channel.
    #[must_use]
    pub const fn channels(&self) -> u32 {
        self.channels
    }
    /// Complete byte count, including each virtual channel's FS/FE once.
    #[must_use]
    pub const fn encoded_bytes(&self) -> usize {
        self.size
    }
    /// Minimum link capacity in bits per second for this packet group.
    /// The caller supplies the frequency advancing the frame counter and
    /// the number of its periods in one frame. Add PHY timing separately.
    #[must_use]
    pub fn payload_rate(&self, clock_hz: u32, cycles: u64) -> Option<u64> {
        if cycles == 0 || clock_hz == 0 {
            return None;
        }
        let bits = self.size as u128 * 8 * u128::from(clock_hz);
        u64::try_from(bits.div_ceil(u128::from(cycles))).ok()
    }
    /// Open one frame on each channel. Use the returned encoder to
    /// choose row interleaving. The caller must discard unfinished data.
    pub fn start<'p, 'b>(
        &'p self,
        number: u16,
        dst: &'b mut [u8],
    ) -> Result<Encoder<'p, 'b, N>, Error> {
        let out = dst.get_mut(..self.size).ok_or(Error::Length)?;
        let cursor = self.boundary(number, DataType::FS, out)?;
        Ok(Encoder {
            plan: self,
            number,
            out,
            cursor,
            rows: [0; N],
        })
    }
    fn boundary(&self, number: u16, kind: DataType, dst: &mut [u8]) -> Result<usize, Error> {
        let mut remaining = self.channels;
        let mut cursor = 0;
        for stream in &self.streams {
            let mask = 1u32 << stream.id.vc();
            if remaining & mask != 0 {
                cursor += stream.marker(kind, number, &mut dst[cursor..])?;
                remaining &= !mask;
            }
        }
        Ok(cursor)
    }
    /// Emit one complete group with a common frame number. Distribute
    /// shorter streams proportionally across the longest, resolving
    /// simultaneous packets in stream order. All length checks precede
    /// output. Bytes beyond the encoded group are untouched.
    pub fn write(&self, number: u16, payloads: [&[u8]; N], dst: &mut [u8]) -> Result<usize, Error> {
        for (layout, data) in self.streams.iter().zip(payloads) {
            if layout.payload_bytes() != data.len() {
                return Err(Error::Length);
            }
        }
        let mut encoder = self.start(number, dst)?;
        let mut phase = [0; N];
        for _ in 0..self.height {
            for (i, stream) in self.streams.iter().enumerate() {
                let (next, ready) = due(phase[i], stream.rows, self.height);
                phase[i] = next;
                if ready {
                    let len = usize::from(stream.word_count);
                    let at = usize::from(encoder.rows[i]) * len;
                    encoder.row(i, &payloads[i][at..at + len])?;
                }
            }
        }
        encoder.finish()
    }
}

// One tick of a rational line divider. The residual remains below
// height, including when both inputs reach the maximum 16-bit count.
pub(crate) const fn due(phase: u16, rows: u16, height: u16) -> (u16, bool) {
    let sum = phase as u32 + rows as u32;
    if sum >= height as u32 {
        ((sum - height as u32) as u16, true)
    } else {
        (sum as u16, false)
    }
}

/// Borrowed destination with one progress counter per stream. Call
/// [Self::finish] after the last row. Errors before a row write leave
/// earlier rows intact so the caller may retry that row.
pub struct Encoder<'p, 'b, const N: usize> {
    plan: &'p Multiplex<N>,
    number: u16,
    out: &'b mut [u8],
    cursor: usize,
    rows: [u16; N],
}

impl<const N: usize> Encoder<'_, '_, N> {
    /// Committed payload rows per stream.
    #[must_use]
    pub const fn rows(&self) -> &[u16; N] {
        &self.rows
    }
    /// Append one packed line, including optional line markers.
    pub fn row(&mut self, index: usize, payload: &[u8]) -> Result<(), Error> {
        let layout = self.plan.streams.get(index).ok_or(Error::Length)?;
        if payload.len() != usize::from(layout.word_count) {
            return Err(Error::WordCount);
        }
        if self.rows[index] >= layout.rows {
            return Err(Error::Length);
        }
        let n = self.rows[index] + 1;
        self.cursor += layout.row(n, payload, &mut self.out[self.cursor..])?;
        self.rows[index] = n;
        Ok(())
    }
    /// Check completeness and emit one FE per virtual channel.
    pub fn finish(mut self) -> Result<usize, Error> {
        if self
            .plan
            .streams
            .iter()
            .zip(self.rows)
            .any(|(layout, rows)| layout.rows != rows)
        {
            return Err(Error::Incomplete);
        }
        self.cursor +=
            self.plan
                .boundary(self.number, DataType::FE, &mut self.out[self.cursor..])?;
        Ok(self.cursor)
    }
}
