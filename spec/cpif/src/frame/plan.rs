//! Fragment widths and counter updates.
use super::{Control, Frame, Header, LAST, Layout, SIT_FRAME, START};
use crate::{Error, Protocol, Result};

/// Last committed counters for one logical channel.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Sequence {
    /// SIT frame number.
    pub frame: u16,
    /// SIT per-channel frame number.
    pub local: u8,
    /// Last fragment group identity.
    pub group: u8,
}
/// A checked message transmission, including all fragment boundaries.
/// Use [`Self::wire_len`] before reserving space. Publish [`Self::after`]
/// only after committing the complete message to its queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    layout: Layout,
    channel: u8,
    before: Sequence,
    after: Sequence,
    bytes: usize,
    stride: usize,
    count: u16,
    wire: usize,
}
impl Plan {
    /// Linux IPC limits. SIT uses 2 KiB including its header. SIPC5
    /// uses the largest 16-bit frame and splits longer messages.
    pub fn ipc(layout: Layout, channel: u8, before: Sequence, bytes: usize) -> Result<Self> {
        let limit = match layout.protocol {
            Protocol::Sit => SIT_FRAME,
            Protocol::Sipc5 => u16::MAX,
        };
        Self::new(layout, channel, before, bytes, limit)
    }
    /// Segment a message at `limit` bytes including the header and
    /// excluding padding. Zero disables segmentation and allows the
    /// extended SIPC5 size for large single frames.
    pub fn new(
        layout: Layout,
        channel: u8,
        before: Sequence,
        bytes: usize,
        limit: u16,
    ) -> Result<Self> {
        if bytes == 0 {
            return Err(Error::Length);
        }
        let sit = layout.protocol == Protocol::Sit;
        let minimum = layout.prefix();
        let multi = limit != 0 && bytes.saturating_add(minimum) > usize::from(limit);
        let stride = if multi {
            let header = if sit { 12 } else { 5 };
            if usize::from(limit) <= header {
                return Err(Error::Length);
            }
            usize::from(limit) - header
        } else {
            bytes
        };
        let count = u16::try_from(bytes.div_ceil(stride)).map_err(|_| Error::Length)?;
        if sit && count > 256 {
            return Err(Error::Length);
        }
        let mut after = before;
        if sit {
            after.frame = after.frame.wrapping_add(count);
            after.local = after.local.wrapping_add(count as u8);
        }
        if multi {
            after.group = before.group.wrapping_add(1) & if sit { 0x3f } else { 0x7f };
        }
        let mut plan = Self {
            layout,
            channel,
            before,
            after,
            bytes,
            stride,
            count,
            wire: 0,
        };
        let first = plan.header(0)?.wire_len();
        let last = plan.header(count - 1)?.wire_len();
        plan.wire = first
            .checked_mul(usize::from(count - 1))
            .and_then(|n| n.checked_add(last))
            .ok_or(Error::Length)?;
        Ok(plan)
    }
    /// Number of wire frames.
    pub const fn count(self) -> u16 {
        self.count
    }
    /// Original body length.
    pub const fn payload_len(self) -> usize {
        self.bytes
    }
    /// Total bytes across all headers, fragments and padding.
    pub const fn wire_len(self) -> usize {
        self.wire
    }
    /// Next sender state after a successful commit.
    pub const fn after(self) -> Sequence {
        self.after
    }
    /// Original body offset of a fragment.
    pub const fn offset(self, index: u16) -> Option<usize> {
        if index >= self.count {
            None
        } else {
            Some(index as usize * self.stride)
        }
    }
    /// Generate the header of a zero-based fragment.
    pub fn header(self, index: u16) -> Result<Header> {
        let start = self.offset(index).ok_or(Error::Fragment)?;
        let length = self.stride.min(self.bytes - start);
        let remaining = self.count - index - 1;
        let control = match self.layout.protocol {
            Protocol::Sit => {
                // Linux keeps START set through intermediate fragments.
                let config = if self.count == 1 {
                    START | LAST
                } else {
                    let flags = if remaining == 0 { LAST } else { START };
                    flags | (u16::from(self.after.group) << 8) | remaining
                };
                Control::Sit {
                    sequence: self.before.frame.wrapping_add(index + 1),
                    local: self.before.local.wrapping_add((index + 1) as u8),
                    config,
                }
            }
            Protocol::Sipc5 if self.count > 1 => Control::Multi {
                id: self.after.group,
                more: remaining != 0,
            },
            Protocol::Sipc5 if length > usize::from(u16::MAX) - 4 => Control::Extended,
            Protocol::Sipc5 => Control::Short,
        };
        Header::new(self.channel, control, self.layout.alignment, length)
    }
    /// View one frame without copying or advancing state.
    pub fn frame(self, index: u16, payload: &[u8]) -> Result<Frame<'_>> {
        if payload.len() != self.bytes {
            return Err(Error::Length);
        }
        let start = self.offset(index).ok_or(Error::Fragment)?;
        let h = self.header(index)?;
        h.frame(&payload[start..start + h.payload_len()])
    }
    /// Encode every fragment into contiguous storage.
    pub fn write(self, payload: &[u8], dst: &mut [u8]) -> Result<usize> {
        if dst.len() < self.wire {
            return Err(Error::Short);
        }
        let mut offset = 0;
        for index in 0..self.count {
            offset += self.frame(index, payload)?.write(&mut dst[offset..])?;
        }
        Ok(offset)
    }
}
