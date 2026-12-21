//! Caller-supplied capture surfaces and pointer bindings.
use super::{Pointer, Port, Status};
use crate::{Buffer, Direction, Invalid, Result, Span};
use csi2::Raw;
use hw::DmaBuffer;

/// Destination or source mapping including stride padding on every row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Surface {
    /// Byte displacement in the enrolled buffer.
    pub offset: usize,
    /// Byte stride. Must match the trusted format program.
    pub pitch: u32,
    /// Number of rows, including any required padding lines.
    pub rows: u32,
}
impl Surface {
    /// Validate a surface receiving packed CSI-2 RAW rows without format
    /// conversion. Use the programmed memory layout for converted data.
    pub fn packed(offset: usize, pitch: u32, raw: Raw, width: u32, rows: u32) -> Result<Self> {
        Self::strided(
            offset,
            pitch,
            raw.row_bytes(width).ok_or(Invalid::Span)?,
            rows,
        )
    }
    fn strided(offset: usize, pitch: u32, bytes: u32, rows: u32) -> Result<Self> {
        if bytes > pitch {
            return Err(Invalid::Span.into());
        }
        let value = Self {
            offset,
            pitch,
            rows,
        };
        value.bytes()?;
        Ok(value)
    }
    /// Capture one unchanged CSI-2 payload per row. This also applies
    /// to opaque sideband and phase-pixel data without receiver
    /// expansion. Headers, CRCs and C-PHY filler are stripped.
    pub fn packets(offset: usize, pitch: u32, layout: csi2::frame::Layout) -> Result<Self> {
        layout.encoded_bytes().map_err(|_| Invalid::Span)?;
        Self::strided(
            offset,
            pitch,
            u32::from(layout.word_count),
            u32::from(layout.rows),
        )
    }
    /// Extent, checking both multiplication and the final displacement.
    pub fn bytes(self) -> Result<usize> {
        let n = (self.pitch as usize)
            .checked_mul(self.rows as usize)
            .ok_or(Invalid::Span)?;
        if n == 0 || self.offset.checked_add(n).is_none() {
            return Err(Invalid::Span.into());
        }
        Ok(n)
    }
}

/// One full-stride DMA surface on one CSIS_CORE channel.
pub struct Channel<D> {
    pub(super) port: Port,
    pub(super) pointer: Pointer,
    pub(super) buffer: Buffer<D>,
    pub(super) surface: Surface,
    pub(super) span: Span,
    pub(super) status: Status,
}
impl<D: DmaBuffer> Channel<D> {
    /// Check the direction, extent and pointer. No DMA transfer is
    /// started until the complete set is submitted together.
    pub fn new(port: Port, pointer: Pointer, buffer: Buffer<D>, surface: Surface) -> Result<Self> {
        let direction = if port.reads() {
            Direction::ToDevice
        } else {
            Direction::FromDevice
        };
        if buffer.active().is_some()
            || !matches!(buffer.direction(), Direction::Bidirectional)
                && buffer.direction() != direction
        {
            return Err(Invalid::Ownership.into());
        }
        let span = buffer.span(surface.offset, surface.bytes()?)?;
        pointer.encode(span)?;
        Ok(Self {
            port,
            pointer,
            buffer,
            surface,
            span,
            status: Status::default(),
        })
    }
}
impl<D> Channel<D> {
    /// Bound channel.
    #[must_use]
    pub const fn port(&self) -> Port {
        self.port
    }
    /// Full-stride surface.
    #[must_use]
    pub const fn surface(&self) -> Surface {
        self.surface
    }
    /// Effective span after the surface displacement.
    #[must_use]
    pub const fn span(&self) -> Span {
        self.span
    }
    /// Last observed interrupt state.
    #[must_use]
    pub const fn status(&self) -> Status {
        self.status
    }
    /// Take the owned buffer. Quiesce outstanding transfers first.
    pub fn into_buffers(self) -> Buffer<D> {
        self.buffer
    }
    pub(super) fn validate<M: hw::Mmio, const N: usize>(
        &self,
        io: &crate::Controller<'_, M, N>,
    ) -> Result<()> {
        self.pointer.validate(io, self.span)
    }
    pub(super) fn conflicts(&self, other: &Self) -> bool {
        self.port == other.port
            || self.pointer.overlaps(other.pointer)
            || self.span.overlaps(other.span)
    }
}
