//! Deterministic register-derived sensor payloads and wire framing.
use csi2::{
    PackingError, Raw,
    frame::{self, Layout},
};
/// Native register values of the shorter integration in a paired frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Secondary {
    /// Integration in double-line units.
    pub coarse: u16,
    /// Native analogue gain field.
    pub analog: u16,
    /// Native digital gain field.
    pub digital: u16,
}

/// Sensor register state sampled on a generated frame edge.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Frame {
    /// Modulo-255 frame number.
    pub counter: u8,
    /// Active pixels.
    pub width: u16,
    /// Active rows.
    pub height: u16,
    /// Programmed frame length.
    pub lines: u16,
    /// Primary exposure register.
    pub coarse: u16,
    /// Coarse-integration exponent.
    pub shift: u8,
    /// Status of hardware frame extension.
    pub auto_extend: bool,
    /// Short exposure bank when staggered readout is enabled.
    pub secondary: Option<Secondary>,
    /// Native analogue gain field.
    pub analog: u16,
    /// Native digital field or residual.
    pub digital: u16,
    /// Horizontal then vertical mirror bits.
    pub orientation: u8,
    /// Test generator number.
    pub pattern: u8,
}

/// Source image or packet layout error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransmitError {
    /// Packet layout, channel or destination error.
    Packet(frame::Error),
    /// Unsupported precision or row dimensions.
    Samples(PackingError),
}

impl Frame {
    /// Emit one complete primary stream with hardware-format headers and
    /// checksums. The virtual channel, link and optional line markers are
    /// selected externally. Geometry must match the active sensor registers.
    pub fn transmit(
        self,
        layout: Layout,
        number: u16,
        dst: &mut [u8],
    ) -> Result<usize, TransmitError> {
        let size = layout.encoded_bytes().map_err(TransmitError::Packet)?;
        if size > dst.len() {
            return Err(TransmitError::Packet(frame::Error::Length));
        }
        let raw = layout
            .id
            .dt()
            .raw()
            .ok_or(TransmitError::Samples(PackingError::Unsupported))?;
        let payload = self.payload(layout, raw)?;
        layout
            .write(number, &payload, dst)
            .map_err(TransmitError::Packet)
    }

    /// Generate two interleaved RAW10 outputs. The second image's test
    /// ramp starts 128 codes later to expose accidental route swaps. A
    /// staggered frame uses another channel. Phase pixels share the
    /// primary channel and use DT 0x30. No optics are simulated.
    pub fn transmit_pair(
        self,
        plan: &frame::Multiplex<2>,
        number: u16,
        dst: &mut [u8],
    ) -> Result<usize, TransmitError> {
        if plan.encoded_bytes() > dst.len() {
            return Err(TransmitError::Packet(frame::Error::Length));
        }
        let [main, aux] = *plan.streams();
        let depth = Raw::Bits10;
        let mut second = self;
        second.counter = second.counter.wrapping_add(128);
        if main.id.dt() != depth.dt() {
            return Err(TransmitError::Packet(frame::Error::DataType));
        }
        if self.secondary.is_some() {
            if aux.id.dt() != depth.dt() || aux.id.vc() == main.id.vc() {
                return Err(TransmitError::Packet(frame::Error::DataType));
            }
        } else {
            if aux.id.dt().bits() != 0x30 || aux.id.vc() != main.id.vc() {
                return Err(TransmitError::Packet(frame::Error::DataType));
            }
            second.height = aux.rows;
            if u32::from(second.height) * 2 == u32::from(self.height)
                && self.width.is_multiple_of(2)
            {
                second.width = self.width / 2;
            } else if u32::from(second.height) * 4 != u32::from(self.height) {
                return Err(TransmitError::Samples(PackingError::Length));
            }
        }
        let a = self.payload(main, depth)?;
        let b = second.payload(aux, depth)?;
        plan.write(number, [&a, &b], dst)
            .map_err(TransmitError::Packet)
    }

    fn payload(self, layout: Layout, raw: Raw) -> Result<Vec<u8>, TransmitError> {
        if layout.rows != self.height
            || raw.word_count(u32::from(self.width)) != Some(layout.word_count)
        {
            return Err(TransmitError::Samples(PackingError::Length));
        }
        let mut payload = vec![0; layout.payload_bytes()];
        self.raster(layout, raw, 0, 0, &mut payload)
            .map_err(TransmitError::Samples)?;
        Ok(payload)
    }

    /// Generate the primary payload for [frame::Multiplex::write].
    /// Place the active pixels at the requested column and row.
    /// Transport margins contain zero samples. The caller supplies
    /// auxiliary exposures, phase data and embedded bytes separately.
    /// Provide exactly [Layout::payload_bytes] bytes.
    pub fn window(
        self,
        layout: Layout,
        left: u16,
        top: u16,
        payload: &mut [u8],
    ) -> Result<(), TransmitError> {
        layout.encoded_bytes().map_err(TransmitError::Packet)?;
        let depth = layout
            .id
            .dt()
            .raw()
            .ok_or(TransmitError::Packet(frame::Error::DataType))?;
        self.raster(layout, depth, left, top, payload)
            .map_err(TransmitError::Samples)
    }

    fn raster(
        self,
        layout: Layout,
        depth: Raw,
        left: u16,
        top: u16,
        payload: &mut [u8],
    ) -> Result<(), PackingError> {
        let width = depth
            .pixels(layout.word_count)
            .ok_or(PackingError::Length)?;
        if depth.bits() > 16 {
            return Err(PackingError::Unsupported);
        }
        if payload.len() != layout.payload_bytes()
            || self.width == 0
            || self.height == 0
            || u32::from(left) + u32::from(self.width) > width
            || u32::from(top) + u32::from(self.height) > u32::from(layout.rows)
        {
            return Err(PackingError::Length);
        }
        let mut samples = vec![0; width as usize];
        let start = usize::from(left);
        let active = start..start + usize::from(self.width);
        payload.fill(0);
        let rows = payload.chunks_exact_mut(usize::from(layout.word_count));
        for (line, row) in (0..self.height).zip(rows.skip(usize::from(top))) {
            self.samples(depth, line, &mut samples[active.clone()])?;
            depth.pack_wire(&samples, row)?;
        }
        Ok(())
    }

    /// Generate one deterministic row. The sample source models row and
    /// column order and test selection. No optical response is simulated.
    pub fn row(
        self,
        depth: Raw,
        line: u16,
        samples: &mut [u16],
        bytes: &mut [u8],
    ) -> Result<(), PackingError> {
        self.samples(depth, line, samples)?;
        depth.pack_wire(samples, bytes)
    }

    fn samples(self, depth: Raw, line: u16, samples: &mut [u16]) -> Result<(), PackingError> {
        if line >= self.height || samples.len() != usize::from(self.width) {
            return Err(PackingError::Length);
        }
        if !matches!(
            depth,
            Raw::Bits6
                | Raw::Bits7
                | Raw::Bits8
                | Raw::Bits10
                | Raw::Bits12
                | Raw::Bits14
                | Raw::Bits16
        ) {
            return Err(PackingError::Unsupported);
        }
        let max = u16::MAX >> (16 - depth.bits());
        let y = if self.orientation & 2 != 0 {
            self.height - 1 - line
        } else {
            line
        };
        for (i, out) in samples.iter_mut().enumerate() {
            let x = if self.orientation & 1 != 0 {
                self.width - 1 - i as u16
            } else {
                i as u16
            };
            *out = match self.pattern {
                0 => {
                    x.wrapping_add(y.wrapping_mul(3))
                        .wrapping_add(u16::from(self.counter))
                        & max
                }
                1 => max,
                _ => {
                    if x & 16 != 0 {
                        max
                    } else {
                        0
                    }
                }
            };
        }
        Ok(())
    }
}
