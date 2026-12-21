//! Display changes intended for the host's SSC service.
//! linux: oplus_ssc_interact.c, ssc_interactive_set_dc_mode,
//! ssc_interactive_set_brightness and struct fifo_frame.
use crate::{Error, Invalid, Result, Unsupported};
/// Panel state change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Frame {
    /// Dimming control.
    DcMode(u16),
    /// Quantized backlight level.
    Brightness(u16),
}

impl Frame {
    /// Four-byte C ABI with explicit alignment padding.
    pub const fn encode(self) -> [u8; 4] {
        let (tag, value) = match self {
            Self::DcMode(v) => (1, v),
            Self::Brightness(v) => (2, v),
        };
        let [lo, hi] = value.to_le_bytes();
        [tag, 0, lo, hi]
    }
    /// Read one complete frame. Ignore the unused pad byte.
    pub fn parse(bytes: &[u8]) -> Result<Self> {
        let &[tag, _, lo, hi] = bytes else {
            return Err(Error::Invalid(Invalid::Frame));
        };
        let v = u16::from_le_bytes([lo, hi]);
        match tag {
            1 => Ok(Self::DcMode(v)),
            2 => Ok(Self::Brightness(v)),
            other => Err(Error::Unsupported(Unsupported::Panel(other))),
        }
    }
}
/// Panel-specific operating points, supplied externally.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Bands {
    edges: [u16; 3],
    high: u16,
    maximum: u16,
}
impl Bands {
    /// Require strictly increasing positive low-brightness edges, followed
    /// by a hold band up to the high-brightness switching threshold.
    pub const fn new(edges: [u16; 3], high: u16, maximum: u16) -> Result<Self> {
        let [a, b, c] = edges;
        if a == 0 || a >= b || b >= c || c > high || high > maximum {
            return Err(Error::Invalid(Invalid::Bands));
        }
        Ok(Self {
            edges,
            high,
            maximum,
        })
    }
    /// Return None in the hold band. Keep the last acknowledged value there.
    pub const fn quantize(self, value: u16) -> Option<u16> {
        let [a, b, c] = self.edges;
        if value < a {
            Some(a - 1)
        } else if value < b {
            Some(b - 1)
        } else if value < c {
            Some(c - 1)
        } else if value < self.high {
            None
        } else {
            Some(self.maximum)
        }
    }
}
/// Host-side panel state. Only commit a change once the receiving
/// service accepts it so backpressure cannot silently drop a transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Panel {
    bands: Bands,
    mode: Option<u16>,
    brightness: Option<u16>,
}
impl Panel {
    /// Start with unknown service state.
    pub const fn new(bands: Bands) -> Self {
        Self {
            bands,
            mode: None,
            brightness: None,
        }
    }
    /// Offer a dimming update if it changed.
    pub fn mode(self, value: u16) -> Option<Frame> {
        (self.mode != Some(value)).then_some(Frame::DcMode(value))
    }
    /// Offer a quantized brightness update if it changed.
    pub fn brightness(self, value: u16) -> Option<Frame> {
        let level = self.bands.quantize(value)?;
        (self.brightness != Some(level)).then_some(Frame::Brightness(level))
    }
    /// Forget deduplication state when the receiving service goes away.
    /// Return the last acknowledged mode and quantized brightness for
    /// optional replay. The brightness is useful if the current panel
    /// level lies in the hold band. Discard any queued acknowledgments
    /// from the retired connection before accepting new frames.
    pub fn invalidate(&mut self) -> [Option<Frame>; 2] {
        [
            self.mode.take().map(Frame::DcMode),
            self.brightness.take().map(Frame::Brightness),
        ]
    }
    /// Commit the frame accepted by the receiving service.
    pub const fn accepted(&mut self, frame: Frame) {
        match frame {
            Frame::DcMode(value) => self.mode = Some(value),
            Frame::Brightness(level) => self.brightness = Some(level),
        }
    }
}
