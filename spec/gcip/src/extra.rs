//! Optional UCI object for the runtime, timeout and inter-IP fences.
//!
//! linux: gxp-uci.c gxp_uci_additional_info_fill_root and
//! gxp_uci_allocate_additional_info. Each array ends on a 16-byte
//! boundary. Offsets are relative to the root immediately after the
//! version header.
use crate::{Error, Result};
use hw::ByteSource;

/// Version header followed by the fixed v0 root.
pub const PREFIX: usize = 80;
/// Maximum number of input fences including a merged software fence.
pub const INPUTS: usize = 5;
/// Maximum number of output fences.
pub const OUTPUTS: usize = 4;
/// Maximum number of intermediate fences per direction.
pub const INTERMEDIATE: usize = 2;

const ROOT: usize = 16;
const FIELDS: [usize; 7] = [4, 12, 24, 32, 40, 48, 56];
const STRIDES: [usize; 7] = [2, 2, 1, 4, 2, 4, 2];

/// A runtime handle paired with its inter-IP fence identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Intermediate {
    /// Handle known to the runtime.
    pub handle: u32,
    /// Hardware fence table index.
    pub id: u16,
}

/// Input for one version-zero supplementary object.
#[derive(Clone, Copy, Debug, Default)]
pub struct Additional<'a> {
    /// Dependencies that must signal before the command.
    pub inputs: &'a [u16],
    /// Fences signalled by this command.
    pub outputs: &'a [u16],
    /// Per-command execution time limit.
    pub timeout_ms: u32,
    /// Optional runtime data, copied as provided.
    pub runtime: &'a [u8],
    /// Intermediate dependencies.
    pub mid_inputs: &'a [Intermediate],
    /// Intermediate completions.
    pub mid_outputs: &'a [Intermediate],
}

/// Checked offset and size plan for the supplementary object.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    start: [usize; 7],
    count: [usize; 7],
    size: u16,
    timeout: u32,
}

impl Layout {
    fn new(count: [usize; 7], timeout: u32) -> Result<Self> {
        if count[0] > INPUTS
            || count[1] > OUTPUTS
            || count[3] > INTERMEDIATE
            || count[5] > INTERMEDIATE
            || count[3] != count[4]
            || count[5] != count[6]
            || count[2] > usize::from(u16::MAX)
        {
            return Err(Error::Size);
        }
        let mut pos = PREFIX;
        let mut start = [0; 7];
        for i in 0..7 {
            let len = count[i] * STRIDES[i];
            pos = (pos + len + 15) & !15;
            start[i] = pos - len;
        }
        Ok(Self {
            start,
            count,
            size: u16::try_from(pos).map_err(|_| Error::Size)?,
            timeout,
        })
    }
    /// Total bytes including all padding.
    #[inline]
    pub const fn bytes(self) -> u16 {
        self.size
    }
    fn header(self) -> [u8; PREFIX] {
        let mut b = [0; PREFIX];
        b[8..16].copy_from_slice(&(ROOT as u64).to_le_bytes());
        b[ROOT..ROOT + 4].copy_from_slice(&((PREFIX - ROOT) as u32).to_le_bytes());
        b[ROOT + 20..ROOT + 24].copy_from_slice(&self.timeout.to_le_bytes());
        for (i, f) in FIELDS.into_iter().enumerate() {
            let offset = ROOT + f;
            b[offset..offset + 4].copy_from_slice(&((self.start[i] - ROOT) as u32).to_le_bytes());
            b[offset + 4..offset + 8].copy_from_slice(&(self.count[i] as u32).to_le_bytes());
        }
        b
    }
}

impl Additional<'_> {
    /// Validate all counts and compute the required DMA extent.
    #[inline]
    pub fn layout(self) -> Result<Layout> {
        let m = self.mid_inputs.len();
        let n = self.mid_outputs.len();
        Layout::new(
            [
                self.inputs.len(),
                self.outputs.len(),
                self.runtime.len(),
                m,
                m,
                n,
                n,
            ],
            self.timeout_ms,
        )
    }
    /// Emit contiguous bytes in increasing offset order, including
    /// zero padding. This permits direct output into DMA memory.
    /// Errors leave the destination untouched.
    pub fn emit(self, available: usize, mut put: impl FnMut(usize, &[u8])) -> Result<u16> {
        let l = self.layout()?;
        if available < usize::from(l.size) {
            return Err(Error::Space);
        }
        put(0, &l.header());
        let mut pos = PREFIX;
        for (i, start) in l.start.into_iter().enumerate() {
            if pos != start {
                put(pos, &[0; 16][..start - pos]);
            }
            match i {
                0 | 1 => {
                    let ids = if i == 0 { self.inputs } else { self.outputs };
                    for (j, id) in ids.iter().enumerate() {
                        put(start + 2 * j, &id.to_le_bytes());
                    }
                }
                2 => {
                    if !self.runtime.is_empty() {
                        put(start, self.runtime);
                    }
                }
                _ => {
                    let mid = if i <= 4 {
                        self.mid_inputs
                    } else {
                        self.mid_outputs
                    };
                    for (j, pair) in mid.iter().enumerate() {
                        if i & 1 != 0 {
                            put(start + 4 * j, &pair.handle.to_le_bytes());
                        } else {
                            put(start + 2 * j, &pair.id.to_le_bytes());
                        }
                    }
                }
            }
            pos = start + l.count[i] * STRIDES[i];
        }
        Ok(l.size)
    }
    /// Serialize into a slice and return the encoded extent.
    #[inline]
    pub fn write(self, out: &mut [u8]) -> Result<u16> {
        self.emit(out.len(), |offset, bytes| {
            out[offset..offset + bytes.len()].copy_from_slice(bytes);
        })
    }
}

/// Borrowed view of a canonical v0 object.
#[derive(Clone, Copy, Debug)]
pub struct View<'a> {
    layout: Layout,
    data: &'a [u8],
}
impl<'a> View<'a> {
    /// Check the root, all offsets, list sizes and the exact extent.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let prefix = data.first_chunk::<PREFIX>().ok_or(Error::Length)?;
        let count = FIELDS.map(|f| prefix.u32_at(ROOT + f + 4) as usize);
        let layout = Layout::new(count, prefix.u32_at(ROOT + 20))?;
        if data.len() != usize::from(layout.bytes()) {
            return Err(Error::Length);
        }
        if prefix != &layout.header() {
            return Err(Error::Header);
        }
        Ok(Self { layout, data })
    }
    /// Per-command timeout in milliseconds.
    #[inline]
    pub const fn timeout_ms(self) -> u32 {
        self.layout.timeout
    }
    fn array(self, i: usize) -> &'a [u8] {
        let start = self.layout.start[i];
        &self.data[start..start + self.layout.count[i] * STRIDES[i]]
    }
    /// Input fence table indices.
    pub fn inputs(self) -> impl ExactSizeIterator<Item = u16> + 'a {
        self.ids(0)
    }
    /// Output fence table indices.
    pub fn outputs(self) -> impl ExactSizeIterator<Item = u16> + 'a {
        self.ids(1)
    }
    fn ids(self, i: usize) -> impl ExactSizeIterator<Item = u16> + 'a {
        self.array(i)
            .as_chunks::<2>()
            .0
            .iter()
            .copied()
            .map(u16::from_le_bytes)
    }
    /// Runtime-specific bytes.
    #[inline]
    pub fn runtime(self) -> &'a [u8] {
        self.array(2)
    }
    fn mid(self, i: usize) -> impl ExactSizeIterator<Item = Intermediate> + 'a {
        self.array(i)
            .as_chunks::<4>()
            .0
            .iter()
            .zip(self.ids(i + 1))
            .map(|(h, id)| Intermediate {
                handle: u32::from_le_bytes(*h),
                id,
            })
    }
    /// Intermediate input fences.
    pub fn mid_inputs(self) -> impl ExactSizeIterator<Item = Intermediate> + 'a {
        self.mid(3)
    }
    /// Intermediate output fences.
    pub fn mid_outputs(self) -> impl ExactSizeIterator<Item = Intermediate> + 'a {
        self.mid(5)
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(8)]
fn layout_ends_on_boundaries() {
    let a = usize::from(kani::any::<u8>());
    let b = usize::from(kani::any::<u8>());
    let c = usize::from(kani::any::<u8>());
    let d = usize::from(kani::any::<u8>());
    let n: usize = kani::any();
    if let Ok(l) = Layout::new([a, b, n, c, c, d, d], 0) {
        let mut end = PREFIX;
        for i in 0..7 {
            assert!(l.start[i] >= end && l.start[i] - end < 16);
            end = l.start[i] + l.count[i] * STRIDES[i];
            assert_eq!(end % 16, 0);
        }
        assert_eq!(end, usize::from(l.bytes()));
    }
}
