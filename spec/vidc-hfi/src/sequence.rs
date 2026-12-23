//! Variable-sized session metadata and sequence-change events.
use crate::{Buffer, Error, Result, property as p};
/// One eight-word firmware memory requirement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Requirement {
    /// Buffer type.
    pub kind: Buffer,
    /// Size per allocation.
    pub bytes: u32,
    /// Address-space reservation per allocation.
    pub region: u32,
    /// Firmware minimum count.
    pub minimum: u32,
    /// Minimum count required of the client.
    pub host: u32,
    /// Negotiated allocation count.
    pub actual: u32,
    /// Physical contiguity requested.
    pub contiguous: bool,
    /// Alignment in bytes.
    pub alignment: u32,
}
/// Decoded-picture buffer limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Dpb {
    /// Maximum picture count.
    pub maximum: u32,
    /// Reference picture count.
    pub references: u32,
    /// Maximum decoded pictures retained.
    pub buffering: u32,
    /// Maximum reordered frames.
    pub reorder: u32,
    /// Firmware minimum buffer count.
    pub minimum: u32,
}
/// Information present in a sequence-change notification.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Sequence {
    /// Firmware reports enough buffers for the changed sequence.
    pub sufficient: bool,
    /// Coded width and height.
    pub size: Option<[u32; 2]>,
    /// Profile and level.
    pub profile: Option<[u32; 2]>,
    /// Luma and chroma depths in bits.
    pub depth: Option<[u8; 2]>,
    /// Progressive-only stream.
    pub progressive: Option<bool>,
    /// Colour space.
    pub colour: Option<u32>,
    /// Entropy mode.
    pub entropy: Option<u32>,
    /// Updated buffer requirement.
    pub requirements: Option<Requirement>,
    /// Left, top, width, height.
    pub crop: Option<[u32; 4]>,
    /// DPB information.
    pub dpb: Option<Dpb>,
}

impl Requirement {
    /// Check and parse an individual buffer requirement.
    pub fn parse(words: &[u32]) -> Result<Self> {
        let &[
            kind,
            bytes,
            region,
            minimum,
            host,
            actual,
            contiguous,
            alignment,
        ] = words
        else {
            return Err(Error::Length);
        };
        if contiguous > 1 {
            return Err(Error::Value);
        }
        Ok(Self {
            kind: Buffer::from_raw(kind).ok_or(Error::Unknown)?,
            bytes,
            region,
            minimum,
            host,
            actual,
            contiguous: contiguous != 0,
            alignment,
        })
    }
    /// Highest advertised count.
    pub fn count(self) -> u32 {
        self.minimum.max(self.host).max(self.actual)
    }
}
/// Validated list of distinct memory requirements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Requirements<'a>(&'a [u32]);
impl<'a> Requirements<'a> {
    /// Reject truncation and ambiguous duplicate entries.
    pub fn parse(data: &'a [u32]) -> Result<Self> {
        if data.is_empty() || !data.len().is_multiple_of(8) {
            return Err(Error::Length);
        }
        let mut mask = 0u32;
        for words in data.as_chunks::<8>().0 {
            let bit = 1 << Requirement::parse(words)?.kind as u32;
            if mask & bit != 0 {
                return Err(Error::Duplicate);
            }
            mask |= bit;
        }
        Ok(Self(data))
    }
    /// Entries in wire order.
    pub fn entries(self) -> impl Iterator<Item = Requirement> + 'a {
        self.0
            .as_chunks::<8>()
            .0
            .iter()
            .filter_map(|words| Requirement::parse(words).ok())
    }
}
fn depth(raw: u32) -> Result<u8> {
    match raw {
        0 => Ok(8),
        1 => Ok(9),
        2 => Ok(10),
        _ => Err(Error::Value),
    }
}
fn insert<T>(slot: &mut Option<T>, value: T) -> Result<()> {
    if slot.replace(value).is_some() {
        return Err(Error::Duplicate);
    }
    Ok(())
}
impl Sequence {
    /// Decode the two event data fields and following property list.
    /// HFI carries no per-property length. Stop on an unknown key.
    pub fn parse(reason: u32, count: u32, mut words: &[u32]) -> Result<Self> {
        let sufficient = match reason {
            0x0100_0001 => true,
            0x0100_0002 => false,
            _ => return Err(Error::Value),
        };
        let mut result = Self {
            sufficient,
            ..Self::default()
        };
        for _ in 0..count {
            let (&key, tail) = words.split_first().ok_or(Error::Length)?;
            let n = match key {
                p::PARAM_FRAME_SIZE => 3,
                p::PARAM_PROFILE_LEVEL_CURRENT | p::PARAM_VDEC_PIXEL_BITDEPTH => 2,
                p::PARAM_VDEC_PIC_STRUCT | p::PARAM_VDEC_COLOUR_SPACE | p::CONFIG_VDEC_ENTROPY => 1,
                p::CONFIG_BUFFER_REQUIREMENTS => 8,
                p::INPUT_CROP => 7,
                p::PARAM_VDEC_DPB_COUNTS => 5,
                _ => return Err(Error::Unknown),
            };
            let (v, rest) = tail.split_at_checked(n).ok_or(Error::Length)?;
            match key {
                p::PARAM_FRAME_SIZE => insert(&mut result.size, [v[1], v[2]])?,
                p::PARAM_PROFILE_LEVEL_CURRENT => insert(&mut result.profile, [v[0], v[1]])?,
                p::PARAM_VDEC_PIXEL_BITDEPTH => insert(
                    &mut result.depth,
                    [depth(v[1] & 0xffff)?, depth(v[1] >> 16)?],
                )?,
                p::PARAM_VDEC_PIC_STRUCT => insert(&mut result.progressive, v[0] != 0)?,
                p::PARAM_VDEC_COLOUR_SPACE => insert(&mut result.colour, v[0])?,
                p::CONFIG_VDEC_ENTROPY => insert(&mut result.entropy, v[0])?,
                // Firmware on SM4350 names no buffer here and fills in only
                // a count, which the DPB limits repeat. Linux skips all.
                p::CONFIG_BUFFER_REQUIREMENTS if v[0] == 0 => {}
                p::CONFIG_BUFFER_REQUIREMENTS => {
                    insert(&mut result.requirements, Requirement::parse(v)?)?;
                }
                p::INPUT_CROP => insert(&mut result.crop, [v[3], v[4], v[5], v[6]])?,
                p::PARAM_VDEC_DPB_COUNTS => insert(
                    &mut result.dpb,
                    Dpb {
                        maximum: v[0],
                        references: v[1],
                        buffering: v[2],
                        reorder: v[3],
                        minimum: v[4],
                    },
                )?,
                _ => return Err(Error::Unknown),
            }
            words = rest;
        }
        // The C structure ends in an array of one word, which some firmware
        // counts on top of the list.
        if !matches!(words, [] | [0]) {
            return Err(Error::Length);
        }
        Ok(result)
    }
}
