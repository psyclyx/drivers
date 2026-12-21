//! linux: gxp-firmware.c elf_load_segments. Reuse the workspace ELF
//! program reader without applying Qualcomm MDT segment flag semantics.
use crate::{Invalid, Result};
use gcip::image::Region;
use mdt::{Class, Image, PT_LOAD};

/// Placement of one authenticated core segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Section<'a> {
    /// Destination offset inside the caller's core allocation.
    pub offset: usize,
    /// File-backed prefix.
    pub data: &'a [u8],
    /// Total memory extent, with zero-fill following the prefix.
    pub extent: usize,
}

pub(crate) fn placement(
    window: Region,
    address: u64,
    bytes: u32,
    prefix: u64,
) -> Result<Option<usize>> {
    let section = Region::new(address, bytes).map_err(|_| Invalid::Elf)?;
    if prefix == 0 && !window.overlaps(section) {
        return Ok(None);
    }
    if !window.contains(section) || prefix > u64::from(bytes) {
        return Err(Invalid::Elf.into());
    }
    Ok(Some((section.start() - window.start()) as usize))
}

/// Visit all ELF32 loads in program order. A flat image needs no
/// rearrangement. Validate once without writes before authentication.
/// External TCM-only BSS records require no host placement.
pub fn sections(
    body: &[u8],
    window: Region,
    mut write: impl FnMut(Section<'_>) -> Result<()>,
) -> Result<usize> {
    if body.is_empty() || body.len() > window.bytes() as usize || window.end() > 1 << 32 {
        return Err(Invalid::Memory.into());
    }
    if !body.starts_with(b"\x7fELF") {
        return Ok(0);
    }
    let image = Image::parse(body).map_err(|_| Invalid::Elf)?;
    if image.header().class != Class::Elf32 {
        return Err(Invalid::Elf.into());
    }
    let mut loads = 0;
    for p in image.programs() {
        if p.kind != PT_LOAD || p.flags == 0 || p.size == 0 {
            continue;
        }
        let Some(offset) = placement(window, p.address, p.size as u32, p.file_size)? else {
            continue;
        };
        let data = if p.file_size == 0 {
            &[][..]
        } else {
            let offset = usize::try_from(p.offset).map_err(|_| Invalid::Elf)?;
            body.get(offset..)
                .and_then(|s| s.get(..p.file_size as usize))
                .ok_or(Invalid::Elf)?
        };
        write(Section {
            offset,
            data,
            extent: p.size as usize,
        })?;
        loads += 1;
    }
    if loads == 0 {
        return Err(Invalid::Elf.into());
    }
    Ok(loads)
}
