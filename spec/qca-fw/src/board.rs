//! API-2 WLAN board-data files.
//!
//! linux: ath10k/core.c `ath10k_core_search_bd`,
//! ath11k/core.c `ath11k_core_fetch_board_data_api_n`.
//! IE 0 carries board data. IE 1 depends on the family (extended
//! board data or regulatory data).

/// Top-level board data IE.
pub const BOARD: u32 = 0;
const IE_HDR: usize = 8;
const SUB_NAME: u32 = 0;
const SUB_DATA: u32 = 1;

/// A malformed container or insufficient output space.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardError {
    /// Unexpected or short magic.
    Magic,
    /// Invalid IE offset within the post-magic stream (parse) or output (build).
    Length {
        /// Starting offset of the offending record.
        at: usize,
    },
}

use hw::ByteSource;

/// Walk 4-byte aligned IEs in a payload. Skip any tail shorter than
/// a header and one byte, matching the Linux API-2 search.
pub fn ies(buf: &[u8]) -> impl Iterator<Item = Result<(usize, u32, &[u8]), BoardError>> {
    let mut at = 0usize;
    let mut failed = false;
    core::iter::from_fn(move || {
        if failed || buf.len() - at <= IE_HDR {
            return None;
        }
        let id = buf.u32_at(at);
        let len = buf.u32_at(at + 4) as usize;
        let data = at + IE_HDR;
        let rest = buf.len() - data;
        let padded = len.checked_next_multiple_of(4);
        match padded {
            Some(p) if p <= rest => {
                let here = at;
                at = data + p;
                Some(Ok((here, id, &buf[data..data + len])))
            }
            _ => {
                failed = true;
                Some(Err(BoardError::Length { at }))
            }
        }
    })
}

/// A parsed `board-2.bin`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardFile<'a> {
    ies: &'a [u8],
}

impl<'a> BoardFile<'a> {
    /// Check the magic and strip the NUL terminator and padding.
    /// Supply the magic without its terminator.
    pub fn parse(b: &'a [u8], m: &[u8]) -> Result<Self, BoardError> {
        let with_nul = m.len() + 1;
        if b.len() < with_nul || &b[..m.len()] != m || b[m.len()] != 0 {
            return Err(BoardError::Magic);
        }
        let padded = with_nul.next_multiple_of(4);
        let ies = b.get(padded..).ok_or(BoardError::Magic)?;
        Ok(Self { ies })
    }

    /// The data of `kind` whose name is exactly `name`
    /// (`ath11k_core_fetch_board_data_api_n()`): `Ok(None)` when no IE
    /// matches; an error when the file is malformed before a match.
    pub fn find(&self, kind: u32, name: &[u8]) -> Result<Option<&'a [u8]>, BoardError> {
        for ie in ies(self.ies) {
            let (at, id, data) = ie?;
            if id != kind {
                continue;
            }
            // ath11k_core_parse_bd_ie_board(): a NAME arms the next DATA.
            let mut matched = false;
            for sub in ies(data) {
                let (_, sid, sdata) = sub.map_err(|e| match e {
                    BoardError::Length { at: sub } => BoardError::Length {
                        at: at + IE_HDR + sub,
                    },
                    BoardError::Magic => BoardError::Magic,
                })?;
                match sid {
                    // A later non-matching name does not disarm it.
                    SUB_NAME => matched |= sdata == name,
                    SUB_DATA if matched => {
                        // `bd->data`/`bd->len` set: an empty match is
                        // `-ENODATA`, as Linux's final check reports.
                        return Ok(if sdata.is_empty() { None } else { Some(sdata) });
                    }
                    _ => {}
                }
            }
        }
        Ok(None)
    }
}

/// Build a container with one top-level entry per (IE, name, data)
/// triple. Supply `magic` without a trailing NUL.
pub fn build<'a>(
    out: &mut [u8],
    magic: &[u8],
    entries: impl IntoIterator<Item = (u32, &'a [u8], &'a [u8])>,
) -> Result<usize, BoardError> {
    fn put(out: &mut [u8], at: &mut usize, b: &[u8]) -> Result<(), BoardError> {
        let end = *at + b.len();
        out.get_mut(*at..end)
            .ok_or(BoardError::Length { at: *at })?
            .copy_from_slice(b);
        *at = end;
        Ok(())
    }
    let mut at = 0;
    put(out, &mut at, magic)?;
    put(out, &mut at, &[0u8; 4][..4 - magic.len() % 4])?;
    for (tag, name, data) in entries {
        let len = name
            .len()
            .next_multiple_of(4)
            .checked_add(data.len().next_multiple_of(4))
            .and_then(|n| n.checked_add(2 * IE_HDR))
            .and_then(|n| u32::try_from(n).ok())
            .ok_or(BoardError::Length { at })?;
        put(out, &mut at, &tag.to_le_bytes())?;
        put(out, &mut at, &len.to_le_bytes())?;
        for (id, v) in [(SUB_NAME, name), (SUB_DATA, data)] {
            put(out, &mut at, &id.to_le_bytes())?;
            put(out, &mut at, &(v.len() as u32).to_le_bytes())?;
            put(out, &mut at, v)?;
            put(
                out,
                &mut at,
                &[0u8; 3][..v.len().next_multiple_of(4) - v.len()],
            )?;
        }
    }
    Ok(at)
}
