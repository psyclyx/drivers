//! Board data: the `board-2.bin` container (`ath11k_core_fetch_board_data_api_n()`,
//! `ath11k_core_parse_bd_ie_board()`; ath12k's twins) and the board-name
//! ladder Linux searches it with (`__ath11k_core_create_board_name()`,
//! `ath11k_core_fetch_bdf()`, `ath11k_core_fetch_regdb()`). Pure: the
//! caller loads the files; this picks the bytes the firmware gets.
//!
//! The container is a NUL-terminated magic (`"QCA-ATH11K-BOARD"` or
//! `"QCA-ATH12K-BOARD"`) padded to four bytes, then IEs: a little-endian
//! `id` and `len`, the data, padding to four. A `BOARD` (0) or `REGDB` (1)
//! IE holds sub-IEs of the same shape: a `NAME` (0) followed by the
//! `DATA` (1) it names.
//!
//! ```text
//! let id = BoardId { search: Search::BusAndBoard, pci, chip_id, board_id, variant };
//! let bd = select(Family::Ath11k, Ie::Board, &id, Some(board2), Some(board1))?;  // (bytes, which name matched)
//! ```

use core::fmt::Write;

use crate::quirks::Family;

/// `ATH11K_BOARD_MAGIC`.
pub const ATH11K_MAGIC: &[u8] = b"QCA-ATH11K-BOARD";
/// `ATH12K_BOARD_MAGIC`.
pub const ATH12K_MAGIC: &[u8] = b"QCA-ATH12K-BOARD";
/// `BOARD_NAME_SIZE`.
pub const BOARD_NAME_SIZE: usize = 200;
/// `ATH11K_QMI_BDF_EXT_STR_LENGTH`: the variant (`bdf_ext`) buffer.
pub const BDF_EXT_STR_LENGTH: usize = 0x20;
/// `sizeof(struct ath11k_fw_ie)`.
const IE_HDR: usize = 8;

/// The top-level IE kinds (`enum ath11k_bd_ie_type`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ie {
    /// `ATH11K_BD_IE_BOARD`: board data files.
    Board = 0,
    /// `ATH11K_BD_IE_REGDB`: regulatory databases.
    Regdb = 1,
}

/// `ATH11K_BD_IE_BOARD_NAME` / `_REGDB_NAME`.
const SUB_NAME: u32 = 0;
/// `ATH11K_BD_IE_BOARD_DATA` / `_REGDB_DATA`.
const SUB_DATA: u32 = 1;

/// Why the container did not parse (`-EINVAL` paths) or held nothing for
/// any name (`-ENOENT`/`-ENODATA`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoardError {
    /// Shorter than the magic, or another magic.
    Magic,
    /// An IE's length runs past the file ("invalid length for board ie_id").
    Length {
        /// Offset of the IE header.
        at: usize,
    },
    /// No name in the ladder matched, and no API-1 file was given.
    NotFound(Ie),
}

impl core::fmt::Display for BoardError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::Magic => write!(f, "board file has no valid magic"),
            Self::Length { at } => write!(f, "board file IE at {at:#x} overruns"),
            Self::NotFound(Ie::Board) => write!(f, "no board data for this board"),
            Self::NotFound(Ie::Regdb) => write!(f, "no regulatory database for this board"),
        }
    }
}

fn magic(family: Family) -> &'static [u8] {
    match family {
        Family::Ath11k => ATH11K_MAGIC,
        Family::Ath12k => ATH12K_MAGIC,
    }
}

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Walk IEs in `buf` (`while (len > sizeof(*hdr))`): `(offset, id, data)`,
/// an error at the first that overruns.
pub(crate) fn ies(buf: &[u8]) -> impl Iterator<Item = Result<(usize, u32, &[u8]), BoardError>> {
    let mut at = 0usize;
    let mut failed = false;
    core::iter::from_fn(move || {
        if failed || buf.len() - at <= IE_HDR {
            return None;
        }
        let id = le32(buf, at);
        let len = le32(buf, at + 4) as usize;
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
    /// Check the magic of `family`'s container.
    pub fn parse(b: &'a [u8], family: Family) -> Result<Self, BoardError> {
        let m = magic(family);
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
    pub fn find(&self, kind: Ie, name: &[u8]) -> Result<Option<&'a [u8]>, BoardError> {
        for ie in ies(self.ies) {
            let (at, id, data) = ie?;
            if id != kind as u32 {
                continue;
            }
            // ath11k_core_parse_bd_ie_board(): a NAME arms the next DATA.
            let mut matched = false;
            for sub in ies(data) {
                let (_, sid, sdata) = sub.map_err(|e| match e {
                    BoardError::Length { at: sub } => BoardError::Length {
                        at: at + IE_HDR + sub,
                    },
                    e => e,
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

/// `enum ath11k_bdf_search`: how the board name is built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Search {
    /// `ATH11K_BDF_SEARCH_DEFAULT`: `bus=pci,qmi-chip-id=..,qmi-board-id=..`.
    Default,
    /// `ATH11K_BDF_SEARCH_BUS_AND_BOARD` (WCN6855, WCN7850): the PCI ids too.
    BusAndBoard,
}

/// Everything a board name is made of.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardId<'a> {
    /// The search mode of the chip.
    pub search: Search,
    /// `ab->id.vendor`, `device`, `subsystem_vendor`, `subsystem_device`.
    pub pci: [u16; 4],
    /// `qmi.target.chip_id` (from `CAP`).
    pub chip_id: u32,
    /// `qmi.target.board_id` (from `CAP`).
    pub board_id: u32,
    /// `qmi.target.bdf_ext` (SMBIOS, DT or ACPI; empty when none).
    pub variant: &'a str,
}

/// A board name (`char boardname[BOARD_NAME_SIZE]`, `scnprintf` truncation).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct BoardName {
    buf: [u8; BOARD_NAME_SIZE],
    len: usize,
}

impl BoardName {
    const fn empty() -> Self {
        Self {
            buf: [0; BOARD_NAME_SIZE],
            len: 0,
        }
    }
    /// The name's bytes.
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
    /// The name.
    #[must_use]
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(self.as_bytes()).unwrap_or("")
    }
}

impl core::fmt::Debug for BoardName {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

impl Write for BoardName {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        // scnprintf(): keep what fits, leaving room for the NUL.
        let room = BOARD_NAME_SIZE - 1 - self.len;
        let n = s.len().min(room);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

/// Which name of the ladder (`__ath11k_core_create_board_name()` arguments).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NameKind {
    /// `ath11k_core_create_board_name()`: everything, with the variant.
    Full,
    /// `ath11k_core_create_fallback_board_name()`: no variant (ath12k's
    /// default search also puts the default board id).
    Fallback,
    /// `ath11k_core_create_chip_id_board_name()` (ath11k only).
    ChipId,
    /// `ath11k_core_create_bus_type_board_name()`: the regdb default.
    BusType,
}

/// The board name of `kind` for `id` on `family`.
#[must_use]
pub fn board_name(family: Family, id: &BoardId<'_>, kind: NameKind) -> BoardName {
    let mut n = BoardName::empty();
    // `variant` is `char[9 + ATH11K_QMI_BDF_EXT_STR_LENGTH]`: ",variant=" and
    // at most 31 characters of bdf_ext (the buffer holds its NUL).
    let v = id.variant.as_bytes();
    let v = &v[..v.len().min(BDF_EXT_STR_LENGTH - 1)];
    let v = core::str::from_utf8(v).unwrap_or("");
    let with_variant = kind == NameKind::Full && !v.is_empty();
    // `%d` of a u32 prints it as an int: the wrap is Linux's.
    #[allow(clippy::cast_possible_wrap)]
    let (chip, board) = (id.chip_id as i32, id.board_id as i32);
    #[allow(clippy::cast_possible_wrap)]
    let default_board = super::qmi::BOARD_ID_DEFAULT as i32;
    let [ven, dev, sven, sdev] = id.pci;
    let full = |n: &mut BoardName| {
        let _ = write!(
            n,
            "bus=pci,vendor={ven:04x},device={dev:04x},subsystem-vendor={sven:04x},subsystem-device={sdev:04x},qmi-chip-id={chip},qmi-board-id={board}"
        );
    };
    let short = |n: &mut BoardName, board: i32| {
        let _ = write!(n, "bus=pci,qmi-chip-id={chip},qmi-board-id={board}");
    };
    match (family, id.search, kind) {
        (_, Search::BusAndBoard, NameKind::BusType) => {
            let _ = n.write_str("bus=pci");
        }
        (Family::Ath11k, Search::BusAndBoard, NameKind::ChipId) => {
            let _ = write!(n, "bus=pci,qmi-chip-id={chip}");
        }
        (_, Search::BusAndBoard, _) => full(&mut n),
        // ath12k's default search: the fallback and bus-type names use the
        // default board id (`with_default`).
        (Family::Ath12k, Search::Default, NameKind::Fallback | NameKind::BusType) => {
            short(&mut n, default_board);
        }
        (_, Search::Default, _) => short(&mut n, board),
    }
    if with_variant {
        let _ = write!(n, ",variant={v}");
    }
    n
}

/// The names Linux tries in `board-2.bin`, in order, for `kind` of IE.
#[must_use]
pub fn ladder(family: Family, ie: Ie) -> &'static [NameKind] {
    match (family, ie) {
        (Family::Ath11k, Ie::Board) => &[NameKind::Full, NameKind::Fallback, NameKind::ChipId],
        (Family::Ath12k, Ie::Board) => &[NameKind::Full, NameKind::Fallback],
        (_, Ie::Regdb) => &[NameKind::Full, NameKind::BusType],
    }
}

/// Where the bytes came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// `board-2.bin` under this name (board API 2).
    Api2(NameKind),
    /// The whole single-board file: `board.bin` or `regdb.bin` (API 1).
    Api1,
}

/// `ath11k_core_fetch_bdf()` / `ath11k_core_fetch_regdb()`: search
/// `board2` (`board-2.bin`) down the ladder, then fall back to `api1`
/// (`board.bin` / `regdb.bin`). As in Linux every error moves on: a name
/// whose walk hits a malformed IE tries the next name, a bad container
/// falls through to the API-1 file; the last error is reported only when
/// nothing matched.
pub fn select<'a>(
    family: Family,
    ie: Ie,
    id: &BoardId<'_>,
    board2: Option<&'a [u8]>,
    api1: Option<&'a [u8]>,
) -> Result<(&'a [u8], Source), BoardError> {
    let mut err = BoardError::NotFound(ie);
    if let Some(b) = board2 {
        match BoardFile::parse(b, family) {
            Ok(f) => {
                for &kind in ladder(family, ie) {
                    let name = board_name(family, id, kind);
                    match f.find(ie, name.as_bytes()) {
                        Ok(Some(d)) => return Ok((d, Source::Api2(kind))),
                        Ok(None) => {}
                        // Linux tries the next name over the same file.
                        Err(e) => err = e,
                    }
                }
            }
            Err(e) => err = e,
        }
    }
    match api1 {
        Some(d) if !d.is_empty() => Ok((d, Source::Api1)),
        _ => Err(err),
    }
}

/// `ELFMAG`.
pub const ELFMAG: &[u8] = b"\x7fELF";

/// `bdf_type` of board data: ELF images are `ATH11K_QMI_BDF_TYPE_ELF`,
/// anything else `_BIN` (`ath11k_qmi_load_bdf_qmi()`).
#[must_use]
pub fn bdf_type_of(data: &[u8]) -> u8 {
    if data.starts_with(ELFMAG) {
        super::qmi::bdf_type::ELF
    } else {
        super::qmi::bdf_type::BIN
    }
}

/// Build a `board-2.bin` (for models and tests): the magic, then one IE of
/// `ie` per `(name, data)` entry. Returns the length written.
pub fn build(
    out: &mut [u8],
    family: Family,
    entries: &[(Ie, &[u8], &[u8])],
) -> Result<usize, BoardError> {
    let mut at = 0usize;
    let mut put = |out: &mut [u8], b: &[u8]| -> Result<(), BoardError> {
        let end = at + b.len();
        out.get_mut(at..end)
            .ok_or(BoardError::Length { at })?
            .copy_from_slice(b);
        at = end;
        Ok(())
    };
    let m = magic(family);
    put(out, m)?;
    let pad = (m.len() + 1).next_multiple_of(4) - m.len();
    put(out, &[0u8; 4][..pad])?;
    for &(ie, name, data) in entries {
        let sub = |b: &[u8]| IE_HDR + b.len().next_multiple_of(4);
        let len = sub(name) + sub(data);
        put(out, &(ie as u32).to_le_bytes())?;
        put(out, &(len as u32).to_le_bytes())?;
        for (id, b) in [(SUB_NAME, name), (SUB_DATA, data)] {
            put(out, &id.to_le_bytes())?;
            put(out, &(b.len() as u32).to_le_bytes())?;
            put(out, b)?;
            let p = b.len().next_multiple_of(4) - b.len();
            put(out, &[0u8; 4][..p])?;
        }
    }
    Ok(at)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    fn id(search: Search, variant: &str) -> BoardId<'_> {
        BoardId {
            search,
            pci: [0x17cb, 0x1103, 0x17aa, 0x9309],
            chip_id: 2,
            board_id: 0x106,
            variant,
        }
    }

    #[test]
    fn names_match_linux() {
        let n = |f, s, v, k| std::string::String::from(board_name(f, &id(s, v), k).as_str());
        assert_eq!(
            n(Family::Ath11k, Search::BusAndBoard, "LE", NameKind::Full),
            "bus=pci,vendor=17cb,device=1103,subsystem-vendor=17aa,subsystem-device=9309,qmi-chip-id=2,qmi-board-id=262,variant=LE"
        );
        assert_eq!(
            n(
                Family::Ath11k,
                Search::BusAndBoard,
                "LE",
                NameKind::Fallback
            ),
            "bus=pci,vendor=17cb,device=1103,subsystem-vendor=17aa,subsystem-device=9309,qmi-chip-id=2,qmi-board-id=262"
        );
        assert_eq!(
            n(Family::Ath11k, Search::BusAndBoard, "", NameKind::ChipId),
            "bus=pci,qmi-chip-id=2"
        );
        assert_eq!(
            n(Family::Ath11k, Search::BusAndBoard, "", NameKind::BusType),
            "bus=pci"
        );
        assert_eq!(
            n(Family::Ath11k, Search::Default, "X", NameKind::Full),
            "bus=pci,qmi-chip-id=2,qmi-board-id=262,variant=X"
        );
        // ath11k's default search ignores the name type.
        assert_eq!(
            n(Family::Ath11k, Search::Default, "X", NameKind::ChipId),
            "bus=pci,qmi-chip-id=2,qmi-board-id=262"
        );
        assert_eq!(
            n(Family::Ath11k, Search::Default, "X", NameKind::BusType),
            "bus=pci,qmi-chip-id=2,qmi-board-id=262"
        );
        // ath12k's default search falls back to board id 0xff.
        assert_eq!(
            n(Family::Ath12k, Search::Default, "X", NameKind::Fallback),
            "bus=pci,qmi-chip-id=2,qmi-board-id=255"
        );
        assert_eq!(
            n(Family::Ath12k, Search::BusAndBoard, "", NameKind::BusType),
            "bus=pci"
        );
    }

    #[test]
    fn negative_ids_print_as_int() {
        let mut i = id(Search::Default, "");
        i.board_id = 0xffff_fffe;
        assert_eq!(
            board_name(Family::Ath11k, &i, NameKind::Full).as_str(),
            "bus=pci,qmi-chip-id=2,qmi-board-id=-2"
        );
    }

    #[test]
    fn ladder_picks_the_first_match() {
        let i = id(Search::BusAndBoard, "LE");
        let full = board_name(Family::Ath11k, &i, NameKind::Full);
        let fb = board_name(Family::Ath11k, &i, NameKind::Fallback);
        let chip = board_name(Family::Ath11k, &i, NameKind::ChipId);
        let mut f = vec![0u8; 512];
        let n = build(
            &mut f,
            Family::Ath11k,
            &[
                (Ie::Board, chip.as_bytes(), b"chip"),
                (Ie::Regdb, b"bus=pci", b"regdb!"),
                (Ie::Board, fb.as_bytes(), b"fallback"),
            ],
        )
        .unwrap();
        let f = &f[..n];
        assert_eq!(
            select(Family::Ath11k, Ie::Board, &i, Some(f), None).unwrap(),
            (&b"fallback"[..], Source::Api2(NameKind::Fallback))
        );
        assert_eq!(
            select(Family::Ath11k, Ie::Regdb, &i, Some(f), None).unwrap(),
            (&b"regdb!"[..], Source::Api2(NameKind::BusType))
        );
        let _ = full;
        // Wrong family magic: board.bin.
        assert_eq!(
            select(Family::Ath12k, Ie::Board, &i, Some(f), Some(b"api1")).unwrap(),
            (&b"api1"[..], Source::Api1)
        );
        assert_eq!(
            select(Family::Ath12k, Ie::Board, &i, Some(f), None),
            Err(BoardError::Magic)
        );
        assert_eq!(
            select(
                Family::Ath11k,
                Ie::Board,
                &id(Search::Default, ""),
                Some(f),
                None
            ),
            Err(BoardError::NotFound(Ie::Board))
        );
    }

    #[test]
    fn elf_detection() {
        assert_eq!(bdf_type_of(b"\x7fELF\x01"), crate::wire::qmi::bdf_type::ELF);
        assert_eq!(bdf_type_of(b"\x7fEL"), crate::wire::qmi::bdf_type::BIN);
    }

    proptest! {
        #[test]
        fn built_files_round_trip(entries in proptest::collection::vec(
            (any::<bool>(), proptest::collection::vec(b'a'..=b'z', 1..12), proptest::collection::vec(any::<u8>(), 1..20)), 0..6)
        ) {
            let es: Vec<(Ie, &[u8], &[u8])> = entries.iter().map(|(r, n, d)| (if *r { Ie::Regdb } else { Ie::Board }, n.as_slice(), d.as_slice())).collect();
            let mut out = vec![0u8; 2048];
            let n = build(&mut out, Family::Ath12k, &es).unwrap();
            let f = BoardFile::parse(&out[..n], Family::Ath12k).unwrap();
            for (ie, name, _) in &es {
                // The first entry of that kind and name wins.
                let first = es.iter().find(|(i, nm, _)| i == ie && nm == name).unwrap().2;
                prop_assert_eq!(f.find(*ie, name).unwrap(), Some(first));
            }
        }

        #[test]
        fn parse_and_find_never_panic(b in proptest::collection::vec(any::<u8>(), 0..96), name in proptest::collection::vec(any::<u8>(), 0..8)) {
            let mut v = ATH11K_MAGIC.to_vec();
            v.extend_from_slice(&[0, 0, 0, 0]);
            v.extend_from_slice(&b);
            for buf in [&b[..], &v[..]] {
                if let Ok(f) = BoardFile::parse(buf, Family::Ath11k) {
                    let _ = f.find(Ie::Board, &name);
                    let _ = f.find(Ie::Regdb, &name);
                }
            }
        }

        #[test]
        fn names_fit(variant in "[ -~]{0,64}", chip: u32, board: u32) {
            for s in [Search::Default, Search::BusAndBoard] {
                for k in [NameKind::Full, NameKind::Fallback, NameKind::ChipId, NameKind::BusType] {
                    let i = BoardId { search: s, pci: [1, 2, 3, 4], chip_id: chip, board_id: board, variant: &variant };
                    let n = board_name(Family::Ath11k, &i, k);
                    prop_assert!(n.as_bytes().len() < BOARD_NAME_SIZE);
                    prop_assert!(n.as_str().starts_with("bus=pci"));
                }
            }
        }
    }
}
