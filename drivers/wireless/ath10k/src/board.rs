//! Selection of WLAN firmware board data before BDF_DOWNLOAD.
//! linux: ath10k_core_create_board_name and ath10k_core_fetch_board_file.
use crate::{Invalid, Result, Unsupported};
use qca_fw::board::{BOARD, BoardFile};

/// NUL-excluded board-2 magic.
pub const MAGIC: &[u8] = b"QCA-ATH10K-BOARD";
/// Driver search buffer size.
pub const NAME: usize = 100;

/// Identification from WLFW and the caller's optional variant string.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity<'a> {
    /// QMI board ID.
    pub board: u32,
    /// QMI chip ID.
    pub chip: u32,
    /// BDF extension, without its NUL terminator.
    pub variant: &'a [u8],
}

/// Selection result in decreasing order of specificity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Board, chip and variant.
    Variant,
    /// Board and chip.
    Chip,
    /// Board without chip ID.
    Board,
    /// Standalone board.bin.
    Legacy,
}

impl Identity<'_> {
    /// Write the exact non-NUL API-2 name into a host buffer.
    pub fn name(self, kind: Source, dst: &mut [u8]) -> Result<usize> {
        fn append(dst: &mut [u8], n: &mut usize, data: &[u8]) -> Result<()> {
            let end = *n + data.len();
            dst.get_mut(*n..end)
                .ok_or(Invalid::Space)?
                .copy_from_slice(data);
            *n = end;
            Ok(())
        }
        fn hex(dst: &mut [u8], n: &mut usize, v: u32) -> Result<()> {
            let count = (8 - v.leading_zeros() / 4).max(1);
            for i in (0..count).rev() {
                let digit = b"0123456789abcdef"[((v >> (i * 4)) & 15) as usize];
                append(dst, n, &[digit])?;
            }
            Ok(())
        }
        if kind == Source::Legacy {
            return Err(Invalid::Name.into());
        }
        let mut n = 0;
        append(dst, &mut n, b"bus=snoc,qmi-board-id=")?;
        hex(dst, &mut n, self.board)?;
        if kind != Source::Board {
            append(dst, &mut n, b",qmi-chip-id=")?;
            hex(dst, &mut n, self.chip)?;
        }
        if kind == Source::Variant {
            if self.variant.is_empty() || self.variant.len() > 31 || self.variant.contains(&0) {
                return Err(Invalid::Name.into());
            }
            append(dst, &mut n, b",variant=")?;
            append(dst, &mut n, self.variant)?;
        }
        Ok(n)
    }

    /// Select the first exact name in API-2 order, then try a nonempty
    /// standalone file. Return borrowed bytes suitable for QMI transfer.
    pub fn select<'a>(
        self,
        api2: Option<&'a [u8]>,
        api1: Option<&'a [u8]>,
    ) -> Result<(&'a [u8], Source)> {
        let mut error = Unsupported::Board.into();
        if let Some(b) = api2 {
            if let Ok(file) = BoardFile::parse(b, MAGIC) {
                let mut name = [0; NAME];
                for kind in [Source::Variant, Source::Chip, Source::Board] {
                    if kind == Source::Variant && self.variant.is_empty() {
                        continue;
                    }
                    let len = self.name(kind, &mut name)?;
                    match file.find(BOARD, &name[..len]) {
                        Ok(Some(data)) => return Ok((data, kind)),
                        Ok(None) => {}
                        Err(_) => error = Invalid::File.into(),
                    }
                }
            } else {
                error = Invalid::File.into();
            }
        }
        api1.filter(|v| !v.is_empty())
            .map(|b| (b, Source::Legacy))
            .ok_or(error)
    }
}
