//! Chip versions in NCI and download mode.
//!
//! linux: common_nxp.c get_nfcc_chip_type, get_nfcc_chip_type_dl and
//! get_nfcc_session_state_dl.

/// Known chip families.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// SN100 and SN110.
    Sn1xx,
    /// SN220.
    Sn220,
    /// SN300.
    Sn300,
}
impl Chip {
    /// linux: SN1XX_ROM_VER, SN220_ROM_VER, SN300_ROM_VER and the major
    /// versions beside them.
    #[must_use]
    pub const fn from_version(rom: u8, major: u8) -> Option<Self> {
        match (rom, major) {
            (1, 0x10) => Some(Self::Sn1xx),
            (1, 1) => Some(Self::Sn220),
            (2, 0x20) => Some(Self::Sn300),
            _ => None,
        }
    }
    /// Download mode is entered through a line. The others change mode by
    /// an NCI command from the update tool. linux: validate_download_gpio.
    #[must_use]
    pub const fn download_line(self) -> bool {
        matches!(self, Self::Sn1xx)
    }
}

/// Version bytes shared by both reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Version {
    /// Hardware type.
    pub kind: u8,
    /// ROM code.
    pub rom: u8,
    /// Firmware major.
    pub major: u8,
    /// Firmware minor.
    pub minor: u8,
}
impl Version {
    /// Last four manufacturer bytes of an NCI 2 CORE_RESET_NTF payload.
    #[must_use]
    pub fn from_reset(payload: &[u8]) -> Option<Self> {
        let ([_, _, _, _, count], info) = payload.split_first_chunk::<5>()?;
        if info.len() != usize::from(*count) {
            return None;
        }
        let &[kind, rom, major, minor] = info.last_chunk::<4>()?;
        Some(Self {
            kind,
            rom,
            major,
            minor,
        })
    }
    /// Download mode GET_VERSION response.
    #[must_use]
    pub const fn from_download(r: &[u8; VERSION_REPLY]) -> Option<Self> {
        if r[0] != 0 {
            return None;
        }
        Some(Self {
            kind: r[3],
            rom: r[4],
            minor: r[6],
            major: r[7],
        })
    }
}

/// Firmware found by identification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Firmware {
    /// Boots to NCI.
    Nci,
    /// Answers only in download mode, with no update session open.
    Download,
    /// An update was interrupted. Repeat it.
    Torn,
}

/// Result of [`crate::Controller::identify`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Identity {
    /// Chip family.
    pub chip: Chip,
    /// Full version.
    pub version: Version,
    /// Firmware state.
    pub firmware: Firmware,
}

/// Bytes of the GET_VERSION response of SN100 and SN220.
/// linux: DL_GET_VERSION_RSP_LEN_2.
pub const VERSION_REPLY: usize = 20;
/// Bytes of the GET_SESSION_STATE response.
pub const SESSION_REPLY: usize = 8;
/// Download mode GET_VERSION frame with its CRC.
pub const GET_VERSION: [u8; 8] = [0, 4, 0xf1, 0, 0, 0, 0x6e, 0xef];
/// Download mode GET_SESSION_STATE frame with its CRC.
pub const GET_SESSION: [u8; 8] = [0, 4, 0xf2, 0, 0, 0, 0xf5, 0x33];
/// Largest download frame: header, 4096 bytes and CRC.
/// linux: MAX_DL_BUFFER_SIZE with HDLL_4K_WRITE_SUPPORTED.
pub const MAX_FRAME: usize = 2 + 4096 + 2;

/// Update session state from its response.
#[must_use]
pub const fn session(r: &[u8; SESSION_REPLY]) -> Option<Firmware> {
    match (r[0], r[3]) {
        (0, 0) => Some(Firmware::Download),
        (0, _) => Some(Firmware::Torn),
        _ => None,
    }
}
