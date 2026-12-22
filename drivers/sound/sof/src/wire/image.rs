//! Firmware file formats: the caller's bytes, never stored here.
//!
//! * IPC3 (`.ri`, `ipc3-loader.c`): an optional extended manifest
//!   ([`ExtManifest`], magic `XMan`, `include/sound/sof/ext_manifest.h`)
//!   followed by the signed image the ROM takes over the code loader; the
//!   older "Reef" container ([`Reef`], `include/uapi/sound/sof/fw.h`) for
//!   DSPs loaded by copying blocks.
//! * IPC4 (`.ri`, `ipc4-loader.c`): an extended manifest ([`Ext4Header`],
//!   magic `$AE1`, `include/sound/sof/ext_manifest4.h`), then the CSE
//!   manifest, whose firmware binary header ([`FwBinaryHeader`], `$AM1`)
//!   sits at a platform offset and is followed by the module entries
//!   ([`ModuleEntry`]) and their configurations.
//!
//! Every parser here checks every length against the bytes it was given
//! (Linux mostly trusts `request_firmware()`'s buffer to be what it says);
//! a malformed image is an [`ImageError`], never a panic or an overrun.

use core::fmt;

use crate::wire::ipc3::{Abi, FwVersion as Ipc3FwVersion};
use crate::wire::ipc4::FwVersion as Ipc4FwVersion;

/// Why an image was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageError {
    /// Shorter than a structure it must hold.
    Truncated {
        /// What was being read.
        what: &'static str,
        /// The bytes it needs from its start.
        need: usize,
        /// The bytes there are.
        have: usize,
    },
    /// A magic number or signature is wrong.
    BadMagic {
        /// Which.
        what: &'static str,
        /// What was found.
        found: u32,
    },
    /// The extended manifest's major version is not 1
    /// (`SOF_EXT_MAN_VERSION_INCOMPATIBLE`).
    ExtManifestVersion(u32),
    /// An element or header size is inconsistent.
    BadSize {
        /// Which.
        what: &'static str,
        /// The size found.
        size: u32,
    },
    /// The Reef `file_size` does not match the file.
    FileSize {
        /// `file_size + sizeof(header)`.
        expect: usize,
        /// What the bytes after the manifest are.
        have: usize,
    },
    /// A Reef block has an invalid type.
    BlockType(u32),
    /// The image is empty after the manifest (nothing to load).
    NoPayload,
}

impl fmt::Display for ImageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Truncated { what, need, have } => {
                write!(f, "{what}: need {need} bytes, have {have}")
            }
            Self::BadMagic { what, found } => write!(f, "{what}: bad magic {found:#010x}"),
            Self::ExtManifestVersion(v) => write!(f, "extended manifest version {v:#x}"),
            Self::BadSize { what, size } => write!(f, "{what}: inconsistent size {size:#x}"),
            Self::FileSize { expect, have } => {
                write!(f, "file size {have:#x}, header says {expect:#x}")
            }
            Self::BlockType(t) => write!(f, "bad block type {t:#x}"),
            Self::NoPayload => f.write_str("no payload after the manifest"),
        }
    }
}

#[inline]
fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

#[inline]
fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

fn need(what: &'static str, b: &[u8], at: usize, len: usize) -> Result<(), ImageError> {
    let end = at.checked_add(len).ok_or(ImageError::Truncated {
        what,
        need: usize::MAX,
        have: b.len(),
    })?;
    if end > b.len() {
        return Err(ImageError::Truncated {
            what,
            need: end,
            have: b.len(),
        });
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// IPC3 extended manifest (`XMan`)
// ---------------------------------------------------------------------------

/// `SOF_EXT_MAN_MAGIC_NUMBER`: `XMan`.
pub const EXT_MAN_MAGIC: u32 = 0x6e61_4d58;
/// `SOF_EXT_MAN_VERSION`: 1.0.0.
pub const EXT_MAN_VERSION: u32 = 1 << 24;
/// `sizeof(struct sof_ext_man_header)`.
pub const EXT_MAN_HDR_SIZE: usize = 16;
/// `sizeof(struct sof_ext_man_elem_header)`.
pub const EXT_MAN_ELEM_HDR_SIZE: usize = 8;

/// `enum sof_ext_man_elem_type`.
pub mod elem {
    /// `SOF_EXT_MAN_ELEM_FW_VERSION`.
    pub const FW_VERSION: u32 = 0;
    /// `SOF_EXT_MAN_ELEM_WINDOW`.
    pub const WINDOW: u32 = 1;
    /// `SOF_EXT_MAN_ELEM_CC_VERSION`.
    pub const CC_VERSION: u32 = 2;
    /// `SOF_EXT_MAN_ELEM_PROBE_INFO`.
    pub const PROBE_INFO: u32 = 3;
    /// `SOF_EXT_MAN_ELEM_DBG_ABI`.
    pub const DBG_ABI: u32 = 4;
    /// `SOF_EXT_MAN_ELEM_CONFIG_DATA`.
    pub const CONFIG_DATA: u32 = 5;
    /// `SOF_EXT_MAN_ELEM_PLATFORM_CONFIG_DATA` (Intel: cAVS config).
    pub const PLATFORM_CONFIG_DATA: u32 = 6;
}

/// `enum sof_cavs_config_elem_type` (`intel/ext_manifest.h`).
pub mod cavs_config {
    /// `SOF_EXT_MAN_CAVS_CONFIG_EMPTY`.
    pub const EMPTY: u32 = 0;
    /// `SOF_EXT_MAN_CAVS_CONFIG_CAVS_LPRO`: the firmware runs on the
    /// low-power ring oscillator (ICL then leaves core 3 alone).
    pub const LPRO: u32 = 1;
    /// `SOF_EXT_MAN_CAVS_CONFIG_OUTBOX_SIZE`.
    pub const OUTBOX_SIZE: u32 = 2;
    /// `SOF_EXT_MAN_CAVS_CONFIG_INBOX_SIZE`.
    pub const INBOX_SIZE: u32 = 3;
}

/// One extended-manifest element: its type and body (after the 8-byte
/// element header).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Element<'a> {
    /// `SOF_EXT_MAN_ELEM_*`.
    pub ty: u32,
    /// The bytes after the element header.
    pub body: &'a [u8],
}

impl<'a> Element<'a> {
    /// `sof_ext_man_fw_version`: the version and flags, when this is one
    /// and is long enough.
    #[must_use]
    pub fn fw_version(&self) -> Option<(Ipc3FwVersion, u32)> {
        (self.ty == elem::FW_VERSION && self.body.len() >= Ipc3FwVersion::SIZE + 4).then(|| {
            (
                Ipc3FwVersion::read(self.body, 0),
                u32_at(self.body, Ipc3FwVersion::SIZE),
            )
        })
    }

    /// The `{token, value}` pairs of a config-data element (generic or
    /// platform).
    #[must_use]
    pub fn config(&self) -> ConfigElems<'a> {
        let body = if matches!(self.ty, elem::CONFIG_DATA | elem::PLATFORM_CONFIG_DATA) {
            self.body
        } else {
            &[]
        };
        ConfigElems { rest: body }
    }
}

/// The `struct sof_config_elem` pairs of a config element.
#[derive(Debug, Clone)]
pub struct ConfigElems<'a> {
    rest: &'a [u8],
}

impl Iterator for ConfigElems<'_> {
    type Item = (u32, u32);
    fn next(&mut self) -> Option<(u32, u32)> {
        if self.rest.len() < 8 {
            return None;
        }
        let r = (u32_at(self.rest, 0), u32_at(self.rest, 4));
        self.rest = &self.rest[8..];
        Some(r)
    }
}

/// A validated IPC3 extended manifest.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExtManifest<'a> {
    /// `full_size`: the bytes to skip before the payload.
    pub full_size: u32,
    /// `header_version`.
    pub header_version: u32,
    elems: &'a [u8],
}

impl<'a> ExtManifest<'a> {
    /// `ipc3_fw_ext_man_size()` + `sof_ipc3_fw_parse_ext_man()`: `Ok(None)`
    /// when the file does not start with `XMan` (no manifest; the payload
    /// starts at 0), the manifest when it is consistent: a known major
    /// version, every element at least a header and inside the manifest,
    /// and the elements filling it exactly.
    pub fn parse(file: &'a [u8]) -> Result<Option<Self>, ImageError> {
        need("extended manifest header", file, 0, EXT_MAN_HDR_SIZE)?;
        if u32_at(file, 0) != EXT_MAN_MAGIC {
            return Ok(None);
        }
        let full = u32_at(file, 4);
        let hdr = u32_at(file, 8);
        let version = u32_at(file, 12);
        if (full as usize) > file.len() || hdr > full || (hdr as usize) < EXT_MAN_HDR_SIZE {
            return Err(ImageError::BadSize {
                what: "extended manifest",
                size: full,
            });
        }
        if version & 0xff00_0000 != EXT_MAN_VERSION & 0xff00_0000 {
            return Err(ImageError::ExtManifestVersion(version));
        }
        let elems = &file[hdr as usize..full as usize];
        // Walk once so iteration never meets an inconsistency.
        let mut rest = elems;
        while rest.len() > EXT_MAN_ELEM_HDR_SIZE {
            let size = u32_at(rest, 4);
            if (size as usize) < EXT_MAN_ELEM_HDR_SIZE || size as usize > rest.len() {
                return Err(ImageError::BadSize {
                    what: "extended manifest element",
                    size,
                });
            }
            rest = &rest[size as usize..];
        }
        if !rest.is_empty() {
            return Err(ImageError::BadSize {
                what: "extended manifest tail",
                size: rest.len() as u32,
            });
        }
        Ok(Some(Self {
            full_size: full,
            header_version: version,
            elems,
        }))
    }

    /// The elements, in order.
    #[must_use]
    pub fn elements(&self) -> Elements<'a> {
        Elements { rest: self.elems }
    }

    /// The firmware version element, if any.
    #[must_use]
    pub fn fw_version(&self) -> Option<(Ipc3FwVersion, u32)> {
        self.elements().find_map(|e| e.fw_version())
    }

    /// `hda_dsp_ext_man_get_cavs_config_data()`: is the LPRO token set?
    #[must_use]
    pub fn cavs_lpro(&self) -> bool {
        self.elements()
            .filter(|e| e.ty == elem::PLATFORM_CONFIG_DATA)
            .flat_map(|e| e.config())
            .any(|(t, v)| t == cavs_config::LPRO && v != 0)
    }
}

/// The elements of a validated [`ExtManifest`].
#[derive(Debug, Clone)]
pub struct Elements<'a> {
    rest: &'a [u8],
}

impl<'a> Iterator for Elements<'a> {
    type Item = Element<'a>;
    fn next(&mut self) -> Option<Element<'a>> {
        if self.rest.len() <= EXT_MAN_ELEM_HDR_SIZE {
            return None;
        }
        let ty = u32_at(self.rest, 0);
        let size = (u32_at(self.rest, 4) as usize).clamp(EXT_MAN_ELEM_HDR_SIZE, self.rest.len());
        let body = &self.rest[EXT_MAN_ELEM_HDR_SIZE..size];
        self.rest = &self.rest[size..];
        Some(Element { ty, body })
    }
}

// ---------------------------------------------------------------------------
// The Reef container
// ---------------------------------------------------------------------------

/// `SND_SOF_FW_SIG`.
pub const REEF_SIG: [u8; 4] = *b"Reef";
/// `sizeof(struct snd_sof_fw_header)`.
pub const REEF_HDR_SIZE: usize = 16;
/// `sizeof(struct snd_sof_mod_hdr)` / `snd_sof_blk_hdr`.
pub const REEF_SUB_HDR_SIZE: usize = 12;

/// `enum snd_sof_fw_blk_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockType {
    /// `SOF_FW_BLK_TYPE_IRAM`.
    Iram,
    /// `SOF_FW_BLK_TYPE_DRAM`.
    Dram,
    /// `SOF_FW_BLK_TYPE_SRAM`.
    Sram,
    /// `RSRVD0`, `ROM`, `IMR`, `RSRVD6..14`: skipped by the loader.
    Skipped(u32),
}

/// One block of a Reef module.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Block<'a> {
    /// Where it goes.
    pub ty: BlockType,
    /// Offset in that memory.
    pub offset: u32,
    /// The bytes.
    pub data: &'a [u8],
}

/// A validated Reef image (`snd_sof_fw_header` and its modules).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Reef<'a> {
    /// `num_modules`.
    pub num_modules: u32,
    /// `abi`.
    pub abi: u32,
    body: &'a [u8],
}

impl<'a> Reef<'a> {
    /// `sof_ipc3_validate_firmware()` + the bounds of
    /// `sof_ipc3_load_fw_to_dsp()` / `sof_ipc3_parse_module_memcpy()`:
    /// signature, `file_size`, every module and block inside the file,
    /// block sizes a multiple of four, block types known.
    pub fn parse(payload: &'a [u8]) -> Result<Self, ImageError> {
        let r = Self::header(payload)?;
        // Walk every module and block once.
        let mut rest = r.body;
        for _ in 0..r.num_modules {
            let ((_, mut b), next) = split_module(rest)?;
            while let Some(x) = next_block(&mut b)? {
                let _ = x;
            }
            rest = next;
        }
        Ok(r)
    }

    /// The header alone, with the modules still unchecked.
    pub(crate) fn header(payload: &'a [u8]) -> Result<Self, ImageError> {
        need("Reef header", payload, 0, REEF_HDR_SIZE)?;
        if payload[..4] != REEF_SIG {
            return Err(ImageError::BadMagic {
                what: "Reef signature",
                found: u32_at(payload, 0),
            });
        }
        let file_size = u32_at(payload, 4) as usize;
        let expect = file_size.saturating_add(REEF_HDR_SIZE);
        if expect != payload.len() {
            return Err(ImageError::FileSize {
                expect,
                have: payload.len(),
            });
        }
        Ok(Self {
            num_modules: u32_at(payload, 8),
            abi: u32_at(payload, 12),
            body: &payload[REEF_HDR_SIZE..],
        })
    }

    /// The modules: `(type, blocks)` with type `SOF_FW_BASE` (0) or
    /// `SOF_FW_MODULE` (1).
    #[must_use]
    pub fn modules(&self) -> Modules<'a> {
        Modules {
            rest: self.body,
            left: self.num_modules,
        }
    }
}

/// A module's type and its blocks.
type Module<'a> = (u32, BlocksOf<'a>);

/// Split one module off `rest`: its type, its blocks region (bounded by
/// `num_blocks` blocks) and what follows it. Like [`next_block`] it checks
/// before it reads, so a walk made of the two stays in bounds from wherever
/// it starts; the proofs take one step at a time.
fn split_module(rest: &[u8]) -> Result<(Module<'_>, &[u8]), ImageError> {
    need("module header", rest, 0, REEF_SUB_HDR_SIZE)?;
    let ty = u32_at(rest, 0);
    let size = u32_at(rest, 4) as usize;
    let num_blocks = u32_at(rest, 8);
    need("module", rest, REEF_SUB_HDR_SIZE, size)?;
    let body = &rest[REEF_SUB_HDR_SIZE..REEF_SUB_HDR_SIZE + size];
    let blocks = BlocksOf {
        rest: body,
        left: num_blocks,
    };
    Ok(((ty, blocks), &rest[REEF_SUB_HDR_SIZE + size..]))
}

pub(crate) fn next_block<'a>(b: &mut BlocksOf<'a>) -> Result<Option<Block<'a>>, ImageError> {
    loop {
        if b.left == 0 {
            return Ok(None);
        }
        b.left -= 1;
        need("block header", b.rest, 0, REEF_SUB_HDR_SIZE)?;
        let ty = u32_at(b.rest, 0);
        let size = u32_at(b.rest, 4) as usize;
        let offset = u32_at(b.rest, 8);
        if size == 0 {
            // "warning: block %d size zero": skipped, header only.
            b.rest = &b.rest[REEF_SUB_HDR_SIZE..];
            continue;
        }
        let ty = match ty {
            1 => BlockType::Iram,
            2 => BlockType::Dram,
            3 => BlockType::Sram,
            0 | 4..=14 => BlockType::Skipped(ty),
            t => return Err(ImageError::BlockType(t)),
        };
        if !size.is_multiple_of(4) {
            return Err(ImageError::BadSize {
                what: "block",
                size: size as u32,
            });
        }
        need("block", b.rest, REEF_SUB_HDR_SIZE, size)?;
        let data = &b.rest[REEF_SUB_HDR_SIZE..REEF_SUB_HDR_SIZE + size];
        b.rest = &b.rest[REEF_SUB_HDR_SIZE + size..];
        return Ok(Some(Block { ty, offset, data }));
    }
}

/// The modules of a validated [`Reef`].
#[derive(Debug, Clone)]
pub struct Modules<'a> {
    pub(crate) rest: &'a [u8],
    pub(crate) left: u32,
}

impl<'a> Iterator for Modules<'a> {
    type Item = Module<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.left == 0 {
            return None;
        }
        self.left -= 1;
        let (module, rest) = split_module(self.rest).ok()?;
        self.rest = rest;
        Some(module)
    }
}

/// The blocks of one module.
#[derive(Debug, Clone)]
pub struct BlocksOf<'a> {
    pub(crate) rest: &'a [u8],
    pub(crate) left: u32,
}

impl<'a> Iterator for BlocksOf<'a> {
    type Item = Block<'a>;
    fn next(&mut self) -> Option<Block<'a>> {
        next_block(self).ok().flatten()
    }
}

// ---------------------------------------------------------------------------
// IPC4: extended manifest 4, CSE manifest, firmware binary header
// ---------------------------------------------------------------------------

/// `SOF_EXT_MAN4_MAGIC_NUMBER`: `$AE1`.
pub const EXT_MAN4_MAGIC: u32 = 0x3145_4124;
/// The firmware binary header's id: `$AM1`.
pub const FW_BINARY_MAGIC: u32 = 0x314d_4124;
/// `SOF_MAN4_FW_HDR_OFFSET`: the binary header's offset in the CSE
/// manifest (cAVS 1.5+ / ACE).
pub const MAN4_FW_HDR_OFFSET: u32 = 0x2000;
/// `SOF_MAN4_FW_HDR_OFFSET_CAVS_1_5`: the same on Skylake/Kabylake.
pub const MAN4_FW_HDR_OFFSET_CAVS_1_5: u32 = 0x284;
/// `sizeof(struct sof_ext_manifest4_hdr)`.
pub const EXT4_HDR_SIZE: usize = 16;
/// `sizeof(struct sof_man4_fw_binary_header)`.
pub const FW_BINARY_HDR_SIZE: usize = 52;
/// `sizeof(struct sof_man4_module)`.
pub const MODULE_ENTRY_SIZE: usize = 116;
/// `sizeof(struct sof_man4_module_config)`.
pub const MODULE_CONFIG_SIZE: usize = 44;
/// `SOF_IPC4_MOD_LIB_ID_SHIFT`: a library's module ids carry its id here.
pub const MOD_LIB_ID_SHIFT: u32 = 12;

/// `struct sof_ext_manifest4_hdr`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ext4Header {
    /// `len`: the bytes before the CSE manifest (the payload offset).
    pub len: u32,
    /// `version_major`.
    pub version_major: u16,
    /// `version_minor`.
    pub version_minor: u16,
    /// `num_module_entries`.
    pub num_module_entries: u32,
}

/// `struct sof_man4_fw_binary_header`, the part a host reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwBinaryHeader {
    /// `id` (`$AM1`; Linux does not check it).
    pub id: u32,
    /// `len`: the header's own size.
    pub len: u32,
    /// `name[8]`.
    pub name: [u8; 8],
    /// `preload_page_count`.
    pub preload_page_count: u32,
    /// `fw_image_flags`.
    pub fw_image_flags: u32,
    /// `feature_mask`.
    pub feature_mask: u32,
    /// The firmware version.
    pub version: Ipc4FwVersion,
    /// `num_module_entries`.
    pub num_module_entries: u32,
    /// `load_offset` (used by the ROM).
    pub load_offset: u32,
}

impl FwBinaryHeader {
    /// The name, up to its first NUL.
    #[must_use]
    pub fn name_str(&self) -> &str {
        let n = self.name.iter().position(|&c| c == 0).unwrap_or(8);
        core::str::from_utf8(&self.name[..n]).unwrap_or("")
    }
}

/// `struct sof_man4_module_config`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModuleConfig {
    /// `par[4]`.
    pub par: [u32; 4],
    /// `is_bytes`: the instance's `.bss` size.
    pub is_bytes: u32,
    /// `cps`.
    pub cps: u32,
    /// `ibs`.
    pub ibs: u32,
    /// `obs`.
    pub obs: u32,
    /// `module_flags`.
    pub module_flags: u32,
    /// `cpc`.
    pub cpc: u32,
    /// `obls`.
    pub obls: u32,
}

/// `struct sof_man4_module`, numbered as the host numbers it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModuleEntry {
    /// The module id the host uses: the entry's index (`fw_module->
    /// man4_module_entry.id = i`), ORed with the library id shifted by
    /// [`MOD_LIB_ID_SHIFT`] for a library.
    pub id: u32,
    /// `name[8]`.
    pub name: [u8; 8],
    /// `uuid` (a little-endian GUID as stored).
    pub uuid: [u8; 16],
    /// `type`.
    pub ty: u32,
    /// `entry_point`.
    pub entry_point: u32,
    /// `affinity_mask`.
    pub affinity_mask: u32,
    /// `instance_max_count`.
    pub instance_max_count: u16,
    /// `instance_stack_size`.
    pub instance_stack_size: u16,
    /// Its first configuration (`fm_config[cfg_offset]`) when `cfg_count`
    /// is not zero.
    pub config: Option<ModuleConfig>,
    /// `cfg_count`.
    pub cfg_count: u16,
}

impl ModuleEntry {
    /// The name, up to its first NUL.
    #[must_use]
    pub fn name_str(&self) -> &str {
        let n = self.name.iter().position(|&c| c == 0).unwrap_or(8);
        core::str::from_utf8(&self.name[..n]).unwrap_or("")
    }
}

/// A validated IPC4 image (base firmware or library).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ipc4Image<'a> {
    /// The extended manifest header.
    pub ext: Ext4Header,
    /// The firmware binary header.
    pub header: FwBinaryHeader,
    /// The library id (0 for the base firmware).
    pub lib_id: u32,
    file: &'a [u8],
    modules_at: usize,
    configs_at: usize,
    configs_len: usize,
}

impl<'a> Ipc4Image<'a> {
    /// `sof_ipc4_fw_parse_ext_man()`, for the base firmware (`lib_id` 0)
    /// or a library, with the platform's `fw_hdr_offset`
    /// ([`MAN4_FW_HDR_OFFSET`] or [`MAN4_FW_HDR_OFFSET_CAVS_1_5`]):
    /// magic, the binary header inside the file, the module entries and
    /// every entry's configurations inside the file.
    pub fn parse(file: &'a [u8], fw_hdr_offset: u32, lib_id: u32) -> Result<Self, ImageError> {
        if file.len() <= EXT4_HDR_SIZE {
            return Err(ImageError::Truncated {
                what: "extended manifest 4",
                need: EXT4_HDR_SIZE + 1,
                have: file.len(),
            });
        }
        let id = u32_at(file, 0);
        if id != EXT_MAN4_MAGIC {
            return Err(ImageError::BadMagic {
                what: "extended manifest 4",
                found: id,
            });
        }
        let ext = Ext4Header {
            len: u32_at(file, 4),
            version_major: u16_at(file, 8),
            version_minor: u16_at(file, 10),
            num_module_entries: u32_at(file, 12),
        };
        // "Invalid firmware size": remaining must exceed len + offset +
        // sizeof(fw_header).
        let hdr_at = (ext.len as usize)
            .checked_add(fw_hdr_offset as usize)
            .ok_or(ImageError::BadSize {
                what: "extended manifest 4 length",
                size: ext.len,
            })?;
        if file.len() <= hdr_at.saturating_add(FW_BINARY_HDR_SIZE) {
            return Err(ImageError::Truncated {
                what: "firmware binary header",
                need: hdr_at.saturating_add(FW_BINARY_HDR_SIZE + 1),
                have: file.len(),
            });
        }
        let h = &file[hdr_at..];
        let mut name = [0; 8];
        name.copy_from_slice(&h[8..16]);
        let header = FwBinaryHeader {
            id: u32_at(h, 0),
            len: u32_at(h, 4),
            name,
            preload_page_count: u32_at(h, 16),
            fw_image_flags: u32_at(h, 20),
            feature_mask: u32_at(h, 24),
            version: Ipc4FwVersion {
                major: u16_at(h, 28),
                minor: u16_at(h, 30),
                hotfix: u16_at(h, 32),
                build: u16_at(h, 34),
            },
            num_module_entries: u32_at(h, 36),
            load_offset: u32_at(h, 48),
        };
        // "Invalid fw_header->len": remaining must exceed it.
        let remaining = file.len() - hdr_at;
        if remaining <= header.len as usize || (header.len as usize) < FW_BINARY_HDR_SIZE {
            return Err(ImageError::BadSize {
                what: "firmware binary header",
                size: header.len,
            });
        }
        let modules_at = hdr_at + header.len as usize;
        let remaining = remaining - header.len as usize;
        let modules_len = (header.num_module_entries as usize)
            .checked_mul(MODULE_ENTRY_SIZE)
            .filter(|&n| n <= remaining)
            .ok_or(ImageError::BadSize {
                what: "module entries",
                size: header.num_module_entries,
            })?;
        let configs_at = modules_at + modules_len;
        let configs_len = remaining - modules_len;
        let img = Self {
            ext,
            header,
            lib_id,
            file,
            modules_at,
            configs_at,
            configs_len,
        };
        // "Invalid module cfg_offset": each entry's configurations inside.
        for i in 0..header.num_module_entries as usize {
            let e = modules_at + i * MODULE_ENTRY_SIZE;
            let cfg_offset = u16_at(file, e + 68) as usize;
            let cfg_count = u16_at(file, e + 70) as usize;
            if cfg_count != 0 && (cfg_offset + cfg_count) * MODULE_CONFIG_SIZE > configs_len {
                return Err(ImageError::BadSize {
                    what: "module cfg_offset",
                    size: cfg_offset as u32,
                });
            }
        }
        if ext.len as usize >= file.len() {
            return Err(ImageError::NoPayload);
        }
        Ok(img)
    }

    /// The offset of what the code loader sends (`ext_man_hdr->len`).
    #[must_use]
    pub const fn payload_offset(&self) -> usize {
        self.ext.len as usize
    }

    /// The bytes the code loader sends.
    #[must_use]
    pub fn payload(&self) -> &'a [u8] {
        &self.file[self.ext.len as usize..]
    }

    /// The module entries, with host ids.
    pub fn modules(&self) -> impl Iterator<Item = ModuleEntry> + '_ {
        (0..self.header.num_module_entries as usize).map(move |i| self.module(i))
    }

    fn module(&self, i: usize) -> ModuleEntry {
        let e = &self.file[self.modules_at + i * MODULE_ENTRY_SIZE..][..MODULE_ENTRY_SIZE];
        let mut name = [0; 8];
        name.copy_from_slice(&e[4..12]);
        let mut uuid = [0; 16];
        uuid.copy_from_slice(&e[12..28]);
        let cfg_offset = u16_at(e, 68) as usize;
        let cfg_count = u16_at(e, 70);
        let config = (cfg_count != 0).then(|| {
            let c = &self.file[self.configs_at + cfg_offset * MODULE_CONFIG_SIZE..]
                [..MODULE_CONFIG_SIZE];
            ModuleConfig {
                par: [u32_at(c, 0), u32_at(c, 4), u32_at(c, 8), u32_at(c, 12)],
                is_bytes: u32_at(c, 16),
                cps: u32_at(c, 20),
                ibs: u32_at(c, 24),
                obs: u32_at(c, 28),
                module_flags: u32_at(c, 32),
                cpc: u32_at(c, 36),
                obls: u32_at(c, 40),
            }
        });
        ModuleEntry {
            id: (i as u32) | (self.lib_id << MOD_LIB_ID_SHIFT),
            name,
            uuid,
            ty: u32_at(e, 28),
            entry_point: u32_at(e, 64),
            affinity_mask: u32_at(e, 72),
            instance_max_count: u16_at(e, 76),
            instance_stack_size: u16_at(e, 78),
            config,
            cfg_count,
        }
    }

    /// `sof_ipc4_find_module_by_uuid()` within this image.
    #[must_use]
    pub fn find(&self, uuid: &[u8; 16]) -> Option<ModuleEntry> {
        if uuid.iter().all(|&b| b == 0) {
            return None;
        }
        self.modules().find(|m| &m.uuid == uuid)
    }

    /// The bytes of the configurations region (for a caller that wants
    /// more than the first configuration of an entry).
    #[must_use]
    pub fn configs(&self) -> &'a [u8] {
        &self.file[self.configs_at..self.configs_at + self.configs_len]
    }
}

// ---------------------------------------------------------------------------
// What a caller hands the loader
// ---------------------------------------------------------------------------

/// Which IPC the image was built for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageKind {
    /// IPC3, with or without an `XMan` manifest.
    Ipc3,
    /// IPC4.
    Ipc4,
}

/// A firmware file as the loader takes it: what to send and what the
/// manifest said.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Image<'a> {
    /// The format.
    pub kind: ImageKind,
    /// `sdev->basefw.payload_offset`.
    pub payload_offset: usize,
    /// The bytes after it: what the code loader DMAs to the ROM.
    pub payload: &'a [u8],
    /// The IPC3 manifest's firmware version and ABI.
    pub ipc3_version: Option<Ipc3FwVersion>,
    /// The IPC4 binary header's version.
    pub ipc4_version: Option<Ipc4FwVersion>,
    /// The IPC3 manifest's cAVS LPRO token.
    pub lpro: bool,
}

impl<'a> Image<'a> {
    /// `snd_sof_load_firmware_raw()` with the IPC's `parse_ext_manifest`.
    /// An IPC3 manifest whose ABI major differs from the host's is refused
    /// (`sof_ipc3_validate_fw_version()`).
    pub fn parse(file: &'a [u8], kind: ImageKind, fw_hdr_offset: u32) -> Result<Self, ImageError> {
        let (offset, v3, v4, lpro) = match kind {
            ImageKind::Ipc3 => match ExtManifest::parse(file)? {
                None => (0, None, None, false),
                Some(m) => {
                    let v = m.fw_version().map(|(v, _)| v);
                    if let Some(v) = v
                        && !v.abi.compatible_with(crate::wire::ipc3::ABI_VERSION)
                    {
                        return Err(ImageError::BadMagic {
                            what: "firmware ABI",
                            found: v.abi.0,
                        });
                    }
                    (m.full_size as usize, v, None, m.cavs_lpro())
                }
            },
            ImageKind::Ipc4 => {
                let i = Ipc4Image::parse(file, fw_hdr_offset, 0)?;
                (i.payload_offset(), None, Some(i.header.version), false)
            }
        };
        if file.len() <= offset {
            return Err(ImageError::NoPayload);
        }
        Ok(Self {
            kind,
            payload_offset: offset,
            payload: &file[offset..],
            ipc3_version: v3,
            ipc4_version: v4,
            lpro,
        })
    }

    /// The ABI the IPC3 manifest declares.
    #[must_use]
    pub fn abi(&self) -> Option<Abi> {
        self.ipc3_version.map(|v| v.abi)
    }
}

/// Builders for test and model images: well-formed files of each kind
/// (the firmware's side of the formats).
pub mod build {
    use super::{
        EXT_MAN_MAGIC, EXT_MAN_VERSION, EXT_MAN4_MAGIC, FW_BINARY_HDR_SIZE, FW_BINARY_MAGIC,
        MODULE_CONFIG_SIZE, MODULE_ENTRY_SIZE, elem,
    };
    use crate::wire::ipc3::FwVersion;

    /// Write an `XMan` manifest with a version element into `out`
    /// followed by `payload`; returns the bytes used (`None`: too small).
    pub fn ipc3(out: &mut [u8], version: &FwVersion, payload: &[u8]) -> Option<usize> {
        let elem_size = 8 + FwVersion::SIZE + 4;
        let full = 16 + elem_size;
        let total = full + payload.len();
        let o = out.get_mut(..total)?;
        o.fill(0);
        o[0..4].copy_from_slice(&EXT_MAN_MAGIC.to_le_bytes());
        o[4..8].copy_from_slice(&(full as u32).to_le_bytes());
        o[8..12].copy_from_slice(&16u32.to_le_bytes());
        o[12..16].copy_from_slice(&EXT_MAN_VERSION.to_le_bytes());
        o[16..20].copy_from_slice(&elem::FW_VERSION.to_le_bytes());
        o[20..24].copy_from_slice(&(elem_size as u32).to_le_bytes());
        o[24..24 + FwVersion::SIZE].copy_from_slice(&version.to_bytes());
        o[full..].copy_from_slice(payload);
        Some(total)
    }

    /// Write an IPC4 image: an `$AE1` header of `ext_len` bytes, `hdr_offset`
    /// bytes of CSE manifest, a binary header named `name` with `modules`
    /// entries (`(name, uuid, cfg)`), then `payload`. Returns the bytes used.
    pub fn ipc4(
        out: &mut [u8],
        ext_len: u32,
        hdr_offset: u32,
        name: &[u8; 8],
        version: [u16; 4],
        modules: &[(&[u8; 8], [u8; 16], bool)],
        payload: &[u8],
    ) -> Option<usize> {
        let hdr_at = ext_len as usize + hdr_offset as usize;
        let mods_at = hdr_at + FW_BINARY_HDR_SIZE;
        let ncfg = modules.iter().filter(|m| m.2).count();
        let cfgs_at = mods_at + modules.len() * MODULE_ENTRY_SIZE;
        let total = cfgs_at + ncfg * MODULE_CONFIG_SIZE + payload.len();
        let o = out.get_mut(..total)?;
        o.fill(0);
        o[0..4].copy_from_slice(&EXT_MAN4_MAGIC.to_le_bytes());
        o[4..8].copy_from_slice(&ext_len.to_le_bytes());
        o[8..10].copy_from_slice(&1u16.to_le_bytes());
        o[12..16].copy_from_slice(&(modules.len() as u32).to_le_bytes());
        let h = &mut o[hdr_at..];
        h[0..4].copy_from_slice(&FW_BINARY_MAGIC.to_le_bytes());
        h[4..8].copy_from_slice(&(FW_BINARY_HDR_SIZE as u32).to_le_bytes());
        h[8..16].copy_from_slice(name);
        for (i, v) in version.iter().enumerate() {
            h[28 + 2 * i..30 + 2 * i].copy_from_slice(&v.to_le_bytes());
        }
        h[36..40].copy_from_slice(&(modules.len() as u32).to_le_bytes());
        let mut cfg = 0u16;
        for (i, (mname, uuid, has_cfg)) in modules.iter().enumerate() {
            let e = &mut o[mods_at + i * MODULE_ENTRY_SIZE..];
            e[0..4].copy_from_slice(&(i as u32).to_le_bytes());
            e[4..12].copy_from_slice(*mname);
            e[12..28].copy_from_slice(uuid);
            e[76..78].copy_from_slice(&1u16.to_le_bytes());
            if *has_cfg {
                e[68..70].copy_from_slice(&cfg.to_le_bytes());
                e[70..72].copy_from_slice(&1u16.to_le_bytes());
                let c = &mut o[cfgs_at + cfg as usize * MODULE_CONFIG_SIZE..];
                c[16..20].copy_from_slice(&(0x100 * (i as u32 + 1)).to_le_bytes());
                cfg += 1;
            }
        }
        o[total - payload.len()..].copy_from_slice(payload);
        Some(total)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::ipc3::{ABI_VERSION, abi_ver};
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    fn v3(abi: u32) -> Ipc3FwVersion {
        Ipc3FwVersion {
            major: 2,
            minor: 9,
            micro: 1,
            build: 3,
            tag: *b"abcd\0\0",
            abi: Abi(abi),
            src_hash: 7,
        }
    }

    #[test]
    fn ipc3_manifest_roundtrip() {
        let mut out = vec![0; 1024];
        let n = build::ipc3(&mut out, &v3(ABI_VERSION), b"CSS-payload!").unwrap();
        let file = &out[..n];
        let m = ExtManifest::parse(file).unwrap().unwrap();
        assert_eq!(m.full_size as usize, n - 12);
        assert_eq!(m.fw_version().unwrap().0, v3(ABI_VERSION));
        let img = Image::parse(file, ImageKind::Ipc3, 0).unwrap();
        assert_eq!(img.payload, b"CSS-payload!");
        assert_eq!(img.abi(), Some(Abi(ABI_VERSION)));
        // No manifest: everything is payload.
        let raw = [0x55u8; 32];
        let img = Image::parse(&raw, ImageKind::Ipc3, 0).unwrap();
        assert_eq!(img.payload_offset, 0);
        // An ABI major mismatch is refused.
        let n = build::ipc3(&mut out, &v3(abi_ver(4, 0, 0)), b"x").unwrap();
        assert!(Image::parse(&out[..n], ImageKind::Ipc3, 0).is_err());
    }

    #[test]
    fn ipc3_manifest_rejects_inconsistent_elements() {
        let mut out = vec![0; 1024];
        let n = build::ipc3(&mut out, &v3(ABI_VERSION), b"pp").unwrap();
        let mut bad = out[..n].to_vec();
        bad[20..24].copy_from_slice(&4u32.to_le_bytes()); // element smaller than its header
        assert!(matches!(
            ExtManifest::parse(&bad),
            Err(ImageError::BadSize { .. })
        ));
        let mut bad = out[..n].to_vec();
        bad[12..16].copy_from_slice(&(2u32 << 24).to_le_bytes());
        assert_eq!(
            ExtManifest::parse(&bad),
            Err(ImageError::ExtManifestVersion(2 << 24))
        );
    }

    #[test]
    fn cavs_config_lpro() {
        let mut f = Vec::new();
        let full: u32 = 16 + 8 + 16;
        f.extend_from_slice(&EXT_MAN_MAGIC.to_le_bytes());
        f.extend_from_slice(&full.to_le_bytes());
        f.extend_from_slice(&16u32.to_le_bytes());
        f.extend_from_slice(&EXT_MAN_VERSION.to_le_bytes());
        f.extend_from_slice(&elem::PLATFORM_CONFIG_DATA.to_le_bytes());
        f.extend_from_slice(&24u32.to_le_bytes());
        for (t, v) in [(0u32, 0u32), (cavs_config::LPRO, 1)] {
            f.extend_from_slice(&t.to_le_bytes());
            f.extend_from_slice(&v.to_le_bytes());
        }
        f.extend_from_slice(b"payload");
        let m = ExtManifest::parse(&f).unwrap().unwrap();
        assert!(m.cavs_lpro());
        assert!(Image::parse(&f, ImageKind::Ipc3, 0).unwrap().lpro);
    }

    fn reef(modules: &[&[(u32, u32, &[u8])]]) -> Vec<u8> {
        let mut body = Vec::new();
        for m in modules {
            let mut blocks = Vec::new();
            for (ty, off, data) in *m {
                blocks.extend_from_slice(&ty.to_le_bytes());
                blocks.extend_from_slice(&(data.len() as u32).to_le_bytes());
                blocks.extend_from_slice(&off.to_le_bytes());
                blocks.extend_from_slice(data);
            }
            body.extend_from_slice(&0u32.to_le_bytes());
            body.extend_from_slice(&(blocks.len() as u32).to_le_bytes());
            body.extend_from_slice(&(m.len() as u32).to_le_bytes());
            body.extend_from_slice(&blocks);
        }
        let mut f = Vec::new();
        f.extend_from_slice(b"Reef");
        f.extend_from_slice(&(body.len() as u32).to_le_bytes());
        f.extend_from_slice(&(modules.len() as u32).to_le_bytes());
        f.extend_from_slice(&1u32.to_le_bytes());
        f.extend_from_slice(&body);
        f
    }

    #[test]
    fn reef_parses_and_walks() {
        let f = reef(&[
            &[
                (1, 0x1000, &[1, 2, 3, 4]),
                (2, 0x2000, &[5, 6, 7, 8, 9, 10, 11, 12]),
            ],
            &[(5, 0, &[0; 4]), (3, 0x40, &[0xaa; 4])],
        ]);
        let r = Reef::parse(&f).unwrap();
        let blocks: Vec<Block<'_>> = r.modules().flat_map(|(_, b)| b).collect();
        assert_eq!(blocks.len(), 4);
        assert_eq!(blocks[0].ty, BlockType::Iram);
        assert_eq!(blocks[1].data.len(), 8);
        assert_eq!(blocks[2].ty, BlockType::Skipped(5));
        assert_eq!(blocks[3].offset, 0x40);
        let mut bad = f.clone();
        bad[4] ^= 1;
        assert!(matches!(
            Reef::parse(&bad),
            Err(ImageError::FileSize { .. })
        ));
        let bad = reef(&[&[(1, 0, &[1, 2, 3])]]);
        assert!(matches!(Reef::parse(&bad), Err(ImageError::BadSize { .. })));
        let bad = reef(&[&[(77, 0, &[1, 2, 3, 4])]]);
        assert_eq!(Reef::parse(&bad), Err(ImageError::BlockType(77)));
    }

    #[test]
    fn ipc4_image_roundtrip() {
        let mut out = vec![0; 0x3000];
        let uuid = [7u8; 16];
        let n = build::ipc4(
            &mut out,
            0x80,
            MAN4_FW_HDR_OFFSET_CAVS_1_5,
            b"ADSPFW\0\0",
            [2, 9, 1, 0x40],
            &[(b"BRNGUP\0\0", [1; 16], false), (b"COPIER\0\0", uuid, true)],
            b"rom-payload",
        )
        .unwrap();
        let file = &out[..n];
        let img = Ipc4Image::parse(file, MAN4_FW_HDR_OFFSET_CAVS_1_5, 0).unwrap();
        assert_eq!(img.header.name_str(), "ADSPFW");
        assert_eq!(img.header.id, FW_BINARY_MAGIC);
        assert_eq!(std::format!("{}", img.header.version), "2.9.1.64");
        assert_eq!(img.payload_offset(), 0x80);
        let mods: Vec<ModuleEntry> = img.modules().collect();
        assert_eq!(mods.len(), 2);
        assert_eq!(mods[1].name_str(), "COPIER");
        assert_eq!(mods[1].config.unwrap().is_bytes, 0x200);
        assert_eq!(img.find(&uuid).unwrap().id, 1);
        assert_eq!(img.find(&[0; 16]), None);
        let lib = Ipc4Image::parse(file, MAN4_FW_HDR_OFFSET_CAVS_1_5, 2).unwrap();
        assert_eq!(lib.modules().nth(1).unwrap().id, (2 << 12) | 1);
        let i = Image::parse(file, ImageKind::Ipc4, MAN4_FW_HDR_OFFSET_CAVS_1_5).unwrap();
        assert_eq!(i.payload.len(), n - 0x80);
        // The wrong platform offset puts the header past the end.
        assert!(Ipc4Image::parse(file, MAN4_FW_HDR_OFFSET, 0).is_err());
    }

    proptest! {
        #[test]
        fn parsers_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..512),
                               off in 0u32..0x400) {
            let _ = ExtManifest::parse(&bytes).map(|m| m.map(|m| m.elements().count()));
            let _ = Reef::parse(&bytes).map(|r| r.modules().flat_map(|(_, b)| b).count());
            let _ = Ipc4Image::parse(&bytes, off, 1).map(|i| i.modules().count());
            let _ = Image::parse(&bytes, ImageKind::Ipc3, 0);
            let _ = Image::parse(&bytes, ImageKind::Ipc4, off);
        }

        /// What was built is what the walk finds, but for the empty blocks.
        /// With any byte changed a file that still parses has all the
        /// modules it promises, and no more data than its length.
        #[test]
        fn reef_walks_find_every_block(
            modules in proptest::collection::vec(
                proptest::collection::vec((0u32..15, any::<u32>(), 0usize..4), 0..4), 0..4),
            at in any::<prop::sample::Index>(),
            v in any::<u8>(),
        ) {
            let bytes = [0x5a; 12];
            let with_data: Vec<Vec<_>> = modules.iter()
                .map(|m| m.iter().map(|&(ty, off, n)| (ty, off, &bytes[..n * 4])).collect())
                .collect();
            let mut f = reef(&with_data.iter().map(Vec::as_slice).collect::<Vec<_>>());
            let found: Vec<Vec<_>> = Reef::parse(&f).unwrap().modules()
                .map(|(_, b)| b.map(|b| (b.offset, b.data)).collect())
                .collect();
            let built: Vec<Vec<_>> = with_data.iter()
                .map(|m| m.iter().filter(|b| !b.2.is_empty()).map(|b| (b.1, b.2)).collect())
                .collect();
            prop_assert_eq!(found, built);

            let at = at.index(f.len());
            f[at] = v;
            if let Ok(r) = Reef::parse(&f) {
                prop_assert_eq!(r.modules().count(), r.num_modules as usize);
                let data: usize = r.modules().flat_map(|(_, b)| b).map(|b| b.data.len()).sum();
                prop_assert!(data <= f.len());
            }
        }

        #[test]
        fn mutated_ipc4_images_never_panic(at in 0usize..0x400, v in any::<u8>()) {
            let mut out = vec![0; 0x800];
            let n = build::ipc4(&mut out, 0x40, 0x100, b"FW\0\0\0\0\0\0", [1, 2, 3, 4],
                &[(b"M\0\0\0\0\0\0\0", [3; 16], true)], b"payload").unwrap();
            let mut f = out[..n].to_vec();
            if at < f.len() { f[at] = v; }
            if let Ok(i) = Ipc4Image::parse(&f, 0x100, 0) {
                prop_assert!(i.payload_offset() < f.len());
                for m in i.modules() { let _ = m.name_str(); }
            }
        }

        #[test]
        fn mutated_ipc3_manifests_never_panic(at in 0usize..100, v in any::<u8>()) {
            let mut out = vec![0; 256];
            let n = build::ipc3(&mut out, &v3(ABI_VERSION), b"payload-bytes").unwrap();
            let mut f = out[..n].to_vec();
            if at < f.len() { f[at] = v; }
            if let Ok(Some(m)) = ExtManifest::parse(&f) {
                prop_assert!(m.full_size as usize <= f.len());
                let total: usize = m.elements().map(|e| e.body.len() + 8).sum();
                prop_assert!(total <= m.full_size as usize);
            }
        }
    }
}
