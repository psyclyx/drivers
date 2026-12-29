//! # halos-scsi-model
//!
//! A software SCSI disk target: one or more logical units with a block
//! store, answering the commands Linux `sd` and the usb-storage, UAS,
//! virtio-scsi and UFS drivers send, the way QEMU's `scsi-disk` and real
//! targets do (SPC-4 / SBC-3). A transport model (a USB Bulk-Only or UAS
//! device, a virtio-scsi queue, a UFS logical unit) unwraps the CDB from
//! its own framing, calls [`ScsiModel::execute`], and wraps the
//! [`Response`] (status, data-in bytes, autosense) back into its framing.
//! Nothing here knows about a bus.
//!
//! Decoding and encoding go through `halos-scsi`'s codecs (`Cdb`
//! accessors, `Inquiry`, `ReadCapacity10/16`, `ModeHeader`,
//! `CachingPage`, `Lun`, `fixed_sense`); the behaviour is written from the
//! standards:
//!
//! | Command | Behaviour |
//! |---------|-----------|
//! | TEST UNIT READY | GOOD, or NOT READY while the unit is not ready |
//! | REQUEST SENSE | a pending unit attention, else the sense latched by the last CHECK CONDITION, else the not-ready state, else NO SENSE; fixed or descriptor format by the `DESC` bit |
//! | INQUIRY | 36 bytes of standard data (qualifier 3 / type `0x1f` for a LUN that does not exist); VPD pages `0x00`, `0x80`, optionally `0xb0` and `0xb2` |
//! | READ CAPACITY (10)/(16) | the last LBA (`0xffff_ffff` in (10) beyond 2^32 blocks) and block length |
//! | READ / WRITE (6)/(10)/(16) | the block store; LBA OUT OF RANGE past the end, DATA PROTECT when write-protected |
//! | MODE SENSE (6)/(10) | header with WP and DPOFUA, a block descriptor unless `DBD`, the Caching page (`0x08`, or all pages `0x3f`) |
//! | UNMAP | Validates the entire parameter list and zeroes discarded logical blocks in RAM |
//! | SYNCHRONIZE CACHE (10)/(16), PREVENT ALLOW MEDIUM REMOVAL | GOOD (flushes are counted) |
//! | START STOP UNIT | `START` makes the unit ready, clearing it stops it |
//! | REPORT LUNS | every LUN, through any LUN |
//! | anything else | ILLEGAL REQUEST, INVALID COMMAND OPERATION CODE |
//!
//! **Unit attention** (SPC-4 5.14): after power-on (unless
//! [`ModelConfig::power_on_unit_attention`] is off) and after
//! [`reset`](ScsiModel::reset) every unit holds POWER ON, RESET, OR BUS
//! DEVICE RESET OCCURRED. The next command other than INQUIRY, REPORT
//! LUNS and REQUEST SENSE gets CHECK CONDITION with it, and that clears
//! it; REQUEST SENSE reports and clears it too.
//!
//! **Faults** ([`Fault`], through [`inject`](ScsiModel::inject)): a unit
//! becoming ready, a medium removed, an unrecoverable read error at an
//! LBA, BUSY for a number of commands, a write-protect switch, a queued
//! unit attention; [`vanish`](ScsiModel::vanish) takes the whole target
//! away ([`execute`](ScsiModel::execute) then returns `None`, which the
//! transport turns into its own "no response").

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use scsi::cdb::{Cdb, opcode};
use scsi::sense::{SenseKey, asc, fixed_sense};
use scsi::{
    CachingPage, Inquiry, Lun, ModeHeader, PeripheralType, ReadCapacity10, ReadCapacity16, Status,
};

/// Additional sense code / qualifier pairs the target reports, beyond the
/// codes in `scsi::sense::asc`.
pub mod ascq {
    /// LOGICAL UNIT IS IN PROCESS OF BECOMING READY (04h/01h).
    pub const BECOMING_READY: (u8, u8) = (0x04, 0x01);
    /// LOGICAL UNIT NOT READY, INITIALIZING COMMAND REQUIRED (04h/02h):
    /// stopped by START STOP UNIT.
    pub const INIT_REQUIRED: (u8, u8) = (0x04, 0x02);
    /// UNRECOVERED READ ERROR (11h/00h).
    pub const UNRECOVERED_READ_ERROR: (u8, u8) = (0x11, 0x00);
    /// POWER ON, RESET, OR BUS DEVICE RESET OCCURRED (29h/00h).
    pub const RESET_OCCURRED: (u8, u8) = (0x29, 0x00);
    /// NOT READY TO READY CHANGE, MEDIUM MAY HAVE CHANGED (28h/00h).
    pub const MEDIUM_CHANGED: (u8, u8) = (0x28, 0x00);
    /// MEDIUM NOT PRESENT (3Ah/00h).
    pub const MEDIUM_NOT_PRESENT: (u8, u8) = (0x3a, 0x00);
}

/// VPD page codes served.
const VPD_SUPPORTED: u8 = 0x00;
const VPD_SERIAL: u8 = 0x80;
/// MODE SENSE "return all pages".
const ALL_PAGES: u8 = 0x3f;
/// Fixed-format sense: VALID bit (byte 0 bit 7, the INFORMATION field is valid).
const SENSE_VALID: u8 = 0x80;
/// Descriptor-format sense, current errors.
const DESC_SENSE: u8 = 0x72;

/// What the target is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Logical units `0..luns` (at least one).
    pub luns: u8,
    /// Logical blocks per unit.
    pub blocks: u64,
    /// Bytes per logical block.
    pub block_len: u32,
    /// Write-protected (MODE SENSE `WP`; writes get DATA PROTECT).
    pub read_only: bool,
    /// INQUIRY `RMB`.
    pub removable: bool,
    /// Caching page `WCE`.
    pub write_cache: bool,
    /// Autosense in descriptor format (`0x72`) instead of fixed (`0x70`).
    pub descriptor_sense: bool,
    /// Every unit starts with a POWER ON unit attention pending, as real
    /// targets and QEMU do. Transport tests that do not exercise it may
    /// turn it off.
    pub power_on_unit_attention: bool,
    /// INQUIRY T10 vendor identification.
    pub vendor: [u8; 8],
    /// INQUIRY product identification.
    pub product: [u8; 16],
    /// INQUIRY product revision level.
    pub revision: [u8; 4],
    /// Unit serial number (VPD page `0x80`); the LUN number is appended.
    pub serial: [u8; 8],
}

impl Default for ModelConfig {
    /// One 1 MiB unit of 512-byte blocks, writable, write cache on, fixed
    /// sense, power-on unit attention.
    fn default() -> Self {
        Self {
            luns: 1,
            blocks: 2048,
            block_len: 512,
            read_only: false,
            removable: false,
            write_cache: true,
            descriptor_sense: false,
            power_on_unit_attention: true,
            vendor: *b"PURE    ",
            product: *b"SCSI DISK       ",
            revision: *b"1.0 ",
            serial: *b"PURE0000",
        }
    }
}

/// Something the test makes happen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Unit `lun` answers media commands with NOT READY, BECOMING READY
    /// for the next `commands` of them.
    BecomingReady {
        /// The unit.
        lun: u64,
        /// How many media commands see it.
        commands: u32,
    },
    /// The medium of unit `lun` is removed (NOT READY, MEDIUM NOT PRESENT)
    /// or, with `present`, inserted again (a MEDIUM CHANGED unit
    /// attention follows).
    Medium {
        /// The unit.
        lun: u64,
        /// Inserted (`true`) or removed.
        present: bool,
    },
    /// Reads of unit `lun` that cover `lba` fail with MEDIUM ERROR,
    /// UNRECOVERED READ ERROR, the LBA in the INFORMATION field.
    MediumError {
        /// The unit.
        lun: u64,
        /// The bad block.
        lba: u64,
    },
    /// The next `commands` commands to any unit get BUSY (no sense).
    Busy {
        /// How many.
        commands: u32,
    },
    /// Set or clear the write-protect switch of unit `lun`.
    WriteProtect {
        /// The unit.
        lun: u64,
        /// Protected?
        on: bool,
    },
    /// Queue a unit attention on unit `lun` (`None`: every unit).
    UnitAttention {
        /// The unit, or all.
        lun: Option<u64>,
        /// ASC/ASCQ (see [`ascq`]).
        code: (u8, u8),
    },
}

/// A command's outcome, for the transport to wrap.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Response {
    /// The status byte.
    pub status: Status,
    /// Data-in, already cut to the CDB's allocation length.
    pub data: Vec<u8>,
    /// Sense data for a CHECK CONDITION (autosense), else empty. The same
    /// sense is also returned by the next REQUEST SENSE.
    pub sense: Vec<u8>,
}

impl Response {
    fn good(mut data: Vec<u8>, alloc: Option<u32>) -> Self {
        if let Some(a) = alloc {
            data.truncate(a as usize);
        }
        Self {
            status: Status::Good,
            data,
            sense: Vec::new(),
        }
    }
    /// GOOD?
    #[must_use]
    pub fn is_good(&self) -> bool {
        self.status == Status::Good
    }
    /// The sense key of a CHECK CONDITION (either format).
    #[must_use]
    pub fn sense_key(&self) -> Option<SenseKey> {
        scsi::Sense::normalize(&self.sense[..]).map(|s| s.sense_key)
    }
    /// ASC/ASCQ of a CHECK CONDITION.
    #[must_use]
    pub fn asc_ascq(&self) -> Option<(u8, u8)> {
        scsi::Sense::normalize(&self.sense[..]).map(|s| (s.asc, s.ascq))
    }
}

/// Sense the target generates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SenseData {
    key: SenseKey,
    code: (u8, u8),
    /// The INFORMATION field (the failing LBA).
    info: Option<u64>,
}

impl SenseData {
    const fn new(key: SenseKey, code: (u8, u8)) -> Self {
        Self {
            key,
            code,
            info: None,
        }
    }

    /// Fixed format (SPC-4 4.5.3), 18 bytes.
    fn fixed(self) -> Vec<u8> {
        let mut b = fixed_sense(self.key, self.code.0, self.code.1);
        if let Some(i) = self.info {
            b[0] |= SENSE_VALID;
            b[3..7].copy_from_slice(&(i as u32).to_be_bytes());
        }
        b.to_vec()
    }

    /// Descriptor format (SPC-4 4.5.2), with an Information descriptor
    /// (type 0) when there is an LBA.
    fn descriptor(self) -> Vec<u8> {
        let mut b = vec![
            DESC_SENSE,
            self.key.raw(),
            self.code.0,
            self.code.1,
            0,
            0,
            0,
            0,
        ];
        if let Some(i) = self.info {
            b.extend_from_slice(&[0x00, 0x0a, SENSE_VALID, 0]);
            b.extend_from_slice(&i.to_be_bytes());
            b[7] = 12;
        }
        b
    }

    fn encode(self, descriptor: bool) -> Vec<u8> {
        if descriptor {
            self.descriptor()
        } else {
            self.fixed()
        }
    }
}

/// Whether a unit can do media access.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Readiness {
    Ready,
    /// NOT READY, BECOMING READY for this many more media commands.
    Becoming(u32),
    /// Stopped by START STOP UNIT.
    Stopped,
    /// No medium.
    NoMedium,
}

/// One logical unit.
#[derive(Debug, Clone)]
struct Unit {
    store: Vec<u8>,
    /// Pending unit attentions, oldest first.
    attentions: Vec<(u8, u8)>,
    /// Sense from the last CHECK CONDITION, for REQUEST SENSE.
    latched: Option<SenseData>,
    readiness: Readiness,
    read_only: bool,
    bad_blocks: Vec<u64>,
}

/// The target: [`ModelConfig::luns`] logical units behind one SCSI target
/// port.
#[derive(Debug, Clone)]
pub struct ScsiModel {
    cfg: ModelConfig,
    units: Vec<Unit>,
    busy: u32,
    present: bool,
    commands: u64,
    flushes: u64,
    unmap: Option<scsi::unmap::Limits>,
    max_blocks: u32,
}

impl ScsiModel {
    /// A target as `cfg` describes, every block zero.
    ///
    /// # Panics
    ///
    /// If `cfg.luns` is zero or the store does not fit in memory.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        assert!(cfg.luns > 0, "a target has at least LUN 0");
        let bytes = usize::try_from(cfg.blocks * u64::from(cfg.block_len))
            .expect("the store fits in memory");
        let unit = Unit {
            store: vec![0; bytes],
            attentions: if cfg.power_on_unit_attention {
                vec![ascq::RESET_OCCURRED]
            } else {
                Vec::new()
            },
            latched: None,
            readiness: Readiness::Ready,
            read_only: cfg.read_only,
            bad_blocks: Vec::new(),
        };
        Self {
            units: vec![unit; usize::from(cfg.luns)],
            cfg,
            busy: 0,
            present: true,
            commands: 0,
            flushes: 0,
            unmap: None,
            max_blocks: 0,
        }
    }

    /// Enable or remove logical block provisioning and UNMAP. Enabled
    /// targets advertise the matching READ CAPACITY(16) and VPD fields.
    pub fn set_unmap(&mut self, limits: Option<scsi::unmap::Limits>) {
        self.unmap = limits;
    }

    /// Set the maximum READ or WRITE transfer length for all units,
    /// in logical blocks. Zero removes the limit. An enabled limit is
    /// always advertised through Block Limits VPD page 0xb0.
    pub fn set_max_blocks(&mut self, blocks: u32) {
        self.max_blocks = blocks;
    }

    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Commands executed (including rejected ones).
    #[must_use]
    pub const fn commands(&self) -> u64 {
        self.commands
    }
    /// SYNCHRONIZE CACHE commands that succeeded.
    #[must_use]
    pub const fn flushes(&self) -> u64 {
        self.flushes
    }
    /// Unit `lun`'s blocks.
    ///
    /// # Panics
    ///
    /// If the unit does not exist.
    #[must_use]
    pub fn store(&self, lun: u64) -> &[u8] {
        &self.units[lun as usize].store
    }
    /// Unit `lun`'s blocks, to preload an image.
    ///
    /// # Panics
    ///
    /// If the unit does not exist.
    pub fn store_mut(&mut self, lun: u64) -> &mut [u8] {
        &mut self.units[lun as usize].store
    }
    /// Does unit `lun` have a unit attention pending?
    #[must_use]
    pub fn unit_attention_pending(&self, lun: u64) -> bool {
        self.unit(lun).is_some_and(|u| !u.attentions.is_empty())
    }
    /// Is the target still answering?
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.present
    }

    /// Make something happen (see [`Fault`]). Faults naming a unit that
    /// does not exist are ignored.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::BecomingReady { lun, commands } => {
                if let Some(u) = self.unit_mut(lun) {
                    u.readiness = Readiness::Becoming(commands);
                }
            }
            Fault::Medium { lun, present } => {
                if let Some(u) = self.unit_mut(lun) {
                    if present {
                        u.readiness = Readiness::Ready;
                        u.attentions.push(ascq::MEDIUM_CHANGED);
                    } else {
                        u.readiness = Readiness::NoMedium;
                    }
                }
            }
            Fault::MediumError { lun, lba } => {
                if let Some(u) = self.unit_mut(lun) {
                    u.bad_blocks.push(lba);
                }
            }
            Fault::Busy { commands } => self.busy = commands,
            Fault::WriteProtect { lun, on } => {
                if let Some(u) = self.unit_mut(lun) {
                    u.read_only = on;
                }
            }
            Fault::UnitAttention { lun, code } => {
                for (i, u) in self.units.iter_mut().enumerate() {
                    if lun.is_none_or(|l| l == i as u64) {
                        u.attentions.push(code);
                    }
                }
            }
        }
    }

    /// A target (or bus) reset: every unit gets a RESET unit attention and
    /// loses its latched sense; media, data and faults stay.
    pub fn reset(&mut self) {
        self.busy = 0;
        for u in &mut self.units {
            u.latched = None;
            if !u.attentions.contains(&ascq::RESET_OCCURRED) {
                u.attentions.push(ascq::RESET_OCCURRED);
            }
        }
    }

    /// The target leaves: [`execute`](Self::execute) returns `None` from now on.
    pub fn vanish(&mut self) {
        self.present = false;
    }

    /// Bytes the data-out phase of `cdb` carries (WRITE data or an UNMAP parameter list), so a
    /// transport knows how much to collect before calling
    /// [`execute`](Self::execute).
    #[must_use]
    pub fn data_out_len(&self, cdb: &[u8]) -> usize {
        let c = Cdb::from_bytes(cdb);
        match c.opcode() {
            opcode::UNMAP => usize::from(u16::from_be_bytes([c.bytes[7], c.bytes[8]])),
            opcode::WRITE_6 | opcode::WRITE_10 | opcode::WRITE_16 => c
                .blocks()
                .map_or(0, |n| n as usize * self.cfg.block_len as usize),
            _ => 0,
        }
    }

    /// Execute one command addressed to `lun` with `data_out` as its
    /// data-out phase. `None` once the target has [vanished](Self::vanish).
    pub fn execute(&mut self, lun: u64, cdb: &[u8], data_out: &[u8]) -> Option<Response> {
        if !self.present {
            return None;
        }
        self.commands += 1;
        if self.busy > 0 {
            self.busy -= 1;
            return Some(Response {
                status: Status::Busy,
                data: Vec::new(),
                sense: Vec::new(),
            });
        }
        let c = Cdb::from_bytes(cdb);
        let alloc = c.allocation_length();
        let op = c.opcode();
        // Any LUN answers INQUIRY (for "no such unit") and REPORT LUNS.
        if op == opcode::REPORT_LUNS {
            return Some(self.report_luns(&c));
        }
        let Some(index) = self.unit(lun).map(|_| lun as usize) else {
            return Some(if op == opcode::INQUIRY && c.bytes[1] & 1 == 0 {
                let inq = Inquiry {
                    peripheral_qualifier: 3,
                    peripheral_type: PeripheralType::NoLun,
                    ..self.inquiry()
                };
                Response::good(inq.to_bytes().to_vec(), alloc)
            } else {
                self.check_without_unit(SenseData::new(
                    SenseKey::IllegalRequest,
                    (asc::LUN_NOT_SUPPORTED, 0),
                ))
            });
        };
        if op != opcode::REQUEST_SENSE {
            self.units[index].latched = None;
        }
        // SPC-4 5.14: a pending unit attention fails the command and is
        // cleared by doing so; INQUIRY, REPORT LUNS and REQUEST SENSE
        // pass.
        if op != opcode::INQUIRY
            && op != opcode::REQUEST_SENSE
            && !self.units[index].attentions.is_empty()
        {
            let code = self.units[index].attentions.remove(0);
            return Some(self.check(index, SenseData::new(SenseKey::UnitAttention, code)));
        }
        let r = match op {
            opcode::TEST_UNIT_READY => self.media(index).map(|()| Response::good(Vec::new(), None)),
            opcode::REQUEST_SENSE => Ok(self.request_sense(index, &c)),
            opcode::INQUIRY => self.inquiry_cmd(&c),
            opcode::READ_CAPACITY => self.media(index).map(|()| {
                let rc = ReadCapacity10 {
                    last_lba: u32::try_from(self.cfg.blocks - 1).unwrap_or(u32::MAX),
                    block_len: self.cfg.block_len,
                };
                Response::good(rc.to_bytes().to_vec(), None)
            }),
            opcode::SERVICE_ACTION_IN_16 if c.bytes[1] & 0x1f == opcode::SAI_READ_CAPACITY_16 => {
                self.media(index).map(|()| {
                    let rc = ReadCapacity16 {
                        last_lba: self.cfg.blocks - 1,
                        block_len: self.cfg.block_len,
                        protection: None,
                        lbs_per_pbs_exp: 0,
                        lowest_aligned: 0,
                        lbpme: self.unmap.is_some(),
                        lbprz: self.unmap.is_some(),
                    };
                    Response::good(rc.to_bytes().to_vec(), alloc)
                })
            }
            opcode::MODE_SENSE | opcode::MODE_SENSE_10 => self.mode_sense(index, &c),
            opcode::READ_6 | opcode::READ_10 | opcode::READ_16 => self.read(index, &c),
            opcode::WRITE_6 | opcode::WRITE_10 | opcode::WRITE_16 => {
                self.write(index, &c, data_out)
            }
            opcode::UNMAP => self.unmap(index, &c, data_out),
            opcode::SYNCHRONIZE_CACHE | opcode::SYNCHRONIZE_CACHE_16 => {
                self.media(index).map(|()| {
                    self.flushes += 1;
                    Response::good(Vec::new(), None)
                })
            }
            opcode::START_STOP => {
                let start = c.bytes[4] & 1 != 0;
                let u = &mut self.units[index];
                if u.readiness != Readiness::NoMedium {
                    u.readiness = if start {
                        Readiness::Ready
                    } else {
                        Readiness::Stopped
                    };
                }
                Ok(Response::good(Vec::new(), None))
            }
            opcode::ALLOW_MEDIUM_REMOVAL => Ok(Response::good(Vec::new(), None)),
            _ => Err(invalid(asc::INVALID_OPCODE)),
        };
        Some(r.unwrap_or_else(|s| self.check(index, s)))
    }

    fn unit(&self, lun: u64) -> Option<&Unit> {
        usize::try_from(lun).ok().and_then(|i| self.units.get(i))
    }
    fn unit_mut(&mut self, lun: u64) -> Option<&mut Unit> {
        usize::try_from(lun)
            .ok()
            .and_then(|i| self.units.get_mut(i))
    }

    fn check(&mut self, index: usize, s: SenseData) -> Response {
        self.units[index].latched = Some(s);
        self.check_without_unit(s)
    }
    fn check_without_unit(&self, s: SenseData) -> Response {
        Response {
            status: Status::CheckCondition,
            data: Vec::new(),
            sense: s.encode(self.cfg.descriptor_sense),
        }
    }

    /// Can the unit do media access? Counts down a becoming-ready fault.
    fn media(&mut self, index: usize) -> Result<(), SenseData> {
        let u = &mut self.units[index];
        let code = match u.readiness {
            Readiness::Ready => return Ok(()),
            Readiness::Becoming(0) => {
                u.readiness = Readiness::Ready;
                return Ok(());
            }
            Readiness::Becoming(n) => {
                u.readiness = Readiness::Becoming(n - 1);
                ascq::BECOMING_READY
            }
            Readiness::Stopped => ascq::INIT_REQUIRED,
            Readiness::NoMedium => ascq::MEDIUM_NOT_PRESENT,
        };
        Err(SenseData::new(SenseKey::NotReady, code))
    }

    fn inquiry(&self) -> Inquiry {
        Inquiry {
            peripheral_type: PeripheralType::Disk,
            peripheral_qualifier: 0,
            removable: self.cfg.removable,
            // SPC-4.
            version: 0x06,
            response_data_format: 2,
            additional_length: (Inquiry::SIZE - 5) as u8,
            vendor: self.cfg.vendor,
            product: self.cfg.product,
            revision: self.cfg.revision,
        }
    }

    fn inquiry_cmd(&self, c: &Cdb) -> Result<Response, SenseData> {
        let alloc = c.allocation_length();
        let (evpd, page) = (c.bytes[1] & 1 != 0, c.bytes[2]);
        match (evpd, page) {
            (false, 0) => Ok(Response::good(self.inquiry().to_bytes().to_vec(), alloc)),
            (true, VPD_SUPPORTED) => {
                let mut pages = vec![0, VPD_SUPPORTED, 0, 2, VPD_SUPPORTED, VPD_SERIAL];
                if self.unmap.is_some() || self.max_blocks != 0 {
                    pages.push(0xb0);
                }
                if self.unmap.is_some() {
                    pages.push(0xb2);
                }
                pages[3] = (pages.len() - 4) as u8;
                Ok(Response::good(pages, alloc))
            }
            (true, scsi::vpd::BLOCK_LIMITS) if self.unmap.is_some() || self.max_blocks != 0 => {
                let mut b = vec![0; 64];
                b[..4].copy_from_slice(&[0, 0xb0, 0, 60]);
                b[8..12].copy_from_slice(&self.max_blocks.to_be_bytes());
                if let Some(limits) = self.unmap {
                    b[20..24].copy_from_slice(&limits.blocks.to_be_bytes());
                    b[24..28].copy_from_slice(&limits.descriptors.to_be_bytes());
                    b[28..32].copy_from_slice(&limits.granularity.to_be_bytes());
                    if let Some(alignment) = limits.alignment {
                        b[32..36].copy_from_slice(&(0x8000_0000 | alignment).to_be_bytes());
                    }
                }
                Ok(Response::good(b, alloc))
            }
            (true, scsi::vpd::PROVISIONING) if self.unmap.is_some() => {
                Ok(Response::good(vec![0, 0xb2, 0, 4, 0, 0x84, 2, 0], alloc))
            }
            (true, VPD_SERIAL) => {
                let mut b = vec![0, VPD_SERIAL, 0, 0];
                b.extend_from_slice(&self.cfg.serial);
                b[3] = (b.len() - 4) as u8;
                Ok(Response::good(b, alloc))
            }
            _ => Err(invalid(asc::INVALID_FIELD_IN_CDB)),
        }
    }

    fn request_sense(&mut self, index: usize, c: &Cdb) -> Response {
        let descriptor = c.bytes[1] & 1 != 0;
        let u = &mut self.units[index];
        let s = if u.attentions.is_empty() {
            match u.latched.take() {
                Some(s) => s,
                None => match u.readiness {
                    Readiness::Ready => SenseData::new(SenseKey::NoSense, (0, 0)),
                    Readiness::Becoming(_) => {
                        SenseData::new(SenseKey::NotReady, ascq::BECOMING_READY)
                    }
                    Readiness::Stopped => SenseData::new(SenseKey::NotReady, ascq::INIT_REQUIRED),
                    Readiness::NoMedium => {
                        SenseData::new(SenseKey::NotReady, ascq::MEDIUM_NOT_PRESENT)
                    }
                },
            }
        } else {
            SenseData::new(SenseKey::UnitAttention, u.attentions.remove(0))
        };
        Response::good(s.encode(descriptor), c.allocation_length())
    }

    fn report_luns(&self, c: &Cdb) -> Response {
        let alloc = c.allocation_length().unwrap_or(0);
        if alloc < 16 {
            return self.check_without_unit(invalid(asc::INVALID_FIELD_IN_CDB));
        }
        let mut b = Vec::with_capacity(8 + 8 * self.units.len());
        b.extend_from_slice(&(8 * self.units.len() as u32).to_be_bytes());
        b.extend_from_slice(&[0; 4]);
        for i in 0..self.units.len() {
            b.extend_from_slice(&Lun::from_u64(i as u64).0);
        }
        Response::good(b, Some(alloc))
    }

    fn mode_sense(&self, index: usize, c: &Cdb) -> Result<Response, SenseData> {
        let ten = c.opcode() == opcode::MODE_SENSE_10;
        let dbd = c.bytes[1] & 0x08 != 0;
        let page = c.bytes[2] & 0x3f;
        if page != CachingPage::CODE && page != ALL_PAGES {
            return Err(invalid(asc::INVALID_FIELD_IN_CDB));
        }
        let caching = CachingPage {
            write_cache_enabled: self.cfg.write_cache,
            read_cache_disabled: false,
            dpofua: true,
        };
        let mut body = Vec::new();
        if !dbd {
            // Short block descriptor (SBC-3 6.4.2): blocks (saturating at
            // 2^24 - 1), reserved, block length.
            let n = u32::try_from(self.cfg.blocks.min(0xff_ffff)).unwrap_or(0xff_ffff);
            body.push(0);
            body.extend_from_slice(&n.to_be_bytes()[1..]);
            body.push(0);
            body.extend_from_slice(&self.cfg.block_len.to_be_bytes()[1..]);
        }
        let bdl = body.len() as u16;
        body.extend_from_slice(&caching.to_bytes());
        let wp = if self.units[index].read_only { 0x80 } else { 0 };
        let header = ModeHeader {
            data_length: 0,
            medium_type: 0,
            device_specific: wp | 0x10,
            block_descriptor_length: bdl,
            header_len: if ten { 8 } else { 4 },
        };
        let mut b = if ten {
            let h = ModeHeader {
                data_length: (8 + body.len() - 2) as u16,
                ..header
            };
            h.to_bytes10().to_vec()
        } else {
            let h = ModeHeader {
                data_length: (4 + body.len() - 1) as u16,
                ..header
            };
            h.to_bytes6().to_vec()
        };
        b.extend_from_slice(&body);
        Ok(Response::good(b, c.allocation_length()))
    }

    /// The byte range of a READ/WRITE, or LBA OUT OF RANGE.
    fn range(&self, c: &Cdb) -> Result<(u64, usize, usize), SenseData> {
        let (lba, blocks) = (c.lba().unwrap_or(0), u64::from(c.blocks().unwrap_or(0)));
        if self.max_blocks != 0 && blocks > u64::from(self.max_blocks) {
            return Err(invalid(asc::INVALID_FIELD_IN_CDB));
        }
        match lba.checked_add(blocks) {
            Some(end) if end <= self.cfg.blocks => {}
            _ => return Err(invalid(asc::LBA_OUT_OF_RANGE)),
        }
        let bl = u64::from(self.cfg.block_len);
        Ok((lba, (lba * bl) as usize, (blocks * bl) as usize))
    }

    fn read(&mut self, index: usize, c: &Cdb) -> Result<Response, SenseData> {
        self.media(index)?;
        let (lba, off, len) = self.range(c)?;
        let blocks = (len / self.cfg.block_len as usize) as u64;
        let u = &self.units[index];
        if let Some(&bad) = u
            .bad_blocks
            .iter()
            .filter(|&&b| b >= lba && b < lba + blocks)
            .min()
        {
            return Err(SenseData {
                info: Some(bad),
                ..SenseData::new(SenseKey::MediumError, ascq::UNRECOVERED_READ_ERROR)
            });
        }
        Ok(Response::good(u.store[off..off + len].to_vec(), None))
    }

    fn unmap(&mut self, index: usize, c: &Cdb, data_out: &[u8]) -> Result<Response, SenseData> {
        self.media(index)?;
        if self.units[index].read_only {
            return Err(SenseData::new(
                SenseKey::DataProtect,
                (asc::WRITE_PROTECTED, 0),
            ));
        }
        let Some(limits) = self.unmap else {
            return Err(invalid(asc::INVALID_OPCODE));
        };
        if c.len != 10 || c.bytes[1] != 0 {
            return Err(invalid(asc::INVALID_FIELD_IN_CDB));
        }
        let count = usize::from(u16::from_be_bytes([c.bytes[7], c.bytes[8]]));
        if count != 0 {
            let list = data_out
                .get(..count)
                .ok_or_else(|| invalid(asc::INVALID_FIELD_IN_PARAMETER_LIST))?;
            let ranges = scsi::unmap::decode(list, self.cfg.blocks).map_err(|e| {
                invalid(if e == scsi::unmap::Error::Range {
                    asc::LBA_OUT_OF_RANGE
                } else {
                    asc::INVALID_FIELD_IN_PARAMETER_LIST
                })
            })?;
            if ranges.len() > limits.descriptors as usize
                || ranges.clone().map(|r| u64::from(r.blocks)).sum::<u64>()
                    > u64::from(limits.blocks)
            {
                return Err(invalid(asc::INVALID_FIELD_IN_PARAMETER_LIST));
            }
            let size = u64::from(self.cfg.block_len);
            for range in ranges {
                let start = (range.lba * size) as usize;
                let len = (u64::from(range.blocks) * size) as usize;
                self.units[index].store[start..start + len].fill(0);
            }
        }
        Ok(Response::good(Vec::new(), None))
    }

    fn write(&mut self, index: usize, c: &Cdb, data_out: &[u8]) -> Result<Response, SenseData> {
        self.media(index)?;
        let (_, off, len) = self.range(c)?;
        let u = &mut self.units[index];
        if u.read_only {
            return Err(SenseData::new(
                SenseKey::DataProtect,
                (asc::WRITE_PROTECTED, 0),
            ));
        }
        if data_out.len() < len {
            return Err(invalid(asc::INVALID_FIELD_IN_CDB));
        }
        u.store[off..off + len].copy_from_slice(&data_out[..len]);
        Ok(Response::good(Vec::new(), None))
    }
}

/// ILLEGAL REQUEST with `asc`.
const fn invalid(asc: u8) -> SenseData {
    SenseData::new(SenseKey::IllegalRequest, (asc, 0))
}

#[cfg(test)]
mod tests;
