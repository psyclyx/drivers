//! Command descriptor blocks (SBC-3 / SPC-4), as Linux `include/scsi/scsi_proto.h`
//! names them and `drivers/scsi/sd.c` fills them.

/// Opcodes (`include/scsi/scsi_proto.h`).
pub mod opcode {
    /// TEST UNIT READY.
    pub const TEST_UNIT_READY: u8 = 0x00;
    /// REQUEST SENSE.
    pub const REQUEST_SENSE: u8 = 0x03;
    /// READ (6).
    pub const READ_6: u8 = 0x08;
    /// WRITE (6).
    pub const WRITE_6: u8 = 0x0a;
    /// INQUIRY.
    pub const INQUIRY: u8 = 0x12;
    /// MODE SENSE (6) (Linux `MODE_SENSE`).
    pub const MODE_SENSE: u8 = 0x1a;
    /// START STOP UNIT (Linux `START_STOP`).
    pub const START_STOP: u8 = 0x1b;
    /// PREVENT ALLOW MEDIUM REMOVAL (Linux `ALLOW_MEDIUM_REMOVAL`).
    pub const ALLOW_MEDIUM_REMOVAL: u8 = 0x1e;
    /// READ CAPACITY (10) (Linux `READ_CAPACITY`).
    pub const READ_CAPACITY: u8 = 0x25;
    /// READ (10).
    pub const READ_10: u8 = 0x28;
    /// WRITE (10).
    pub const WRITE_10: u8 = 0x2a;
    /// SYNCHRONIZE CACHE (10).
    pub const SYNCHRONIZE_CACHE: u8 = 0x35;
    /// UNMAP.
    pub const UNMAP: u8 = 0x42;
    /// MODE SENSE (10).
    pub const MODE_SENSE_10: u8 = 0x5a;
    /// READ (16).
    pub const READ_16: u8 = 0x88;
    /// WRITE (16).
    pub const WRITE_16: u8 = 0x8a;
    /// SYNCHRONIZE CACHE (16).
    pub const SYNCHRONIZE_CACHE_16: u8 = 0x91;
    /// SERVICE ACTION IN (16); READ CAPACITY (16) is service action 0x10.
    pub const SERVICE_ACTION_IN_16: u8 = 0x9e;
    /// READ CAPACITY (16) service action (Linux `SAI_READ_CAPACITY_16`).
    pub const SAI_READ_CAPACITY_16: u8 = 0x10;
    /// REPORT LUNS.
    pub const REPORT_LUNS: u8 = 0xa0;
    /// SECURITY PROTOCOL IN.
    pub const SECURITY_PROTOCOL_IN: u8 = 0xa2;
    /// SECURITY PROTOCOL OUT.
    pub const SECURITY_PROTOCOL_OUT: u8 = 0xb5;
    /// ATA PASS-THROUGH (12).
    pub const ATA_12: u8 = 0xa1;
    /// ATA PASS-THROUGH (16).
    pub const ATA_16: u8 = 0x85;
}

/// Which way the data phase moves, if there is one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// No data phase.
    None,
    /// Device to host (Linux `DMA_FROM_DEVICE`).
    In,
    /// Host to device (`DMA_TO_DEVICE`).
    Out,
}

/// A CDB: up to 16 bytes, `len` of them meaningful.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Cdb {
    /// The bytes; those past `len` are zero.
    pub bytes: [u8; 16],
    /// CDB length: 6, 10, 12 or 16.
    pub len: u8,
}

impl Cdb {
    /// The meaningful bytes.
    #[inline]
    #[must_use]
    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len.min(16))]
    }
    /// The opcode.
    #[inline]
    #[must_use]
    pub const fn opcode(&self) -> u8 {
        self.bytes[0]
    }
    /// A CDB from raw bytes (for a model decoding what the host sent).
    #[must_use]
    pub fn from_bytes(b: &[u8]) -> Self {
        let mut bytes = [0u8; 16];
        let n = b.len().min(16);
        bytes[..n].copy_from_slice(&b[..n]);
        Self {
            bytes,
            len: n as u8,
        }
    }
}

/// A command: its CDB, data direction and the bytes the data phase moves
/// (what `scsi_bufflen` and `sc_data_direction` carry in Linux).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Command {
    /// The CDB.
    pub cdb: Cdb,
    /// Data direction.
    pub direction: Direction,
    /// Data phase length in bytes.
    pub data_len: u32,
}

#[inline]
const fn cdb6(b: [u8; 6]) -> Cdb {
    let mut bytes = [0u8; 16];
    let mut i = 0;
    while i < 6 {
        bytes[i] = b[i];
        i += 1;
    }
    Cdb { bytes, len: 6 }
}

#[inline]
const fn cdb10(b: [u8; 10]) -> Cdb {
    let mut bytes = [0u8; 16];
    let mut i = 0;
    while i < 10 {
        bytes[i] = b[i];
        i += 1;
    }
    Cdb { bytes, len: 10 }
}

#[inline]
const fn cdb16(b: [u8; 16]) -> Cdb {
    Cdb { bytes: b, len: 16 }
}

impl Command {
    /// TEST UNIT READY (SPC-4 6.47).
    #[must_use]
    pub const fn test_unit_ready() -> Self {
        Self {
            cdb: cdb6([opcode::TEST_UNIT_READY, 0, 0, 0, 0, 0]),
            direction: Direction::None,
            data_len: 0,
        }
    }

    /// INQUIRY (SPC-4 6.6) for `alloc` bytes of standard data; Linux
    /// `scsi_probe_lun` asks for 36 then the full `additional_length + 5`.
    #[must_use]
    pub const fn inquiry(alloc: u16) -> Self {
        let a = alloc.to_be_bytes();
        Self {
            cdb: cdb6([opcode::INQUIRY, 0, 0, a[0], a[1], 0]),
            direction: Direction::In,
            data_len: alloc as u32,
        }
    }

    /// INQUIRY with EVPD, one Vital Product Data page. SPC-4 6.6.
    #[must_use]
    pub const fn inquiry_page(page: u8, alloc: u16) -> Self {
        let a = alloc.to_be_bytes();
        Self {
            cdb: cdb6([opcode::INQUIRY, 1, page, a[0], a[1], 0]),
            direction: Direction::In,
            data_len: alloc as u32,
        }
    }

    /// REQUEST SENSE (SPC-4 6.39); `desc` asks for descriptor format.
    /// Linux auto-sense uses `US_SENSE_SIZE` (18) fixed-format bytes.
    #[must_use]
    pub const fn request_sense(alloc: u8, desc: bool) -> Self {
        Self {
            cdb: cdb6([opcode::REQUEST_SENSE, desc as u8, 0, 0, alloc, 0]),
            direction: Direction::In,
            data_len: alloc as u32,
        }
    }

    /// READ CAPACITY (10) (SBC-3 5.15): 8 bytes of parameter data.
    #[must_use]
    pub const fn read_capacity10() -> Self {
        Self {
            cdb: cdb10([opcode::READ_CAPACITY, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
            direction: Direction::In,
            data_len: 8,
        }
    }

    /// READ CAPACITY (16) (SBC-3 5.16): `alloc` bytes (Linux
    /// `read_capacity_16` asks for 32, `RC16_LEN`).
    #[must_use]
    pub const fn read_capacity16(alloc: u32) -> Self {
        let a = alloc.to_be_bytes();
        Self {
            cdb: cdb16([
                opcode::SERVICE_ACTION_IN_16,
                opcode::SAI_READ_CAPACITY_16,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
                a[0],
                a[1],
                a[2],
                a[3],
                0,
                0,
            ]),
            direction: Direction::In,
            data_len: alloc,
        }
    }

    const fn rw10(op: u8, lba: u32, blocks: u16, fua: bool, block_len: u32) -> Self {
        let l = lba.to_be_bytes();
        let n = blocks.to_be_bytes();
        Self {
            cdb: cdb10([
                op,
                (fua as u8) << 3,
                l[0],
                l[1],
                l[2],
                l[3],
                0,
                n[0],
                n[1],
                0,
            ]),
            direction: if op == opcode::READ_10 {
                Direction::In
            } else {
                Direction::Out
            },
            data_len: (blocks as u32).saturating_mul(block_len),
        }
    }

    /// READ (10) (SBC-3 5.11) of `blocks` blocks of `block_len` bytes from
    /// `lba`; `fua` sets the Force Unit Access bit (`sd_setup_read_write_cmnd`).
    #[must_use]
    pub const fn read10(lba: u32, blocks: u16, fua: bool, block_len: u32) -> Self {
        Self::rw10(opcode::READ_10, lba, blocks, fua, block_len)
    }

    /// WRITE (10) (SBC-3 5.29).
    #[must_use]
    pub const fn write10(lba: u32, blocks: u16, fua: bool, block_len: u32) -> Self {
        Self::rw10(opcode::WRITE_10, lba, blocks, fua, block_len)
    }

    const fn rw16(op: u8, lba: u64, blocks: u32, fua: bool, block_len: u32) -> Self {
        let l = lba.to_be_bytes();
        let n = blocks.to_be_bytes();
        Self {
            cdb: cdb16([
                op,
                (fua as u8) << 3,
                l[0],
                l[1],
                l[2],
                l[3],
                l[4],
                l[5],
                l[6],
                l[7],
                n[0],
                n[1],
                n[2],
                n[3],
                0,
                0,
            ]),
            direction: if op == opcode::READ_16 {
                Direction::In
            } else {
                Direction::Out
            },
            data_len: blocks.saturating_mul(block_len),
        }
    }

    /// READ (16) (SBC-3 5.13).
    #[must_use]
    pub const fn read16(lba: u64, blocks: u32, fua: bool, block_len: u32) -> Self {
        Self::rw16(opcode::READ_16, lba, blocks, fua, block_len)
    }

    /// WRITE (16) (SBC-3 5.32).
    #[must_use]
    pub const fn write16(lba: u64, blocks: u32, fua: bool, block_len: u32) -> Self {
        Self::rw16(opcode::WRITE_16, lba, blocks, fua, block_len)
    }

    /// SYNCHRONIZE CACHE (10) (SBC-3 5.21); `lba = 0, blocks = 0` flushes
    /// everything (Linux `sd_sync_cache`).
    #[must_use]
    pub const fn synchronize_cache10(lba: u32, blocks: u16) -> Self {
        let l = lba.to_be_bytes();
        let n = blocks.to_be_bytes();
        Self {
            cdb: cdb10([
                opcode::SYNCHRONIZE_CACHE,
                0,
                l[0],
                l[1],
                l[2],
                l[3],
                0,
                n[0],
                n[1],
                0,
            ]),
            direction: Direction::None,
            data_len: 0,
        }
    }

    /// MODE SENSE (6) (SPC-4 6.11) for `page`/`subpage`, `alloc` bytes,
    /// `dbd` disabling block descriptors (Linux `scsi_mode_sense`).
    #[must_use]
    pub const fn mode_sense6(page: u8, subpage: u8, alloc: u8, dbd: bool) -> Self {
        Self {
            cdb: cdb6([
                opcode::MODE_SENSE,
                (dbd as u8) << 3,
                page & 0x3f,
                subpage,
                alloc,
                0,
            ]),
            direction: Direction::In,
            data_len: alloc as u32,
        }
    }

    /// MODE SENSE (10) (SPC-4 6.12).
    #[must_use]
    pub const fn mode_sense10(page: u8, subpage: u8, alloc: u16, dbd: bool) -> Self {
        let a = alloc.to_be_bytes();
        Self {
            cdb: cdb10([
                opcode::MODE_SENSE_10,
                (dbd as u8) << 3,
                page & 0x3f,
                subpage,
                0,
                0,
                0,
                a[0],
                a[1],
                0,
            ]),
            direction: Direction::In,
            data_len: alloc as u32,
        }
    }

    /// START STOP UNIT (SBC-3 5.19): `start` spins up, `load_eject` with
    /// `!start` ejects (Linux `sd_start_stop_device`).
    #[must_use]
    pub const fn start_stop_unit(start: bool, load_eject: bool) -> Self {
        Self {
            cdb: cdb6([
                opcode::START_STOP,
                0,
                0,
                0,
                ((load_eject as u8) << 1) | start as u8,
                0,
            ]),
            direction: Direction::None,
            data_len: 0,
        }
    }

    /// START STOP UNIT with an explicit power condition in byte four.
    /// The caller selects a condition supported by the target.
    #[must_use]
    pub const fn start_stop_power(condition: u8) -> Option<Self> {
        if condition > 0xf {
            return None;
        }
        Some(Self {
            cdb: cdb6([opcode::START_STOP, 0, 0, 0, condition << 4, 0]),
            direction: Direction::None,
            data_len: 0,
        })
    }

    /// UNMAP (SBC-3), with a parameter list length in bytes.
    /// See [`crate::unmap::Plan`] for a checked parameter list.
    #[must_use]
    pub const fn unmap(bytes: u16) -> Self {
        let [hi, lo] = bytes.to_be_bytes();
        Self {
            cdb: cdb10([opcode::UNMAP, 0, 0, 0, 0, 0, 0, hi, lo, 0]),
            direction: Direction::Out,
            data_len: bytes as u32,
        }
    }

    /// SECURITY PROTOCOL IN (SPC-4). Length in bytes, INC_512 clear.
    #[must_use]
    pub const fn security_protocol_in(protocol: u8, specific: u16, bytes: u32) -> Self {
        Self::security(
            opcode::SECURITY_PROTOCOL_IN,
            Direction::In,
            protocol,
            specific,
            bytes,
        )
    }
    /// SECURITY PROTOCOL OUT (SPC-4). Length in bytes, INC_512 clear.
    #[must_use]
    pub const fn security_protocol_out(protocol: u8, specific: u16, bytes: u32) -> Self {
        Self::security(
            opcode::SECURITY_PROTOCOL_OUT,
            Direction::Out,
            protocol,
            specific,
            bytes,
        )
    }
    const fn security(
        op: u8,
        direction: Direction,
        protocol: u8,
        specific: u16,
        bytes: u32,
    ) -> Self {
        let [hi, lo] = specific.to_be_bytes();
        let [a, b, c, d] = bytes.to_be_bytes();
        Self {
            cdb: cdb16([op, protocol, hi, lo, 0, 0, a, b, c, d, 0, 0, 0, 0, 0, 0]).truncated(12),
            direction,
            data_len: bytes,
        }
    }

    /// PREVENT ALLOW MEDIUM REMOVAL (SBC-3 5.9) (Linux `scsi_set_medium_removal`).
    #[must_use]
    pub const fn prevent_allow_medium_removal(prevent: bool) -> Self {
        Self {
            cdb: cdb6([opcode::ALLOW_MEDIUM_REMOVAL, 0, 0, 0, prevent as u8, 0]),
            direction: Direction::None,
            data_len: 0,
        }
    }

    /// REPORT LUNS (SPC-4 6.33) for `alloc` bytes.
    #[must_use]
    pub const fn report_luns(alloc: u32) -> Self {
        let a = alloc.to_be_bytes();
        Self {
            cdb: cdb16([
                opcode::REPORT_LUNS,
                0,
                0,
                0,
                0,
                0,
                a[0],
                a[1],
                a[2],
                a[3],
                0,
                0,
                0,
                0,
                0,
                0,
            ])
            .truncated(12),
            direction: Direction::In,
            data_len: alloc,
        }
    }
}

impl Cdb {
    /// The same bytes with `len` set (for 12-byte CDBs built in a 16-byte
    /// array).
    #[must_use]
    pub const fn truncated(mut self, len: u8) -> Self {
        self.len = len;
        self
    }

    /// Decode the LBA of a READ/WRITE (10)/(16) or SYNCHRONIZE CACHE (10)
    /// CDB (a model's job, and the inverse the tests check).
    #[must_use]
    pub fn lba(&self) -> Option<u64> {
        let b = &self.bytes;
        match self.opcode() {
            opcode::READ_10 | opcode::WRITE_10 | opcode::SYNCHRONIZE_CACHE => {
                Some(u64::from(u32::from_be_bytes([b[2], b[3], b[4], b[5]])))
            }
            opcode::READ_16 | opcode::WRITE_16 | opcode::SYNCHRONIZE_CACHE_16 => {
                Some(u64::from_be_bytes([
                    b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9],
                ]))
            }
            opcode::READ_6 | opcode::WRITE_6 => {
                Some(u64::from(u32::from_be_bytes([0, b[1] & 0x1f, b[2], b[3]])))
            }
            _ => None,
        }
    }

    /// Decode the transfer length in blocks of a READ/WRITE CDB.
    #[must_use]
    pub fn blocks(&self) -> Option<u32> {
        let b = &self.bytes;
        match self.opcode() {
            opcode::READ_10 | opcode::WRITE_10 | opcode::SYNCHRONIZE_CACHE => {
                Some(u32::from(u16::from_be_bytes([b[7], b[8]])))
            }
            opcode::READ_16 | opcode::WRITE_16 | opcode::SYNCHRONIZE_CACHE_16 => {
                Some(u32::from_be_bytes([b[10], b[11], b[12], b[13]]))
            }
            opcode::READ_6 | opcode::WRITE_6 => Some(if b[4] == 0 { 256 } else { u32::from(b[4]) }),
            _ => None,
        }
    }

    /// The FUA bit of a READ/WRITE (10)/(16).
    #[must_use]
    pub const fn fua(&self) -> bool {
        self.bytes[1] & 0x08 != 0
    }

    /// The allocation length a model should honour for the data-in
    /// commands here.
    #[must_use]
    pub fn allocation_length(&self) -> Option<u32> {
        let b = &self.bytes;
        match self.opcode() {
            opcode::INQUIRY => Some(u32::from(u16::from_be_bytes([b[3], b[4]]))),
            opcode::REQUEST_SENSE | opcode::MODE_SENSE => Some(u32::from(b[4])),
            opcode::MODE_SENSE_10 => Some(u32::from(u16::from_be_bytes([b[7], b[8]]))),
            opcode::READ_CAPACITY => Some(8),
            opcode::SERVICE_ACTION_IN_16 if b[1] & 0x1f == opcode::SAI_READ_CAPACITY_16 => {
                Some(u32::from_be_bytes([b[10], b[11], b[12], b[13]]))
            }
            opcode::SECURITY_PROTOCOL_IN if b[4] & 0x80 == 0 => {
                Some(u32::from_be_bytes([b[6], b[7], b[8], b[9]]))
            }
            opcode::REPORT_LUNS => Some(u32::from_be_bytes([b[6], b[7], b[8], b[9]])),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn security_protocol_and_explicit_power_conditions() {
        let cmd = Command::security_protocol_out(0xec, 0x0201, 0x800);
        assert_eq!(
            cmd.cdb.as_bytes(),
            &[0xb5, 0xec, 2, 1, 0, 0, 0, 0, 8, 0, 0, 0]
        );
        assert_eq!(cmd.direction, Direction::Out);
        let cmd = Command::security_protocol_in(0xec, 0x0001, 0x200);
        assert_eq!(
            cmd.cdb.as_bytes(),
            &[0xa2, 0xec, 0, 1, 0, 0, 0, 0, 2, 0, 0, 0]
        );
        assert_eq!(cmd.direction, Direction::In);
        assert_eq!(cmd.cdb.allocation_length(), Some(512));
        assert_eq!(
            Command::start_stop_power(3).unwrap().cdb.as_bytes(),
            &[0x1b, 0, 0, 0, 0x30, 0]
        );
        assert!(Command::start_stop_power(16).is_none());
    }
    use proptest::prelude::*;

    #[test]
    fn linux_shapes() {
        let c = Command::read10(0x0102_0304, 0x0506, true, 512);
        assert_eq!(c.cdb.as_bytes(), &[0x28, 0x08, 1, 2, 3, 4, 0, 5, 6, 0]);
        assert_eq!(c.data_len, 0x0506 * 512);
        assert_eq!(c.direction, Direction::In);
        let c = Command::read_capacity16(32);
        assert_eq!(c.cdb.len, 16);
        assert_eq!(c.cdb.bytes[0], 0x9e);
        assert_eq!(c.cdb.bytes[1], 0x10);
        assert_eq!(c.cdb.bytes[13], 32);
        let c = Command::inquiry(36);
        assert_eq!(c.cdb.as_bytes(), &[0x12, 0, 0, 0, 36, 0]);
        let c = Command::mode_sense6(0x08, 0, 0xff, true);
        assert_eq!(c.cdb.as_bytes(), &[0x1a, 0x08, 0x08, 0, 0xff, 0]);
        let c = Command::report_luns(16);
        assert_eq!(c.cdb.len, 12);
        assert_eq!(c.cdb.allocation_length(), Some(16));
        assert_eq!(Command::test_unit_ready().cdb.lba(), None);
        assert_eq!(
            Command::start_stop_unit(false, true).cdb.as_bytes(),
            &[0x1b, 0, 0, 0, 0x02, 0]
        );
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn rw_roundtrip(lba: u64, blocks: u32, fua: bool, lba32: u32, blocks16: u16) {
            for c in [Command::read16(lba, blocks, fua, 512), Command::write16(lba, blocks, fua, 4096)] {
                prop_assert_eq!(c.cdb.lba(), Some(lba));
                prop_assert_eq!(c.cdb.blocks(), Some(blocks));
                prop_assert_eq!(c.cdb.fua(), fua);
                prop_assert_eq!(Cdb::from_bytes(c.cdb.as_bytes()), c.cdb);
            }
            for c in [Command::read10(lba32, blocks16, fua, 512), Command::write10(lba32, blocks16, fua, 512), Command::synchronize_cache10(lba32, blocks16)] {
                prop_assert_eq!(c.cdb.lba(), Some(u64::from(lba32)));
                prop_assert_eq!(c.cdb.blocks(), Some(u32::from(blocks16)));
            }
            prop_assert_eq!(Command::read10(lba32, blocks16, fua, 512).data_len, u32::from(blocks16) * 512);
        }

        #[test]
        fn alloc_roundtrip(a16: u16, a8: u8, a32: u32, page in 0u8..64, sub: u8) {
            prop_assert_eq!(Command::inquiry(a16).cdb.allocation_length(), Some(u32::from(a16)));
            prop_assert_eq!(Command::request_sense(a8, false).cdb.allocation_length(), Some(u32::from(a8)));
            prop_assert_eq!(Command::mode_sense6(page, sub, a8, true).cdb.allocation_length(), Some(u32::from(a8)));
            prop_assert_eq!(Command::mode_sense10(page, sub, a16, false).cdb.allocation_length(), Some(u32::from(a16)));
            prop_assert_eq!(Command::read_capacity16(a32).cdb.allocation_length(), Some(a32));
            prop_assert_eq!(Command::report_luns(a32).cdb.allocation_length(), Some(a32));
        }
    }
}
