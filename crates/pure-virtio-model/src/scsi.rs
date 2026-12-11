//! The virtio-scsi backend: one disk at a target/LUN, the request-queue
//! protocol, the control queue (TMF and AN), event injection. Decodes with
//! `pure_virtio::scsi::wire` and `pure_scsi`; behaves like QEMU's
//! `virtio-scsi` with one `scsi-hd` for the CDBs the driver issues.

use pure_sim::Bus;
use pure_virtio::scsi::pure_scsi::sense::asc;
use pure_virtio::scsi::pure_scsi::{
    Cdb, Inquiry, PeripheralType, ReadCapacity10, ReadCapacity16, Sense, SenseKey, Status,
    fixed_sense, opcode,
};
use pure_virtio::scsi::wire::{
    self as sw, AnReq, AnResp, CmdReq, CmdResp, REQ_HDR_LEN, RESP_HDR_LEN, TmfReq, config,
};

use crate::Chain;

/// Static virtio-scsi properties.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScsiConfig {
    /// `num_queues`.
    pub num_queues: u32,
    /// `seg_max`.
    pub seg_max: u32,
    /// `max_sectors`.
    pub max_sectors: u32,
    /// `cmd_per_lun`.
    pub cmd_per_lun: u32,
    /// `max_target`.
    pub max_target: u16,
    /// `max_lun`.
    pub max_lun: u32,
    /// The disk's target.
    pub target: u8,
    /// The disk's LUN.
    pub lun: u16,
    /// Blocks on the disk.
    pub blocks: u64,
    /// Bytes per block.
    pub block_size: u32,
    /// Read-only (`WRITE` answers `DATA PROTECT`).
    pub read_only: bool,
}

impl Default for ScsiConfig {
    /// QEMU `virtio-scsi-pci` defaults with a 16 MiB `scsi-hd` at 0:0.
    fn default() -> Self {
        Self {
            num_queues: 2,
            seg_max: 126,
            max_sectors: 0xffff,
            cmd_per_lun: 128,
            max_target: 255,
            max_lun: 16383,
            target: 0,
            lun: 0,
            blocks: (16 << 20) / 512,
            block_size: 512,
            read_only: false,
        }
    }
}

/// The backend's state.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct ScsiState {
    /// The disk.
    pub store: Vec<u8>,
    /// `sense_size` as the driver wrote it.
    pub sense_size: u32,
    /// `cdb_size` as the driver wrote it.
    pub cdb_size: u32,
    /// Task management requests received.
    pub tmfs: Vec<TmfReq>,
    /// Asynchronous notification requests received.
    pub ans: Vec<AnReq>,
    /// Requests handled.
    pub requests: u64,
    /// Requests that did not complete `GOOD`.
    pub errors: u64,
    /// Flushes.
    pub flushes: u64,
    /// Sense for the next `REQUEST SENSE` (and the last `CHECK CONDITION`).
    pub last_sense: Option<Sense>,
}

impl ScsiState {
    pub(crate) fn new(cfg: &ScsiConfig) -> Self {
        Self {
            store: vec![0u8; (cfg.blocks * u64::from(cfg.block_size)) as usize],
            sense_size: sw::SENSE_SIZE as u32,
            cdb_size: sw::CDB_SIZE as u32,
            ..Self::default()
        }
    }

    pub(crate) fn reset(&mut self) {
        self.sense_size = sw::SENSE_SIZE as u32;
        self.cdb_size = sw::CDB_SIZE as u32;
        self.tmfs.clear();
        self.ans.clear();
        self.last_sense = None;
    }

    pub(crate) fn config_image(&self, cfg: &ScsiConfig) -> Vec<u8> {
        let mut b = vec![0u8; config::LEN];
        let put = |b: &mut [u8], at: usize, v: u32| b[at..at + 4].copy_from_slice(&v.to_le_bytes());
        put(&mut b, config::NUM_QUEUES, cfg.num_queues);
        put(&mut b, config::SEG_MAX, cfg.seg_max);
        put(&mut b, config::MAX_SECTORS, cfg.max_sectors);
        put(&mut b, config::CMD_PER_LUN, cfg.cmd_per_lun);
        put(&mut b, config::EVENT_INFO_SIZE, sw::EVENT_LEN as u32);
        put(&mut b, config::SENSE_SIZE, self.sense_size);
        put(&mut b, config::CDB_SIZE, self.cdb_size);
        b[config::MAX_CHANNEL..config::MAX_CHANNEL + 2].copy_from_slice(&0u16.to_le_bytes());
        b[config::MAX_TARGET..config::MAX_TARGET + 2]
            .copy_from_slice(&cfg.max_target.to_le_bytes());
        put(&mut b, config::MAX_LUN, cfg.max_lun);
        b
    }

    pub(crate) fn config_write(&mut self, off: usize, value: u64) {
        match off {
            config::SENSE_SIZE => self.sense_size = value as u32,
            config::CDB_SIZE => self.cdb_size = value as u32,
            _ => {}
        }
    }

    /// Handle one request-queue chain; returns the bytes written into the
    /// in-buffers (response then data-in).
    pub(crate) fn handle_request(
        &mut self,
        bus: &mut Bus,
        chain: &Chain,
        cfg: &ScsiConfig,
        force_failure: bool,
    ) -> u32 {
        self.requests += 1;
        let out = chain.out_bytes(bus);
        let req_len = REQ_HDR_LEN + self.cdb_size as usize;
        let resp_len = RESP_HDR_LEN + self.sense_size as usize;
        let in_cap = chain.in_capacity() as usize;
        let data_in_cap = in_cap.saturating_sub(resp_len);
        let mut resp = CmdResp::default();
        let mut sense: Vec<u8> = Vec::new();
        let mut data_in: Vec<u8> = Vec::new();
        if out.len() < req_len || force_failure {
            resp.response = sw::S_FAILURE;
        } else {
            let hdr = CmdReq::decode(&out[..]);
            let cdb = &out[REQ_HDR_LEN..req_len];
            let data_out = &out[req_len..];
            let (target, lun) = hdr.lun.decode();
            if !hdr.lun.is_single_level() || target != cfg.target {
                resp.response = sw::S_BAD_TARGET;
            } else {
                let lun_ok = lun == cfg.lun;
                let (status, s, d) = self.execute(cdb, data_out, data_in_cap, lun_ok, cfg);
                resp.status = status;
                sense = s;
                data_in = d;
                resp.response = sw::S_OK;
            }
        }
        if resp.status != Status::Good.raw() || resp.response != sw::S_OK {
            self.errors += 1;
        }
        resp.sense_len = sense.len() as u32;
        resp.resid = data_in_cap.saturating_sub(data_in.len()) as u32;
        let mut bytes = resp.encode().to_vec();
        sense.resize(self.sense_size as usize, 0);
        bytes.extend_from_slice(&sense);
        bytes.extend_from_slice(&data_in);
        chain.write_in(bus, &bytes)
    }

    /// Execute `cdb` against the disk: `(status, sense bytes, data-in)`.
    /// Decodes with `pure_scsi`'s CDB accessors, answers like QEMU
    /// `scsi-disk.c` for the commands Linux `sd` issues.
    fn execute(
        &mut self,
        cdb_bytes: &[u8],
        data_out: &[u8],
        in_cap: usize,
        lun_ok: bool,
        cfg: &ScsiConfig,
    ) -> (u8, Vec<u8>, Vec<u8>) {
        let good = |b: &[u8], alloc: u32| {
            let n = (alloc as usize).min(b.len()).min(in_cap);
            (Status::Good.raw(), Vec::new(), b[..n].to_vec())
        };
        let check = |key: SenseKey, asc: u8| {
            (
                Status::CheckCondition.raw(),
                fixed_sense(key, asc, 0).to_vec(),
                Vec::new(),
            )
        };
        let c = Cdb::from_bytes(cdb_bytes);
        let alloc = c.allocation_length().unwrap_or(0);
        if !lun_ok {
            // No such LUN: INQUIRY says so (qualifier 3, type 0x1f),
            // anything else is ILLEGAL REQUEST / LOGICAL UNIT NOT SUPPORTED.
            let out = if c.opcode() == opcode::INQUIRY && c.bytes[1] & 1 == 0 {
                let inq = Inquiry {
                    peripheral_qualifier: 3,
                    peripheral_type: PeripheralType::NoLun,
                    ..disk_inquiry()
                };
                good(&inq.to_bytes(), alloc)
            } else {
                check(SenseKey::IllegalRequest, asc::LUN_NOT_SUPPORTED)
            };
            self.note(&out);
            return out;
        }
        let bs = u64::from(cfg.block_size);
        let rw = || -> Option<(usize, usize)> {
            let (lba, blocks) = (c.lba()?, u64::from(c.blocks()?));
            if lba.checked_add(blocks)? > cfg.blocks {
                return None;
            }
            Some(((lba * bs) as usize, (blocks * bs) as usize))
        };
        let out = match c.opcode() {
            opcode::TEST_UNIT_READY => (Status::Good.raw(), Vec::new(), Vec::new()),
            opcode::REQUEST_SENSE => {
                let s = self.last_sense.take().unwrap_or_default();
                good(&fixed_sense(s.sense_key, s.asc, s.ascq), alloc)
            }
            opcode::INQUIRY if c.bytes[1] & 1 != 0 => {
                if c.bytes[2] == 0 {
                    // Supported VPD pages: just page 0.
                    good(&[0u8, 0, 0, 1, 0], alloc)
                } else {
                    check(SenseKey::IllegalRequest, asc::INVALID_FIELD_IN_CDB)
                }
            }
            opcode::INQUIRY => good(&disk_inquiry().to_bytes(), alloc),
            opcode::READ_CAPACITY => {
                let c = ReadCapacity10 {
                    last_lba: u32::try_from(cfg.blocks - 1).unwrap_or(u32::MAX),
                    block_len: cfg.block_size,
                };
                good(&c.to_bytes(), 8)
            }
            opcode::SERVICE_ACTION_IN_16 if c.bytes[1] & 0x1f == opcode::SAI_READ_CAPACITY_16 => {
                let mut b = [0u8; ReadCapacity16::SIZE];
                b[..8].copy_from_slice(&(cfg.blocks - 1).to_be_bytes());
                b[8..12].copy_from_slice(&cfg.block_size.to_be_bytes());
                good(&b, alloc)
            }
            opcode::MODE_SENSE => {
                // Header only: no block descriptors, WP from the config.
                let wp = if cfg.read_only { 0x80 } else { 0 };
                good(&[3, 0, wp, 0], alloc)
            }
            opcode::READ_10 | opcode::READ_16 => match rw() {
                Some((off, len)) if len <= in_cap => (
                    Status::Good.raw(),
                    Vec::new(),
                    self.store[off..off + len].to_vec(),
                ),
                Some(_) => check(SenseKey::IllegalRequest, asc::INVALID_FIELD_IN_CDB),
                None => check(SenseKey::IllegalRequest, asc::LBA_OUT_OF_RANGE),
            },
            opcode::WRITE_10 | opcode::WRITE_16 => self.write(rw(), data_out, cfg),
            opcode::SYNCHRONIZE_CACHE | opcode::SYNCHRONIZE_CACHE_16 => {
                self.flushes += 1;
                (Status::Good.raw(), Vec::new(), Vec::new())
            }
            _ => check(SenseKey::IllegalRequest, asc::INVALID_OPCODE),
        };
        self.note(&out);
        out
    }

    /// Keep a `CHECK CONDITION`'s sense for the next `REQUEST SENSE`.
    fn note(&mut self, out: &(u8, Vec<u8>, Vec<u8>)) {
        if out.0 == Status::CheckCondition.raw() {
            self.last_sense = Sense::normalize(&out.1[..]);
        }
    }

    fn write(
        &mut self,
        range: Option<(usize, usize)>,
        data_out: &[u8],
        cfg: &ScsiConfig,
    ) -> (u8, Vec<u8>, Vec<u8>) {
        let check = |key: SenseKey, asc: u8| {
            (
                Status::CheckCondition.raw(),
                fixed_sense(key, asc, 0).to_vec(),
                Vec::new(),
            )
        };
        match range {
            None => check(SenseKey::IllegalRequest, asc::LBA_OUT_OF_RANGE),
            Some(_) if cfg.read_only => check(SenseKey::DataProtect, asc::WRITE_PROTECTED),
            Some((_, len)) if data_out.len() < len => {
                check(SenseKey::IllegalRequest, asc::INVALID_FIELD_IN_CDB)
            }
            Some((off, len)) => {
                self.store[off..off + len].copy_from_slice(&data_out[..len]);
                (Status::Good.raw(), Vec::new(), Vec::new())
            }
        }
    }

    /// Handle one control-queue chain (TMF or AN); returns the bytes
    /// written.
    pub(crate) fn handle_control(&mut self, bus: &mut Bus, chain: &Chain, cfg: &ScsiConfig) -> u32 {
        let out = chain.out_bytes(bus);
        if out.len() < 4 {
            return 0;
        }
        let t = u32::from_le_bytes([out[0], out[1], out[2], out[3]]);
        match t {
            sw::T_TMF if out.len() >= sw::TMF_REQ_LEN => {
                let req = TmfReq::decode(&out[..sw::TMF_REQ_LEN]).unwrap();
                self.tmfs.push(req);
                let (target, lun) = req.lun.decode();
                let r = if target != cfg.target || lun != cfg.lun {
                    sw::S_BAD_TARGET
                } else {
                    // Every defined function succeeds on an idle model; the
                    // reserved subtype and CLEAR_ACA are rejected.
                    match req.subtype {
                        sw::TMF_LOGICAL_UNIT_RESET
                        | sw::TMF_I_T_NEXUS_RESET
                        | sw::TMF_ABORT_TASK
                        | sw::TMF_ABORT_TASK_SET
                        | sw::TMF_CLEAR_TASK_SET
                        | sw::TMF_QUERY_TASK
                        | sw::TMF_QUERY_TASK_SET => sw::S_FUNCTION_SUCCEEDED,
                        _ => sw::S_FUNCTION_REJECTED,
                    }
                };
                chain.write_in(bus, &[r])
            }
            sw::T_AN_QUERY | sw::T_AN_SUBSCRIBE if out.len() >= sw::AN_REQ_LEN => {
                let req = AnReq::decode(&out[..sw::AN_REQ_LEN]).unwrap();
                self.ans.push(req);
                let resp = AnResp {
                    event_actual: 0,
                    response: sw::S_OK,
                };
                chain.write_in(bus, &resp.encode())
            }
            _ => chain.write_in(bus, &[sw::S_FAILURE]),
        }
    }
}

/// QEMU `scsi-hd`'s standard INQUIRY data (`scsi_disk_emulate_inquiry`).
fn disk_inquiry() -> Inquiry {
    Inquiry {
        peripheral_type: PeripheralType::Disk,
        peripheral_qualifier: 0,
        removable: false,
        version: 5,
        response_data_format: 2,
        additional_length: 31,
        vendor: *b"QEMU    ",
        product: *b"QEMU HARDDISK   ",
        revision: *b"2.5+",
    }
}
