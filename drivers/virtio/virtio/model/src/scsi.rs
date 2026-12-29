//! The virtio-scsi backend: one disk at a target/LUN, the request-queue
//! protocol, the control queue (TMF and AN), event injection. Decodes the
//! virtio framing with `virtio::scsi::wire`; the disk behind it is
//! `halos-scsi-model`'s target (the same SCSI target the USB and UFS models
//! use), configured as QEMU's `scsi-hd`.

use scsi_model::ScsiModel;
use sim::Bus;
use virtio::scsi::wire::{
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
#[derive(Debug, Clone)]
pub struct ScsiState {
    /// The disk: LUN 0 of a one-unit `scsi-model` target, which this
    /// backend answers for at [`ScsiConfig::target`]:[`ScsiConfig::lun`].
    pub disk: ScsiModel,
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
}

/// The `scsi-model` target for `cfg`: QEMU `scsi-hd`'s identification
/// (`scsi_disk_emulate_inquiry`), no power-on unit attention (the transport
/// tests do not exercise it; QEMU's comes from the bus reset at boot).
fn disk_config(cfg: &ScsiConfig) -> scsi_model::ModelConfig {
    scsi_model::ModelConfig {
        luns: 1,
        blocks: cfg.blocks,
        block_len: cfg.block_size,
        read_only: cfg.read_only,
        power_on_unit_attention: false,
        vendor: *b"QEMU    ",
        product: *b"QEMU HARDDISK   ",
        revision: *b"2.5+",
        ..scsi_model::ModelConfig::default()
    }
}

/// The unit number that does not exist on the one-unit target: what a
/// request for any other LUN reaches.
const NO_SUCH_UNIT: u64 = 1;

impl ScsiState {
    pub(crate) fn new(cfg: &ScsiConfig) -> Self {
        Self {
            disk: ScsiModel::new(disk_config(cfg)),
            sense_size: sw::SENSE_SIZE as u32,
            cdb_size: sw::CDB_SIZE as u32,
            tmfs: Vec::new(),
            ans: Vec::new(),
            requests: 0,
            errors: 0,
        }
    }

    /// The disk's blocks.
    #[must_use]
    pub fn store(&self) -> &[u8] {
        self.disk.store(0)
    }

    /// `SYNCHRONIZE CACHE` commands the disk completed.
    #[must_use]
    pub const fn flushes(&self) -> u64 {
        self.disk.flushes()
    }

    pub(crate) fn reset(&mut self) {
        self.sense_size = sw::SENSE_SIZE as u32;
        self.cdb_size = sw::CDB_SIZE as u32;
        self.tmfs.clear();
        self.ans.clear();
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
                let unit = if lun == cfg.lun { 0 } else { NO_SUCH_UNIT };
                match self.disk.execute(unit, cdb, data_out) {
                    Some(r) => {
                        resp.status = r.status.raw();
                        sense = r.sense;
                        data_in = r.data;
                        data_in.truncate(data_in_cap);
                        resp.response = sw::S_OK;
                    }
                    // The target left: a transport failure, as QEMU
                    // reports a request to an unplugged device.
                    None => resp.response = sw::S_FAILURE,
                }
            }
        }
        if resp.status != ::scsi::Status::Good.raw() || resp.response != sw::S_OK {
            self.errors += 1;
        }
        sense.truncate(self.sense_size as usize);
        resp.sense_len = sense.len() as u32;
        resp.resid = data_in_cap.saturating_sub(data_in.len()) as u32;
        let mut bytes = resp.encode().to_vec();
        sense.resize(self.sense_size as usize, 0);
        bytes.extend_from_slice(&sense);
        bytes.extend_from_slice(&data_in);
        chain.write_in(bus, &bytes)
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
