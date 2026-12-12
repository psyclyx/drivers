//! The model's Fusion mode: the firmware side of `megaraid_sas_fusion.c`'s
//! interface, written from the MPI2/MegaRAID structure definitions.

use std::time::Duration;

use hw::{BusAddr, ByteSource, Instant, Segment};
use megaraid_sas::quirks::AdapterType;
use megaraid_sas::regs::{self, FUSION_DOORBELL_BUSY, ScratchPad1};
use megaraid_sas::wire::frame::{cmd, off as mfi};
use megaraid_sas::wire::mpt::{
    self, FusionIocInit, IO_FRAME_SIZE, MEGASAS_REQ_DESCRIPT_FLAGS_MFA,
    MR_RAID_FLAGS_IO_SUB_TYPE_SYSTEM_PD, ctx, function, off, request_kind,
};
use megaraid_sas::wire::{Dcmd, Header, MfiStatus};
use mpi2::desc::{ReplyDescriptor, RequestWord};
use mpi2::hdr;
use mpi2::ioc_init::{IOC_INIT_REQUEST_BYTES, IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE, RDPQ_ENTRY_BYTES};
use mpi2::scsi_io::{self, control};
use mpi2::sge::{IEEE_SGE_BYTES, ieee};
use scsi::Status;
use sim::Bus;

use crate::{Executed, MegasasModel, Pending, gather, scatter};

/// A Fusion controller's properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FusionModel {
    /// Thunderbolt, Invader, Ventura or Aero.
    pub generation: AdapterType,
    /// Reply queues the firmware takes (scratch pad 1).
    pub reply_queues: u8,
    /// `MR_RDPQ_MODE_OFFSET` (ignored on Thunderbolt, which has no field).
    pub rdpq: bool,
    /// Aero: atomic descriptors after IOC INIT (scratch pad 1 bit 24).
    pub atomic: bool,
    /// `MR_CAN_HANDLE_SYNC_CACHE_OFFSET` before IOC INIT.
    pub sync_cache: bool,
    /// Scratch pad 2's current queue depth before Ventura (0: none, the
    /// status word's count stands).
    pub queue_depth: u16,
    /// How long the doorbell busy bit stays set after a doorbell write.
    pub doorbell_busy: Duration,
}

impl FusionModel {
    /// A controller of `generation` with 8 reply queues, RDPQ (where the
    /// generation has it), atomic descriptors on Aero, sync cache support.
    #[must_use]
    pub fn new(generation: AdapterType) -> Self {
        Self {
            generation,
            reply_queues: 8,
            rdpq: generation != AdapterType::Thunderbolt,
            atomic: generation == AdapterType::Aero,
            sync_cache: true,
            queue_depth: 0,
            doorbell_busy: Duration::from_micros(100),
        }
    }
    fn v2(&self) -> bool {
        matches!(self.generation, AdapterType::Ventura | AdapterType::Aero)
    }
    fn invader(&self) -> bool {
        self.generation != AdapterType::Thunderbolt
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Done {
    msix: u8,
    smid: u16,
    mpt: Option<u64>,
    data_length: u32,
}

#[derive(Debug, Clone, Copy)]
struct Ring {
    base: u64,
    head: u32,
    host: u32,
}

#[derive(Debug, Clone)]
struct Init {
    request_base: u64,
    depth: u32,
    sense_high: u32,
    queues: Vec<Ring>,
}

/// The firmware's Fusion state.
#[derive(Debug, Clone, Default)]
pub(crate) struct FusionState {
    init: Option<Init>,
    low: Option<u32>,
    busy_until: Option<Instant>,
    atomic_posts: u32,
    descriptor_posts: u32,
}

impl FusionState {
    pub(crate) fn forget(&mut self) {
        self.init = None;
        self.low = None;
    }
    pub(crate) fn any_pending(&self) -> bool {
        self.init
            .as_ref()
            .is_some_and(|i| i.queues.iter().any(|r| r.head != r.host))
    }
    pub(crate) fn pending_vectors(&self) -> Vec<u16> {
        self.init.as_ref().map_or_else(Vec::new, |i| {
            i.queues
                .iter()
                .enumerate()
                .filter(|(_, r)| r.head != r.host)
                .map(|(n, _)| n as u16)
                .collect()
        })
    }
}

/// What a Fusion SCSI request did.
struct ScsiDone {
    status: MfiStatus,
    ex_status: u8,
    data_length: u32,
    target: (bool, u8, u8),
}

impl MegasasModel {
    fn fmodel(&self) -> FusionModel {
        self.cfg.fusion.expect("fusion mode")
    }

    /// The reply queues set up by IOC INIT: (count, depth, ring addresses).
    #[must_use]
    pub fn fusion_queues(&self) -> Option<(u32, Vec<BusAddr>)> {
        self.fstate
            .init
            .as_ref()
            .map(|i| (i.depth, i.queues.iter().map(|r| BusAddr(r.base)).collect()))
    }
    /// `SystemRequestFrameBaseAddress` from IOC INIT.
    #[must_use]
    pub fn request_base(&self) -> Option<BusAddr> {
        self.fstate.init.as_ref().map(|i| BusAddr(i.request_base))
    }
    /// Request descriptors taken at `inbound_low_queue_port` (a 64-bit
    /// write, or its two dwords low then high) and atomically at
    /// `inbound_single_queue_port`.
    #[must_use]
    pub fn descriptor_posts(&self) -> (u32, u32) {
        (self.fstate.descriptor_posts, self.fstate.atomic_posts)
    }

    fn sp1(&self) -> u32 {
        let f = self.fmodel();
        let q = u32::from(f.reply_queues.max(1) - 1);
        let mut v = ScratchPad1(0);
        v = if f.invader() {
            v.with(ScratchPad1::MAX_REPLY_QUEUES_EXT, q)
        } else {
            v.with(ScratchPad1::MAX_REPLY_QUEUES, q & 0x1f)
        };
        // 8 units of 128 bytes: a 1 KiB chain frame.
        v = v.with(ScratchPad1::MAX_CHAIN_SIZE, 8);
        if f.rdpq && f.invader() {
            v = v.with(ScratchPad1::RDPQ_MODE, 1);
        }
        let bit24 = if self.fstate.init.is_some() && f.generation == AdapterType::Aero {
            f.atomic
        } else {
            f.sync_cache
        };
        v = v.with(ScratchPad1::SYNC_CACHE_OR_ATOMIC, u32::from(bit24));
        v.with(ScratchPad1::DMA_64BIT, 1).0
    }

    pub(crate) fn read_fusion(&mut self, o: usize) -> u32 {
        let f = self.fmodel();
        match o {
            o if o == regs::OUTBOUND_SCRATCH_PAD_0.offset => self.status_word(),
            o if o == regs::OUTBOUND_SCRATCH_PAD_1.offset => self.sp1(),
            o if o == regs::OUTBOUND_SCRATCH_PAD_2.offset => {
                if f.v2() {
                    0
                } else {
                    u32::from(f.queue_depth)
                }
            }
            o if o == regs::DOORBELL.offset => {
                if self.fstate.busy_until.is_some_and(|t| self.now < t) {
                    FUSION_DOORBELL_BUSY
                } else {
                    0
                }
            }
            o if o == regs::OUTBOUND_INTR_STATUS.offset => self.intr_status,
            o if o == regs::OUTBOUND_INTR_MASK.offset => self.intr_mask,
            o if o == regs::FUSION_HOST_DIAG.offset => self.diag.raw(),
            _ => 0,
        }
    }

    pub(crate) fn write_fusion(&mut self, bus: &mut Bus, o: usize, v: u32) {
        let f = self.fmodel();
        let sup = regs::SUP_REPLY_POST_HOST_INDEX.offset;
        match o {
            o if o == regs::DOORBELL.offset => {
                self.doorbell(v);
                self.fstate.busy_until = Some(self.now + f.doorbell_busy);
            }
            o if o == regs::OUTBOUND_INTR_STATUS.offset => self.intr_status &= !v,
            o if o == regs::OUTBOUND_INTR_MASK.offset => self.intr_mask = v,
            o if o == regs::FUSION_SEQ_OFFSET.offset => self.diag_seq(v),
            o if o == regs::FUSION_HOST_DIAG.offset => self.diag_write(v),
            o if o == regs::INBOUND_LOW_QUEUE_PORT.offset => self.fstate.low = Some(v),
            o if o == regs::INBOUND_HIGH_QUEUE_PORT.offset => {
                if let Some(lo) = self.fstate.low.take() {
                    self.fstate.descriptor_posts += 1;
                    self.post_desc(bus, u64::from(lo) | u64::from(v) << 32);
                }
            }
            o if o == regs::INBOUND_SINGLE_QUEUE_PORT.offset => {
                if f.generation == AdapterType::Aero && f.atomic && self.fstate.init.is_some() {
                    self.fstate.atomic_posts += 1;
                    self.post_desc(bus, u64::from(v));
                }
            }
            o if o == regs::REPLY_POST_HOST_INDEX.offset => self.host_index((v >> 24) as u8, v),
            o if o >= sup && o < sup + 16 * 0x10 && (o - sup).is_multiple_of(0x10) => {
                let n = ((o - sup) / 0x10) as u8;
                self.host_index(n * 8 + ((v >> 24) & 7) as u8, v);
            }
            _ => {}
        }
    }

    fn host_index(&mut self, msix: u8, v: u32) {
        if let Some(i) = self.fstate.init.as_mut()
            && let Some(r) = i.queues.get_mut(usize::from(msix))
        {
            r.host = (v & 0xff_ffff) % i.depth;
        }
    }

    /// A 64-bit descriptor arrived (two dwords count as one post).
    fn post_desc(&mut self, bus: &mut Bus, w: u64) {
        if self.killed
            || self.state == megaraid_sas::regs::FwState::Fault
            || self.reset_until.is_some()
        {
            return;
        }
        let d = RequestWord::decode(w);
        if request_kind(d) == MEGASAS_REQ_DESCRIPT_FLAGS_MFA {
            let frame = (w & 0xffff_ff00) | (w >> 32) << 32;
            let mut hb = [0u8; 64];
            bus.read(BusAddr(frame), &mut hb);
            let h = Header::parse(&hb[..]);
            let status = if h.cmd == cmd::INIT {
                self.exec_ioc_init(bus, &hb)
            } else {
                MfiStatus::INVALID_CMD
            };
            self.record(h.cmd, d, None, None, status);
            self.pending.push_back(Pending {
                at: self.now + self.cfg.completion_latency,
                frame,
                context: h.context,
                post: false,
                status,
                scsi_status: 0,
                sense_len: 0,
                fusion: None,
            });
            return;
        }
        let Some(init) = self.fstate.init.as_ref() else {
            return;
        };
        if d.smid == 0 {
            return;
        }
        let fa = init.request_base + u64::from(d.smid) * IO_FRAME_SIZE as u64;
        let mut fb = [0u8; IO_FRAME_SIZE];
        bus.read(BusAddr(fa), &mut fb);
        let operational = self.state == megaraid_sas::regs::FwState::Operational;
        match fb[hdr::FUNCTION] {
            function::PASSTHRU_IO_REQUEST => {
                let (mfa, _, _) = mpt::ieee_sge(&fb[..], off::SGL, 0);
                let mut hb = [0u8; 64];
                bus.read(BusAddr(mfa), &mut hb);
                let h = Header::parse(&hb[..]);
                let mut opcode = None;
                let status = match h.cmd {
                    cmd::DCMD if operational => {
                        let dc = Dcmd::parse(&hb[..]);
                        opcode = Some(dc.opcode);
                        self.exec_dcmd(bus, &dc)
                    }
                    cmd::DCMD => MfiStatus(0x32),
                    _ => MfiStatus::INVALID_CMD,
                };
                self.record(h.cmd, d, opcode, None, status);
                self.pending.push_back(Pending {
                    at: self.now + self.cfg.completion_latency,
                    frame: mfa,
                    context: h.context,
                    post: true,
                    status,
                    scsi_status: 0,
                    sense_len: 0,
                    fusion: Some(Done {
                        msix: d.msix,
                        smid: d.smid,
                        mpt: None,
                        data_length: 0,
                    }),
                });
            }
            function::LD_IO_REQUEST | mpi2::function::SCSI_IO_REQUEST => {
                let r = if operational {
                    self.exec_mpt_scsi(bus, &fb)
                } else {
                    ScsiDone {
                        status: MfiStatus(0x32),
                        ex_status: 0,
                        data_length: 0,
                        target: (false, 0, 0),
                    }
                };
                self.record(fb[hdr::FUNCTION], d, None, Some(r.target), r.status);
                self.pending.push_back(Pending {
                    at: self.now + self.cfg.completion_latency,
                    frame: fa,
                    context: u32::from(d.smid),
                    post: true,
                    status: r.status,
                    scsi_status: r.ex_status,
                    sense_len: 0,
                    fusion: Some(Done {
                        msix: d.msix,
                        smid: d.smid,
                        mpt: Some(fa),
                        data_length: r.data_length,
                    }),
                });
            }
            f => {
                self.record(f, d, None, None, MfiStatus::INVALID_CMD);
            }
        }
    }

    fn record(
        &mut self,
        c: u8,
        d: RequestWord,
        opcode: Option<u32>,
        scsi: Option<(bool, u8, u8)>,
        status: MfiStatus,
    ) {
        self.executed.push(Executed {
            cmd: c,
            desc: Some((request_kind(d), d.msix, d.smid)),
            opcode,
            context: u32::from(d.smid),
            frames: 1,
            scsi,
            status,
        });
    }

    fn exec_ioc_init(&mut self, bus: &mut Bus, hb: &[u8]) -> MfiStatus {
        let f = self.fmodel();
        if self.state != megaraid_sas::regs::FwState::Ready {
            return MfiStatus(0x32);
        }
        let at = u64::from(hb.u32_at(mfi::W18)) | u64::from(hb.u32_at(mfi::W1C)) << 32;
        let mut rb = [0u8; IOC_INIT_REQUEST_BYTES];
        bus.read(BusAddr(at), &mut rb);
        let Some(req) = FusionIocInit::parse(&rb[..]) else {
            return MfiStatus::INVALID_PARAMETER;
        };
        let count = u32::from(req.msix_vectors.max(1));
        let depth = u32::from(req.reply_depth);
        if count > u32::from(f.reply_queues)
            || depth == 0
            || depth % 16 != 0
            || depth <= u32::from(self.cfg.fw_cmds) / 2
        {
            return MfiStatus::INVALID_PARAMETER;
        }
        let rdpq = req.msg_flags & IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE != 0;
        if rdpq && !(f.rdpq && f.invader()) {
            return MfiStatus::INVALID_PARAMETER;
        }
        let queues = (0..count as usize)
            .map(|i| Ring {
                base: if rdpq {
                    bus.read_u64_le(BusAddr(req.reply_base + (i * RDPQ_ENTRY_BYTES) as u64))
                } else {
                    req.reply_base + (i as u64) * u64::from(depth) * 8
                },
                head: 0,
                host: 0,
            })
            .collect();
        self.fstate.init = Some(Init {
            request_base: req.request_base,
            depth,
            sense_high: req.sense_high,
            queues,
        });
        self.state = megaraid_sas::regs::FwState::Operational;
        MfiStatus::OK
    }

    /// The SGL of a request frame: main entries, then the chain.
    #[allow(clippy::many_single_char_names)] // address, length, flags, as in the SGE
    fn mpt_sgl(&self, bus: &Bus, fb: &[u8], n: usize) -> Option<Vec<Segment>> {
        let mut out = Vec::with_capacity(n);
        let mut i = 0;
        let mut last_flags = 0;
        while out.len() < n {
            if i >= mpt::MAX_SGE_IN_MAIN {
                return None;
            }
            let (a, l, fl) = mpt::ieee_sge(fb, off::SGL, i);
            if fl & ieee::CHAIN_ELEMENT != 0 {
                let mut c = vec![0u8; l as usize];
                bus.read(BusAddr(a), &mut c);
                for j in 0..(l as usize / IEEE_SGE_BYTES) {
                    if out.len() == n {
                        break;
                    }
                    let (a, l, fl) = mpt::ieee_sge(&c[..], 0, j);
                    out.push(Segment::new(BusAddr(a), l));
                    last_flags = fl;
                }
                break;
            }
            out.push(Segment::new(BusAddr(a), l));
            last_flags = fl;
            i += 1;
        }
        if out.len() != n {
            return None;
        }
        // Invader and later end the list explicitly.
        if n > 0 && self.fmodel().invader() && last_flags & ieee::END_OF_LIST == 0 {
            return None;
        }
        Some(out)
    }

    fn exec_mpt_scsi(&mut self, bus: &mut Bus, fb: &[u8]) -> ScsiDone {
        let f = self.fmodel();
        let rc = off::RAID_CONTEXT;
        let n = if f.v2() {
            usize::from(fb.u16_at(rc + ctx::NUM_SGE_V2) & 0xfff)
        } else {
            usize::from(fb[rc + ctx::NUM_SGE_V1]) | usize::from(fb[rc + ctx::NUM_SGE_EXT_V1]) << 8
        };
        let cdb_len = usize::from(fb.u16_at(scsi_io::off::IO_FLAGS) & 0x3f).min(16);
        let cdb = fb[scsi_io::off::CDB..scsi_io::off::CDB + cdb_len].to_vec();
        let lun = fb[scsi_io::off::LUN + 1];
        let bad = |target| ScsiDone {
            status: MfiStatus::DEVICE_NOT_FOUND,
            ex_status: 0,
            data_length: 0,
            target,
        };
        let (logical, target) = if fb[hdr::FUNCTION] == function::LD_IO_REQUEST {
            let dh = fb.u16_at(scsi_io::off::DEV_HANDLE);
            if dh != fb.u16_at(rc + ctx::VD_TGT_ID) || dh > 255 {
                return bad((true, dh as u8, cdb.first().copied().unwrap_or(0)));
            }
            (true, dh as u8)
        } else {
            let sub = fb[rc + ctx::RAID_FLAGS] >> 4;
            let t = fb.u16_at(rc + ctx::VD_TGT_ID);
            if sub != MR_RAID_FLAGS_IO_SUB_TYPE_SYSTEM_PD || t > 255 {
                // An LD fast path needs a RAID map the model does not have.
                return bad((true, t as u8, cdb.first().copied().unwrap_or(0)));
            }
            (false, t as u8)
        };
        let info = (logical, target, cdb.first().copied().unwrap_or(0));
        let Some(segs) = self.mpt_sgl(bus, fb, n) else {
            return ScsiDone {
                status: MfiStatus::INVALID_PARAMETER,
                ex_status: 0,
                data_length: 0,
                target: info,
            };
        };
        let disks = if logical {
            if lun != 0 {
                return bad(info);
            }
            &mut self.lds
        } else {
            &mut self.pds
        };
        let Some(disk) = disks.get_mut(usize::from(target)) else {
            return bad(info);
        };
        let write = fb.u32_at(scsi_io::off::CONTROL) & control::WRITE != 0;
        let out = if write {
            let want = disk.data_out_len(&cdb);
            let mut d = vec![0u8; want];
            gather(bus, &segs, &mut d);
            d
        } else {
            Vec::new()
        };
        let Some(rsp) = disk.execute(u64::from(lun), &cdb, &out) else {
            return bad(info);
        };
        let moved = if write {
            out.len()
        } else {
            let room: usize = segs.iter().map(|s| s.len as usize).sum();
            let n = rsp.data.len().min(room);
            scatter(bus, &segs, &rsp.data[..n]);
            n
        };
        match rsp.status {
            Status::Good => ScsiDone {
                status: MfiStatus::OK,
                ex_status: 0,
                data_length: moved as u32,
                target: info,
            },
            st => {
                if !rsp.sense.is_empty() {
                    let hi = self.fstate.init.as_ref().map_or(0, |i| i.sense_high);
                    let lo = fb.u32_at(scsi_io::off::SENSE_LOW);
                    let n = rsp
                        .sense
                        .len()
                        .min(usize::from(fb[scsi_io::off::SENSE_LENGTH]));
                    bus.write(
                        BusAddr(u64::from(lo) | u64::from(hi) << 32),
                        &rsp.sense[..n],
                    );
                }
                ScsiDone {
                    status: MfiStatus::SCSI_DONE_WITH_ERROR,
                    ex_status: st.raw(),
                    data_length: moved as u32,
                    target: info,
                }
            }
        }
    }

    pub(crate) fn complete_fusion(&mut self, bus: &mut Bus, p: &Pending, d: Done) {
        match d.mpt {
            Some(fa) => {
                let rc = fa + off::RAID_CONTEXT as u64;
                bus.write(
                    BusAddr(rc + ctx::EX_STATUS as u64),
                    &[p.scsi_status, p.status.0],
                );
                bus.write_u32_le(
                    BusAddr(fa + scsi_io::off::DATA_LENGTH as u64),
                    d.data_length,
                );
            }
            None => bus.write(BusAddr(p.frame + mfi::CMD_STATUS as u64), &[p.status.0]),
        }
        if p.post {
            self.post_reply(bus, d.msix, d.smid);
        }
    }

    /// Post a SCSI I/O success descriptor for `smid` on queue `msix`.
    pub(crate) fn post_reply(&mut self, bus: &mut Bus, msix: u8, smid: u16) {
        let Some(i) = self.fstate.init.as_mut() else {
            return;
        };
        let depth = i.depth;
        let Some(r) = i.queues.get_mut(usize::from(msix)) else {
            return;
        };
        bus.write_u64_le(
            BusAddr(r.base + u64::from(r.head) * 8),
            ReplyDescriptor::Success { msix, smid }.encode(),
        );
        r.head = (r.head + 1) % depth;
        if r.head == r.host {
            self.overflows += 1;
        }
        self.intr_status |= 1;
    }
}
