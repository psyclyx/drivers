//! The two command interfaces of a MegaRAID controller, behind
//! [`Transport`].
//!
//! The firmware state machine, the doorbells, the DCMDs, the interrupt
//! masks and the reset ladder are one protocol across every generation
//! (`megaraid_sas_base.c`); how a command reaches the firmware is not:
//!
//! * [`Mfi`] (xscale, ppc, gen2, skinny): the host posts an MFI frame's
//!   address to the inbound queue port (`fire_cmd`); INIT carries a reply
//!   queue of 32-bit contexts.
//! * [`Fusion`] (Thunderbolt, Invader, Ventura, Aero:
//!   `megaraid_sas_fusion.c`): the host posts a 64-bit request descriptor
//!   naming an SMID whose 256-byte MPT frame sits at
//!   `request_base + smid * 256`; DCMDs travel as MFI frames chained from
//!   an MPT pass-through frame; INIT is an MPI2 IOC INIT request carried by
//!   an MFI INIT frame; completions come back as reply descriptors on one
//!   queue per MSI-X vector.
//!
//! The [`Controller`](crate::Controller) is generic over the transport and
//! runs Linux's control sequences once for both; the data path is the
//! transport's own queue type ([`IoQueue`](crate::io::IoQueue),
//! [`FusionQueue`](crate::fusion::FusionQueue)), and the reset ladder
//! reaches the queues through [`Queues`].

use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};

use crate::error::{Fault, Invalid, Result};
use crate::fusion::{FusionGeometry, FusionInit, MAX_REPLY_QUEUES};
use crate::io::{Completion, ReplyQueue, below_4g, fire, need_len};
use crate::quirks::{Board, Chip, ChipInfo, FusionInfo};
use crate::regs::{DOORBELL, FUSION_DOORBELL_BUSY, FwStatus, OUTBOUND_SCRATCH_PAD_1, ScratchPad1};
use crate::wire::frame::{FRAME_ALIGN, off};
use crate::wire::mpt::{
    self, IO_FRAME_SIZE, IOC_INIT_REQUEST_SIZE, MPI2_IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE,
    MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO, RDPQ_ENTRY_BYTES, RDPQ_MAX_INDEX_IN_ONE_CHUNK,
    RequestDescriptor,
};
use crate::wire::{MfiStatus, SgeFormat};

/// The context the MFI control frame carries: no data-path tag
/// ([`crate::io::MAX_SLOTS`] and above) ever equals it.
pub const CONTROL_CONTEXT: u32 = 0xffff;

/// One command interface. Every method is a plain register or memory
/// access sequence; the waits are the [`Controller`](crate::Controller)'s.
pub trait Transport {
    /// The register handle.
    type Regs: Mmio;
    /// What INIT needs from the data path's queues
    /// ([`ReplyQueue`] for MFI, [`FusionInit`] for Fusion).
    type Init;
    /// Linux posts outstanding I/O again after an online controller reset
    /// (MFI: `megasas_issue_pending_cmds_again()`); otherwise it returns
    /// it to the OS for requeueing first (Fusion: `megasas_reset_fusion()`).
    const REISSUES: bool;
    /// A failed reset attempt is followed by another, up to
    /// [`Retries::ocr`](crate::Retries::ocr) (Fusion's `for (i = 0; i <
    /// max_reset_tries; i++) .. continue`); otherwise the adapter is killed
    /// (MFI).
    const RETRIES_FAILED_RESET: bool;

    /// The register handle.
    fn regs(&self) -> &Self::Regs;
    /// The instance template's row.
    fn chip(&self) -> &ChipInfo;
    /// Control memory may sit above 4 GiB (Linux's coherent mask).
    fn control_64bit(&self) -> bool;
    /// The most logical drives a list may name (`fw_supported_vd_count`).
    fn max_lds(&self) -> u32;
    /// The firmware is READY with this status word (scratch pads are
    /// read now).
    fn on_ready(&mut self, status: FwStatus);
    /// Fusion's doorbell busy bit; never set on MFI.
    fn doorbell_busy(&self) -> bool;
    /// Write `frame` as the control MFI frame and hand it to the firmware
    /// (`issue_dcmd`: `megasas_issue_dcmd()` / `megasas_issue_dcmd_fusion()`),
    /// fenced.
    fn issue_polled<B: Barrier + ?Sized>(&mut self, b: &B, frame: &[u8]);
    /// The control frame's `cmd_status` (synced for the CPU).
    fn polled_status(&self) -> MfiStatus;
    /// Encode and post INIT for `init` (`megasas_issue_init_mfi()`,
    /// `megasas_ioc_init_fusion()`), fenced; its status is then polled
    /// like any control frame. `now_ms` is Fusion's `TimeStamp`.
    fn post_init<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        init: &Self::Init,
        now_ms: u64,
    ) -> Result<()>;
    /// INIT completed OK.
    fn on_initialized(&mut self);
}

/// The data path's queues as the reset ladder sees them
/// ([`IoQueue`](crate::io::IoQueue) for MFI,
/// [`FusionQueues`](crate::fusion::FusionQueues) for Fusion).
pub trait Queues {
    /// What INIT needs (the transport's [`Transport::Init`]).
    type Init;
    /// Commands outstanding.
    fn in_flight(&self) -> u32;
    /// Reap every completion posted so far.
    fn reap<B: Barrier + ?Sized>(&mut self, b: &B, done: &mut impl FnMut(Completion));
    /// Return every queue to its post-reset state (indices zero, reply
    /// memory cleared), keeping outstanding tags; what INIT needs.
    fn reset(&mut self) -> Self::Init;
    /// After INIT: post outstanding commands again; the tags posted.
    fn reissue<B: Barrier + ?Sized>(&mut self, b: &B) -> u64;
    /// Release every outstanding command, reporting each to `done` as
    /// [`Outcome::Requeue`](crate::Outcome::Requeue); how many.
    fn requeue(&mut self, done: &mut impl FnMut(Completion)) -> u32;
    /// Release every outstanding command silently (the adapter is dead).
    fn abandon(&mut self);
}

// ---------------------------------------------------------------------------
// MFI
// ---------------------------------------------------------------------------

/// Bytes of the MFI control frame: an INIT frame and its queue info.
pub const MFI_CONTROL_BYTES: usize = 2 * crate::wire::frame::MEGAMFI_FRAME_SIZE;

/// The MFI frame interface: registers, the chip template, the control
/// frame.
#[derive(Debug)]
pub struct Mfi<M, D> {
    regs: M,
    frame: D,
    chip: ChipInfo,
}

impl<M: Mmio, D: DmaBuffer> Mfi<M, D> {
    /// Over the first memory BAR and a control frame
    /// ([`MFI_CONTROL_BYTES`], 256-byte aligned, below 4 GiB). Touches
    /// nothing.
    pub fn new(regs: M, frame: D, board: &Board) -> Result<Self> {
        let chip = match board.chip {
            Chip::Fusion => return Err(Invalid::Interface { fusion: true }.into()),
            c => ChipInfo::of(c).ok_or(Invalid::Interface { fusion: true })?,
        };
        need_len(&frame, MFI_CONTROL_BYTES)?;
        if !frame.bus_addr().is_aligned(FRAME_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: FRAME_ALIGN }.into());
        }
        below_4g(&frame)?;
        Ok(Self { regs, frame, chip })
    }
    /// Give back the control frame.
    pub fn into_buffer(self) -> D {
        self.frame
    }
}

impl<M: Mmio, D: DmaBuffer> Transport for Mfi<M, D> {
    type Regs = M;
    type Init = ReplyQueue;
    const REISSUES: bool = true;
    const RETRIES_FAILED_RESET: bool = false;

    fn regs(&self) -> &M {
        &self.regs
    }
    fn chip(&self) -> &ChipInfo {
        &self.chip
    }
    fn control_64bit(&self) -> bool {
        false
    }
    fn max_lds(&self) -> u32 {
        crate::wire::dcmd::MAX_LOGICAL_DRIVES
    }
    fn on_ready(&mut self, _: FwStatus) {}
    fn doorbell_busy(&self) -> bool {
        false
    }
    fn issue_polled<B: Barrier + ?Sized>(&mut self, b: &B, frame: &[u8]) {
        self.frame.write_bytes(0, frame);
        self.frame.sync_for_device(0, frame.len());
        b.fence(Fence::DmaWrite);
        fire(&self.regs, &self.chip, self.frame.bus_addr().0, 0);
    }
    fn polled_status(&self) -> MfiStatus {
        self.frame.sync_for_cpu(off::CMD_STATUS, 1);
        MfiStatus(self.frame.read_u8(off::CMD_STATUS))
    }
    fn post_init<B: Barrier + ?Sized>(&mut self, b: &B, init: &ReplyQueue, _: u64) -> Result<()> {
        let bytes = crate::wire::frame::init_frame(
            CONTROL_CONTEXT,
            self.frame.bus_addr().0,
            &init.queue_info(),
        );
        self.issue_polled(b, &bytes);
        Ok(())
    }
    fn on_initialized(&mut self) {}
}

// ---------------------------------------------------------------------------
// Fusion
// ---------------------------------------------------------------------------

/// Bytes of the Fusion request pool's head the controller owns: SMID 0
/// (never posted; its address is `SystemRequestFrameBaseAddress`) and
/// [`CONTROL_SMID`].
pub const SMID_HEAD_BYTES: usize = 2 * IO_FRAME_SIZE;
/// The SMID of the control path's pass-through frame.
pub const CONTROL_SMID: u16 = 1;
/// The first SMID a data queue may own.
pub const FIRST_QUEUE_SMID: u16 = 2;
/// Offset of the control MFI frame (DCMDs, the INIT frame) in the
/// Fusion control buffer.
pub const MFI_FRAME_AT: usize = 0;
/// Offset of the IOC INIT request.
pub const IOC_INIT_AT: usize = 0x100;
/// Offset of the RDPQ array.
pub const RDPQ_AT: usize = 0x200;
/// Bytes of the Fusion control buffer.
pub const FUSION_CONTROL_BYTES: usize = RDPQ_AT + MAX_REPLY_QUEUES * RDPQ_ENTRY_BYTES;

/// The Fusion (MPT) interface: registers, the generation row, the request
/// pool's head (SMIDs 0 and 1), the control buffer (MFI frame, IOC INIT
/// request, RDPQ array), and what the scratch pads said.
#[derive(Debug)]
pub struct Fusion<M, D> {
    regs: M,
    head: D,
    control: D,
    chip: ChipInfo,
    generation: FusionInfo,
    geo: Option<FusionGeometry>,
    atomic: bool,
    sync_cache: bool,
}

impl<M: Mmio, D: DmaBuffer> Fusion<M, D> {
    /// Over the first memory BAR, the request pool's head
    /// ([`SMID_HEAD_BYTES`], 16-byte aligned: its address is the pool base
    /// every queue's frames are placed from) and the control buffer
    /// ([`FUSION_CONTROL_BYTES`], 256-byte aligned). Before Ventura both
    /// must sit below 4 GiB. Touches nothing.
    pub fn new(regs: M, head: D, control: D, board: &Board) -> Result<Self> {
        let Some(generation) = FusionInfo::of(board.adapter) else {
            return Err(Invalid::Interface { fusion: false }.into());
        };
        need_len(&head, SMID_HEAD_BYTES)?;
        need_len(&control, FUSION_CONTROL_BYTES)?;
        if !head.bus_addr().is_aligned(16) {
            return Err(Invalid::BufferMisaligned { align: 16 }.into());
        }
        if !control.bus_addr().is_aligned(FRAME_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: FRAME_ALIGN }.into());
        }
        if !generation.control_64bit {
            below_4g(&head)?;
            below_4g(&control)?;
        }
        Ok(Self {
            regs,
            head,
            control,
            chip: crate::quirks::FUSION_CHIP,
            generation,
            geo: None,
            atomic: false,
            sync_cache: false,
        })
    }

    /// The generation row.
    #[must_use]
    pub const fn generation(&self) -> &FusionInfo {
        &self.generation
    }
    /// What the firmware reported while READY; `None` before.
    #[must_use]
    pub const fn geometry(&self) -> Option<FusionGeometry> {
        self.geo
    }
    /// `SystemRequestFrameBaseAddress`.
    #[must_use]
    pub fn request_base(&self) -> BusAddr {
        self.head.bus_addr()
    }
    /// `atomic_desc_support`: after IOC INIT the firmware takes 32-bit
    /// request descriptors at `inbound_single_queue_port` (Aero).
    #[must_use]
    pub const fn atomic_descriptors(&self) -> bool {
        self.atomic
    }
    /// `fw_sync_cache_support`: SYNCHRONIZE CACHE to an LD goes to the
    /// firmware (otherwise Linux completes it in the driver).
    #[must_use]
    pub const fn sync_cache(&self) -> bool {
        self.sync_cache
    }
    /// Give back the request pool head and the control buffer.
    pub fn into_buffers(self) -> (D, D) {
        (self.head, self.control)
    }

    fn sp1(&self) -> ScratchPad1 {
        self.regs.read(OUTBOUND_SCRATCH_PAD_1)
    }

    /// Check what the queues offer IOC INIT against what the firmware
    /// takes; the address `ReplyDescriptorPostQueueAddress` carries.
    fn reply_base(&mut self, geo: &FusionGeometry, init: &FusionInit) -> Result<u64> {
        let n = usize::from(init.count);
        let bad = || Err(Invalid::ReplyQueues.into());
        if n == 0
            || n > usize::from(geo.reply_queues)
            || init.present != (1u32 << n) - 1
            || init.duplicate
            || init.sense_mixed
            || init.depth != geo.reply_depth
        {
            return bad();
        }
        let bytes = u64::from(geo.reply_depth) * mpt::REPLY_DESC_BYTES as u64;
        let first = init.reply[0];
        let hi = first >> 32;
        // linux: megasas_check_same_4gb_region(): one pool (non-RDPQ), or
        // each chunk of 16 queues, within one 4 GiB region.
        for &r in &init.reply[..n] {
            if r >> 32 != hi || (r + bytes - 1) >> 32 != hi {
                return bad();
            }
            if !self.generation.control_64bit && r + bytes > 1 << 32 {
                return bad();
            }
        }
        if !geo.rdpq {
            // linux: megasas_alloc_reply_fusion(): one pool, queue i at
            // i * reply_alloc_sz.
            for (i, &r) in init.reply[..n].iter().enumerate() {
                if r != first + i as u64 * bytes {
                    return bad();
                }
            }
            return Ok(first);
        }
        self.control
            .zero(RDPQ_AT, MAX_REPLY_QUEUES * RDPQ_ENTRY_BYTES);
        for (i, &r) in init.reply[..n].iter().enumerate() {
            self.control.write_u64_le(RDPQ_AT + i * RDPQ_ENTRY_BYTES, r);
        }
        self.control
            .sync_for_device(RDPQ_AT, MAX_REPLY_QUEUES * RDPQ_ENTRY_BYTES);
        Ok(self.control.bus_addr().0 + RDPQ_AT as u64)
    }
}

impl<M: Mmio, D: DmaBuffer> Transport for Fusion<M, D> {
    type Regs = M;
    type Init = FusionInit;
    const REISSUES: bool = false;
    const RETRIES_FAILED_RESET: bool = true;

    fn regs(&self) -> &M {
        &self.regs
    }
    fn chip(&self) -> &ChipInfo {
        &self.chip
    }
    fn control_64bit(&self) -> bool {
        self.generation.control_64bit
    }
    fn max_lds(&self) -> u32 {
        // linux: support_max_255lds is announced at IOC INIT.
        crate::wire::dcmd::MAX_LOGICAL_DRIVES_EXT as u32
    }
    fn on_ready(&mut self, status: FwStatus) {
        let sp1 = self.sp1();
        let sp2: u32 = self.regs.read(crate::regs::OUTBOUND_SCRATCH_PAD_2);
        self.geo = Some(FusionGeometry::compute(
            self.generation,
            status,
            sp1,
            sp2,
            self.head.bus_addr(),
        ));
    }
    fn doorbell_busy(&self) -> bool {
        let d: u32 = self.regs.read(DOORBELL);
        d & FUSION_DOORBELL_BUSY != 0
    }
    fn issue_polled<B: Barrier + ?Sized>(&mut self, b: &B, frame: &[u8]) {
        // linux: build_mpt_mfi_pass_thru() at the control SMID, then
        // megasas_fire_cmd_fusion() with a SCSI I/O descriptor on queue 0.
        self.control.write_bytes(MFI_FRAME_AT, frame);
        self.control.sync_for_device(MFI_FRAME_AT, frame.len());
        let pt = mpt::mfi_passthru(self.control.bus_addr().0 + MFI_FRAME_AT as u64);
        let at = usize::from(CONTROL_SMID) * IO_FRAME_SIZE;
        self.head.write_bytes(at, &pt);
        self.head.sync_for_device(at, IO_FRAME_SIZE);
        b.fence(Fence::DmaWrite);
        let d = RequestDescriptor::new(MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO, 0, CONTROL_SMID, 0);
        crate::fusion::post_descriptor(&self.regs, self.atomic, d);
    }
    fn polled_status(&self) -> MfiStatus {
        self.control.sync_for_cpu(MFI_FRAME_AT + off::CMD_STATUS, 1);
        MfiStatus(self.control.read_u8(MFI_FRAME_AT + off::CMD_STATUS))
    }
    fn post_init<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        init: &FusionInit,
        now_ms: u64,
    ) -> Result<()> {
        let Some(geo) = self.geo else {
            return Err(Invalid::ReplyQueues.into());
        };
        let sp1 = self.sp1();
        // linux: megasas_ioc_init_fusion(): "Firmware downgrade *NOT
        // SUPPORTED* from RDPQ mode to non RDPQ mode".
        if geo.rdpq && !sp1.is_set(ScratchPad1::RDPQ_MODE) {
            return Err(Fault::RdpqDowngrade.into());
        }
        self.sync_cache = sp1.is_set(ScratchPad1::SYNC_CACHE_OR_ATOMIC);
        self.atomic = false;
        let reply_base = self.reply_base(&geo, init)?;
        let req = mpt::IocInit {
            msg_flags: if geo.rdpq {
                MPI2_IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE
            } else {
                0
            },
            msix_vectors: if init.msix { init.count } else { 0 },
            reply_depth: geo.reply_depth as u16,
            sense_high: init.sense_high,
            request_base: self.head.bus_addr().0,
            reply_base,
            timestamp: now_ms,
        };
        self.control.write_bytes(IOC_INIT_AT, &req.to_bytes());
        self.control
            .sync_for_device(IOC_INIT_AT, IOC_INIT_REQUEST_SIZE);
        let caps = mpt::driver_capabilities(&self.generation, geo.max_chain_frame);
        let frame = mpt::ioc_init_frame(caps, self.control.bus_addr().0 + IOC_INIT_AT as u64);
        self.control.write_bytes(MFI_FRAME_AT, &frame);
        self.control.sync_for_device(MFI_FRAME_AT, frame.len());
        b.fence(Fence::DmaWrite);
        // linux: "For AERO also, IOC_INIT requires 64 bit descriptor write".
        fire(&self.regs, &self.chip, self.control.bus_addr().0, 0);
        Ok(())
    }
    fn on_initialized(&mut self) {
        // linux: megasas_ioc_init_fusion(): adapter_type >= AERO_SERIES.
        if self.generation.atomic_capable {
            self.atomic = self.sp1().is_set(ScratchPad1::SYNC_CACHE_OR_ATOMIC);
        }
    }
}

/// The DCMD data entry format (`megasas_set_dma_settings()`).
#[must_use]
pub fn dcmd_sge<X: Transport>(x: &X) -> SgeFormat {
    if x.control_64bit() {
        SgeFormat::Sge64
    } else {
        SgeFormat::Sge32
    }
}

const _: () = assert!(MAX_REPLY_QUEUES <= RDPQ_MAX_INDEX_IN_ONE_CHUNK);
const _: () = assert!(IOC_INIT_AT + IOC_INIT_REQUEST_SIZE <= RDPQ_AT);
const _: () = assert!(MFI_FRAME_AT + mpt::MFI_FRAME_SIZE as usize <= IOC_INIT_AT);
