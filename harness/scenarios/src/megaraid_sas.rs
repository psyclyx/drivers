//! MegaRAID SAS through `halos-megaraid-sas` against QEMU's
//! `-device megasas-gen2` with a `scsi-hd` on its bus.
//!
//! The bring-up sequence from the crate docs, polled: firmware to READY,
//! INIT with the reply queue, controller info, interrupts on (QEMU
//! advances the reply queue only then; the scenario acknowledges each
//! interrupt with `take_irq`, the line stays masked at the IOAPIC), PD
//! and LD lists; then SCSI to the first logical drive: INQUIRY and READ
//! CAPACITY as LD pass-through, a pattern written with WRITE (10) over two
//! segments and read back with READ (16), compared; a cache flush.

use core::fmt;
use halos::pure::drivers::{hw, megaraid_sas};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::time::{s, us};
use halos::pure::drivers::hw::{Bound, DmaBuffer, PciId, PciKey, Segment, hal::block_on, wait};
use halos::pure::drivers::megaraid_sas::ctrl::{Config, Controller, IrqHandle};
use halos::pure::drivers::megaraid_sas::io::{
    Completion, IoQueue, Request, Target, frame_pool_bytes,
};
use halos::pure::drivers::megaraid_sas::quirks::{LSI_LOGIC, id};
use halos::pure::drivers::megaraid_sas::wire::dcmd::LD_LIST_SIZE;
use halos::pure::drivers::scsi::{Command, Inquiry, ReadCapacity10};

use crate::bus::{FunctionConfig, bar};
use crate::ctx::Ctx;
use crate::hal::QemuHal;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// Command slots of the queue.
const SLOTS: u32 = 16;
/// First LBA written.
const LBA0: u32 = 64;
/// Bytes written and read back.
const XFER_BYTES: usize = 8192;
/// How long to wait for a SCSI completion.
const IO_WAIT: Bound = Bound::new(s(5), us(20));

/// The wait label for a SCSI completion (the data path never waits; this
/// scenario does).
#[derive(Debug, Clone, Copy)]
struct ScsiCompletion;
impl hw::Label for ScsiCompletion {
    const DEVICE: &'static str = megaraid_sas::DEVICE;
    fn name(&self) -> &'static str {
        "ScsiCompletion"
    }
}
impl fmt::Display for ScsiCompletion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a SCSI completion")
    }
}

type Q = IoQueue<Mapped, CoherentDma>;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn alloc(ctx: &mut Ctx, len: usize, align: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc(len, align).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Submit `cmd` to LD `ld` over `data` and wait for its completion,
/// acknowledging the interrupt each look.
fn scsi(
    hal: &QemuHal,
    q: &mut Q,
    irq: &IrqHandle<Mapped>,
    ld: u8,
    cmd: Command,
    data: &[Segment],
) -> core::result::Result<Completion, Failure> {
    let tag = q
        .submit(
            hal,
            &Request {
                target: Target::Logical(ld),
                lun: 0,
                command: cmd,
                data,
            },
        )
        .map_err(err)?;
    let c = block_on(
        wait::until(hal, ScsiCompletion, IO_WAIT, || {
            let _ = irq.take_irq();
            q.completions(hal).next()
        }),
        || {},
    )
    .map_err(|t| Failure::new(false, format_args!("no completion for tag {tag}: {t}")))?;
    if c.tag != tag {
        fail!("completion for tag {} while waiting for {tag}", c.tag);
    }
    if !c.outcome.is_good() {
        fail!("command {:#04x} failed: {:?}", cmd.cdb.opcode(), c.outcome);
    }
    Ok(c)
}

/// Bring the controller up, discover the logical drive, INQUIRY, READ
/// CAPACITY, write a pattern, read it back.
pub fn roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx
        .pci
        .find(PciId::new(LSI_LOGIC, id::SAS0079GEN2))
        .copied()
    else {
        skip!("no megasas-gen2 on the bus");
    };
    // linux: megasas_init_fw(): the first memory BAR (gen2: BAR 1).
    let Some(bar_no) = (0..6).find(|&i| func.bar_mem(i).is_some()) else {
        fail!("{} has no memory BAR", func.bdf);
    };
    let regs = bar(&func, bar_no)?;
    let Some(cfg) = Config::for_pci(PciKey::read_from(&FunctionConfig::new(&ctx.cfg, func.bdf)))
    else {
        fail!("megasas_pci_table does not bind {}", func.bdf);
    };
    let frame = alloc(ctx, 256, 256)?;
    let mut ctrl = Controller::new(regs, frame, cfg).map_err(err)?;
    let t0 = ctx.hal.now();
    block_on(ctrl.make_ready(&ctx.hal), || {}).map_err(err)?;
    let geo = ctrl.geometry();
    println!(
        "  BAR{bar_no}; firmware READY in {:?}: {} commands, {} SGEs, {:?} SGLs",
        ctx.hal.now() - t0,
        geo.fw_cmds,
        geo.max_sge,
        geo.sge
    );
    let frames = alloc(ctx, frame_pool_bytes(SLOTS), 256)?;
    let reply = alloc(ctx, geo.reply_queue_bytes(), 64)?;
    let mut queue = IoQueue::new(ctrl.mmio_handle(), frames, reply, &geo, SLOTS).map_err(err)?;
    let mut buf = alloc(ctx, LD_LIST_SIZE.max(8192), 4096)?;
    let data = alloc(ctx, XFER_BYTES, 4096)?;
    let mut src = alloc(ctx, XFER_BYTES, 4096)?;
    let hal = &ctx.hal;
    block_on(ctrl.init_firmware(hal, queue.reset()), || {}).map_err(err)?;
    let info = block_on(ctrl.ctrl_info(hal, &mut buf), || {}).map_err(err)?;
    println!(
        "  controller: '{}' pci {:04x}:{:04x}, {} MB, max request {} sectors",
        core::str::from_utf8(info.product()).unwrap_or("?"),
        info.pci[0],
        info.pci[1],
        info.memory_size,
        info.max_request_size
    );
    ctrl.start(hal).map_err(err)?;
    let irq = ctrl.irq_handle();
    let pds = block_on(ctrl.pd_list(hal, &mut buf), || {}).map_err(err)?;
    let lds = block_on(ctrl.ld_list(hal, &mut buf), || {}).map_err(err)?;
    println!("  system PDs: {}, logical drives: {}", pds.len(), lds.len());
    let Some(ld) = lds.iter().next() else {
        fail!("no logical drive (is a scsi-hd attached to the megasas bus?)");
    };

    data.sync_for_device(0, 36);
    scsi(
        hal,
        &mut queue,
        &irq,
        ld,
        Command::inquiry(36),
        &[Segment::new(data.bus_addr(), 36)],
    )?;
    data.sync_for_cpu(0, 36);
    let mut inq_bytes = [0u8; 36];
    data.read_bytes(0, &mut inq_bytes);
    let Some(inq) = Inquiry::parse(&inq_bytes[..]) else {
        fail!("short INQUIRY data");
    };
    ensure!(
        inq.peripheral_type.is_block(),
        "LD {ld} is not a block device"
    );
    println!(
        "  LD {ld}: '{}' '{}'",
        core::str::from_utf8(&inq.vendor).unwrap_or("?").trim_end(),
        core::str::from_utf8(&inq.product).unwrap_or("?").trim_end()
    );
    scsi(
        hal,
        &mut queue,
        &irq,
        ld,
        Command::read_capacity10(),
        &[Segment::new(data.bus_addr(), 8)],
    )?;
    data.sync_for_cpu(0, 8);
    let mut cap_bytes = [0u8; 8];
    data.read_bytes(0, &mut cap_bytes);
    let Some(cap) = ReadCapacity10::parse(&cap_bytes[..]) else {
        fail!("short READ CAPACITY data");
    };
    println!(
        "  LD {ld}: {} blocks of {} bytes",
        u64::from(cap.last_lba) + 1,
        cap.block_len
    );
    ensure!(cap.block_len == 512, "block length {}", cap.block_len);
    let blocks = (XFER_BYTES / 512) as u16;

    let mut pattern = [0u8; XFER_BYTES];
    for (i, p) in pattern.iter_mut().enumerate() {
        *p = (i as u8).wrapping_mul(37) ^ (i >> 9) as u8;
    }
    src.write_bytes(0, &pattern);
    src.sync_for_device(0, XFER_BYTES);
    let half = (XFER_BYTES / 2) as u32;
    scsi(
        hal,
        &mut queue,
        &irq,
        ld,
        Command::write10(LBA0, blocks, false, 512),
        &[
            Segment::new(src.bus_addr(), half),
            Segment::new(src.bus_addr().offset(u64::from(half)), half),
        ],
    )?;
    scsi(
        hal,
        &mut queue,
        &irq,
        ld,
        Command::read16(u64::from(LBA0), u32::from(blocks), false, 512),
        &[Segment::new(data.bus_addr(), XFER_BYTES as u32)],
    )?;
    data.sync_for_cpu(0, XFER_BYTES);
    let mut back = [0u8; XFER_BYTES];
    data.read_bytes(0, &mut back);
    if back != pattern {
        let i = back
            .iter()
            .zip(pattern.iter())
            .position(|(a, b)| a != b)
            .unwrap_or(0);
        fail!(
            "read back differs at byte {i}: {:#04x} != {:#04x}",
            back[i],
            pattern[i]
        );
    }
    println!("  wrote and read back {XFER_BYTES} bytes at LBA {LBA0}");
    ensure!(!queue.is_desynced(), "reply queue desynchronised");
    block_on(ctrl.flush_cache(hal), || {}).map_err(err)?;
    Ok(())
}
