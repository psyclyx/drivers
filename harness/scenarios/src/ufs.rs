//! UFS through `halos-ufs` against QEMU's `-device ufs` + `-device ufs-lu`.
//!
//! The bring-up sequence from the crate docs, polled, no interrupts:
//! controller enable, UIC link startup, list start, NOP OUT, `fDeviceInit`,
//! device/geometry/unit/string descriptors, gear up; then SCSI over UPIUs:
//! INQUIRY, READ CAPACITY, a write of a pattern, a read back, compare, a
//! hibernate enter/exit, another read. `ufs_legacy_roundtrip` uses the
//! legacy single-doorbell list on a controller without MCQ;
//! `ufs_mcq_roundtrip` uses two MCQ hardware queues on one with `mcq=on`.

use core::fmt;
use halos::pure::drivers::{hw, ufs};

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::time::{s, us};
use halos::pure::drivers::hw::{Bound, DmaBuffer, PciId, PciKey, hal::block_on, wait};
use halos::pure::drivers::scsi::{Command, Inquiry, ReadCapacity10, Sense, SenseKey};
use halos::pure::drivers::ufs::ctrl::{Config, Controller, McqQueues};
use halos::pure::drivers::ufs::quirks::QEMU_UFS;
use halos::pure::drivers::ufs::regs::Cap;
use halos::pure::drivers::ufs::{
    Completion, DevCmdSlot, HwQueue, Outcome, Queue, Quirks, Segment, Tag, TaskList, TransferList,
    utmrl_bytes,
};

use crate::bus::bar0;
use crate::bus::{Function, FunctionConfig};
use crate::ctx::Ctx;
use crate::hal::QemuHal;
use crate::mmio::Mapped;
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// PRDT entries per command descriptor.
const PRDT: u16 = 8;
/// First LBA written.
const LBA0: u32 = 64;
/// Bytes written and read back: two 4 KiB blocks, one PRDT entry each.
const XFER_BYTES: usize = 8192;
/// How long to wait for a SCSI completion.
const IO_WAIT: Bound = Bound::new(s(5), us(20));
/// Tags per MCQ hardware queue.
const DEPTH: u8 = 16;

/// The wait label for a SCSI completion (the driver's data path never
/// waits; this scenario does).
#[derive(Debug, Clone, Copy)]
struct ScsiCompletion;
impl hw::Label for ScsiCompletion {
    const DEVICE: &'static str = ufs::DEVICE;
    fn name(&self) -> &'static str {
        "ScsiCompletion"
    }
}
impl fmt::Display for ScsiCompletion {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a SCSI completion")
    }
}

type List = TransferList<Mapped, CoherentDma>;
type Hwq = HwQueue<Mapped, CoherentDma>;
type Tasks = TaskList<Mapped, CoherentDma>;
type Dev = DevCmdSlot<CoherentDma>;

fn err(e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{e}"))
}

fn err_dbg(e: impl fmt::Debug) -> Failure {
    Failure::new(false, format_args!("{e:?}"))
}

fn alloc(ctx: &mut Ctx, len: usize, align: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc(len, align).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// The QEMU UFS functions on the bus whose `CAP.MCQS` is `mcq`.
fn find(ctx: &Ctx, mcq: bool) -> Option<Function> {
    ctx.pci
        .iter()
        .filter(|f| f.id() == PciId::new(QEMU_UFS.vendor, QEMU_UFS.device))
        .find(|f| {
            bar0(f).is_ok_and(|m| {
                let cap: Cap = hw::Mmio::read(&m, ufs::regs::REG_CONTROLLER_CAPABILITIES);
                cap.is_set(Cap::MCQS) == mcq
            })
        })
        .copied()
}

/// Something requests can be issued on and completions taken from.
trait Io: Queue {
    fn issue_scsi(
        &mut self,
        hal: &QemuHal,
        tag: Tag,
        cmd: &Command,
        segs: &[Segment],
    ) -> core::result::Result<(), ufs::IssueError>;
    fn sense_of(&self, tag: Tag) -> ([u8; 18], usize);
}

impl Io for List {
    fn issue_scsi(
        &mut self,
        hal: &QemuHal,
        tag: Tag,
        cmd: &Command,
        segs: &[Segment],
    ) -> core::result::Result<(), ufs::IssueError> {
        self.issue(hal, tag, 0, cmd, false, segs)
    }
    fn sense_of(&self, tag: Tag) -> ([u8; 18], usize) {
        self.sense(tag)
    }
}

impl Io for Hwq {
    fn issue_scsi(
        &mut self,
        hal: &QemuHal,
        tag: Tag,
        cmd: &Command,
        segs: &[Segment],
    ) -> core::result::Result<(), ufs::IssueError> {
        self.issue(hal, tag, 0, cmd, false, segs)
    }
    fn sense_of(&self, tag: Tag) -> ([u8; 18], usize) {
        self.sense(tag)
    }
}

/// Issue `cmd` to LU0 on `q` and wait for its completion: the completion
/// and, for a status with sense data, the normalised sense.
fn scsi_raw<Q: Io>(
    hal: &QemuHal,
    q: &mut Q,
    cmd: &Command,
    segs: &[Segment],
) -> core::result::Result<(Completion, Option<Sense>), Failure> {
    let tag = q
        .reserve()
        .ok_or_else(|| Failure::new(false, format_args!("no free tag")))?;
    q.issue_scsi(hal, tag, cmd, segs).map_err(err_dbg)?;
    let c = block_on(
        wait::until(hal, ScsiCompletion, IO_WAIT, || q.take(hal, tag)),
        || {},
    )
    .map_err(|t| {
        q.release(tag);
        Failure::new(
            false,
            format_args!("no completion for opcode {:#04x}: {t}", cmd.cdb.opcode()),
        )
    })?;
    let sense = match c.outcome(Quirks::NONE) {
        Outcome::Status { sense: true, .. } => {
            let (s, n) = q.sense_of(tag);
            Sense::normalize(&s[..n])
        }
        _ => None,
    };
    Ok((c, sense))
}

/// [`scsi_raw`], failing unless GOOD.
fn scsi<Q: Io>(
    hal: &QemuHal,
    q: &mut Q,
    cmd: &Command,
    segs: &[Segment],
) -> core::result::Result<Completion, Failure> {
    let (c, sense) = scsi_raw(hal, q, cmd, segs)?;
    let o = c.outcome(Quirks::NONE);
    if !o.is_good() {
        fail!(
            "opcode {:#04x} on tag {}: {:?}, sense {:?}",
            cmd.cdb.opcode(),
            c.tag.0,
            o,
            sense
        );
    }
    Ok(c)
}

/// TEST UNIT READY until GOOD, consuming the power-on / reset UNIT
/// ATTENTION as `scsi_test_unit_ready()` does (three tries).
fn test_unit_ready<Q: Io>(
    hal: &QemuHal,
    q: &mut Q,
    label: &str,
) -> core::result::Result<(), Failure> {
    for _ in 0..3 {
        let (c, sense) = scsi_raw(hal, q, &Command::test_unit_ready(), &[])?;
        if c.outcome(Quirks::NONE).is_good() {
            return Ok(());
        }
        match sense {
            Some(s) if s.sense_key == SenseKey::UnitAttention => {
                println!(
                    "  [{label}] TEST UNIT READY: UNIT ATTENTION asc {:#04x}/{:#04x}, retrying",
                    s.asc, s.ascq
                );
            }
            s => fail!(
                "TEST UNIT READY: {:?}, sense {:?}",
                c.outcome(Quirks::NONE),
                s
            ),
        }
    }
    fail!("TEST UNIT READY never returned GOOD")
}

/// INQUIRY, READ CAPACITY (10), write a pattern, read it back, compare.
fn io_roundtrip<Q: Io>(
    ctx: &mut Ctx,
    q: &mut Q,
    seed: u8,
    label: &str,
) -> core::result::Result<u32, Failure> {
    let buf = alloc(ctx, 4096, 4096)?;
    let hal = &ctx.hal;
    scsi(
        hal,
        q,
        &Command::inquiry(36),
        &[Segment::new(buf.bus_addr(), 36)],
    )?;
    let mut b = [0u8; 36];
    buf.read_bytes(0, &mut b);
    let inq =
        Inquiry::parse(&b[..]).ok_or_else(|| Failure::new(false, format_args!("short INQUIRY")))?;
    println!(
        "  [{label}] INQUIRY: {:?} \"{}\" \"{}\" rev \"{}\"",
        inq.peripheral_type,
        core::str::from_utf8(&inq.vendor).unwrap_or("?").trim_end(),
        core::str::from_utf8(&inq.product).unwrap_or("?").trim_end(),
        core::str::from_utf8(&inq.revision).unwrap_or("?")
    );
    ensure!(inq.peripheral_type.is_block(), "LU0 is not a block device");
    test_unit_ready(hal, q, label)?;
    scsi(
        hal,
        q,
        &Command::read_capacity10(),
        &[Segment::new(buf.bus_addr(), 8)],
    )?;
    let mut b = [0u8; 8];
    buf.read_bytes(0, &mut b);
    let cap = ReadCapacity10::parse(&b[..])
        .ok_or_else(|| Failure::new(false, format_args!("short READ CAPACITY")))?;
    println!(
        "  [{label}] READ CAPACITY: {} blocks of {} bytes",
        u64::from(cap.last_lba) + 1,
        cap.block_len
    );
    ensure!(
        cap.block_len as usize <= XFER_BYTES && XFER_BYTES.is_multiple_of(cap.block_len as usize),
        "unexpected block size {}",
        cap.block_len
    );
    let blocks = (XFER_BYTES / cap.block_len as usize) as u16;
    ensure!(
        u64::from(cap.last_lba) > u64::from(LBA0) + u64::from(blocks),
        "disk too small"
    );

    let mut out = alloc(ctx, XFER_BYTES, 4096)?;
    let back = alloc(ctx, XFER_BYTES, 4096)?;
    let mut pat = [0u8; XFER_BYTES];
    for (i, p) in pat.iter_mut().enumerate() {
        *p = (i as u8).wrapping_mul(31).wrapping_add(seed) ^ (i >> 8) as u8;
    }
    out.write_bytes(0, &pat);
    let hal = &ctx.hal;
    // Two PRDT entries for the write, one for the read.
    let half = (XFER_BYTES / 2) as u32;
    let wsegs = [
        Segment::new(out.bus_addr(), half),
        Segment::new(out.bus_addr().offset(u64::from(half)), half),
    ];
    let c = scsi(
        hal,
        q,
        &Command::write10(LBA0, blocks, false, cap.block_len),
        &wsegs,
    )?;
    ensure!(c.resid() == 0, "write residual {}", c.resid());
    scsi(
        hal,
        q,
        &Command::read10(LBA0, blocks, false, cap.block_len),
        &[Segment::new(back.bus_addr(), XFER_BYTES as u32)],
    )?;
    let mut got = [0u8; XFER_BYTES];
    back.read_bytes(0, &mut got);
    if got != pat {
        let at = got
            .iter()
            .zip(pat.iter())
            .position(|(a, b)| a != b)
            .unwrap_or(0);
        fail!(
            "[{label}] read back differs at byte {at}: {:#04x} != {:#04x}",
            got[at],
            pat[at]
        );
    }
    println!("  [{label}] wrote {XFER_BYTES} bytes at LBA {LBA0}, read back, compared: equal");
    Ok(cap.block_len)
}

struct Hw {
    regs: Mapped,
    cfg: Config,
}

fn attach(ctx: &Ctx, func: &Function) -> core::result::Result<Hw, Failure> {
    let regs = bar0(func)?;
    let cfgsp = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(cfg) = Config::for_pci(PciKey::read_from(&cfgsp)) else {
        fail!("ufshcd_pci_tbl does not bind {}", func.bdf);
    };
    Ok(Hw { regs, cfg })
}

fn dev_slot(ctx: &mut Ctx, ctrl: &Controller<Mapped>) -> core::result::Result<Dev, Failure> {
    let buf = alloc(ctx, Dev::BYTES, 128)?;
    ctrl.dev_cmd_slot(buf).map_err(err)
}

fn print_ctrl(ctrl: &Controller<Mapped>, label: &str) {
    println!(
        "  [{label}] board {} version {:#x} cap {:#010x} (nutrs {}, nutmrs {}, 64-bit {}, mcq {}) mcqcap {:#x}",
        ctrl.config().board.name,
        ctrl.version(),
        ctrl.cap().raw(),
        ctrl.nutrs(),
        ctrl.nutmrs(),
        ctrl.cap().is_set(Cap::S64AS),
        ctrl.mcq_supported(),
        ctrl.mcq_cap().raw()
    );
}

fn print_info(ctrl: &Controller<Mapped>, info: &ufs::DeviceInfo, label: &str) {
    println!(
        "  [{label}] device \"{}\" manufacturer {:#06x} spec {:#06x} LUs {} queue depth {} raw capacity {} sectors",
        info.model(),
        info.device.manufacturer_id,
        info.device.spec_version,
        info.device.num_lu,
        info.device.queue_depth,
        info.geometry.raw_capacity
    );
    let p = ctrl.pwr_info();
    println!(
        "  [{label}] link: gear rx/tx {}/{} lanes {}/{} mode {:#04x} (max {:?})",
        p.gear_rx,
        p.gear_tx,
        p.lane_rx,
        p.lane_tx,
        p.pwr_mode(),
        ctrl.max_pwr_info()
            .map(|m| (m.gear_rx, m.lane_rx, m.pwr_mode()))
    );
}

/// Legacy single doorbell: bring-up, descriptors, I/O, hibernate.
pub fn legacy_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = find(ctx, false) else {
        skip!("no QEMU UFS controller (mcq=off) on the bus");
    };
    let hw = attach(ctx, &func)?;
    let mut ctrl = Controller::new(hw.regs, hw.cfg).map_err(err)?;
    print_ctrl(&ctrl, "legacy");
    let lc = ctrl.list_config(PRDT).map_err(err)?;
    let utrl = alloc(ctx, lc.utrl_bytes(), 1024)?;
    let ucds = alloc(ctx, lc.ucd_bytes(), 128)?;
    let tm = alloc(ctx, utmrl_bytes(ctrl.nutmrs()), 1024)?;
    let mut list = List::new(lc, hw.regs, utrl, ucds).map_err(err)?;
    let mut dev = dev_slot(ctx, &ctrl)?;
    let mut tasks = Tasks::new(ctrl.nutmrs(), ctrl.quirks(), hw.regs, tm).map_err(err_dbg)?;
    let hal = &ctx.hal;
    let info = block_on(ctrl.bring_up(hal, &mut list, &mut dev, &mut tasks), || {}).map_err(err)?;
    print_info(&ctrl, &info, "legacy");
    let u = block_on(ctrl.read_unit_desc(hal, &mut dev, &mut list, 0), || {}).map_err(err)?;
    println!(
        "  [legacy] unit descriptor LU0: enabled {} block size {} blocks {}",
        u.lu_enable,
        u.block_bytes().unwrap_or(0),
        u.logical_block_count
    );
    ensure!(u.lu_enable == 1, "LU0 not enabled");
    let mut serial = [0u8; 32];
    let n = block_on(
        ctrl.read_string(
            hal,
            &mut dev,
            &mut list,
            info.device.serial_number,
            &mut serial,
        ),
        || {},
    )
    .map_err(err)?;
    println!(
        "  [legacy] serial \"{}\"",
        core::str::from_utf8(&serial[..n]).unwrap_or("?")
    );
    let bs = io_roundtrip(ctx, &mut list, 0x5a, "legacy")?;
    ensure!(
        u.block_bytes() == Some(bs),
        "unit descriptor block size {:?} != READ CAPACITY {bs}",
        u.block_bytes()
    );
    let hal = &ctx.hal;
    block_on(ctrl.hibern8_enter(hal), || {}).map_err(err)?;
    block_on(ctrl.hibern8_exit(hal), || {}).map_err(err)?;
    block_on(ctrl.verify_dev_init(hal, &mut dev, &mut list), || {}).map_err(err)?;
    println!("  [legacy] hibernate enter/exit, NOP OUT after: ok");
    io_roundtrip(ctx, &mut list, 0xa5, "legacy")?;
    let _ = block_on(ctrl.stop(&ctx.hal), || {});
    Ok(())
}

/// MCQ: two hardware queues, I/O on each.
pub fn mcq_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = find(ctx, true) else {
        skip!("no QEMU UFS controller with mcq=on on the bus");
    };
    let hw = attach(ctx, &func)?;
    let mut ctrl = Controller::new(hw.regs, hw.cfg).map_err(err)?;
    print_ctrl(&ctrl, "mcq");
    ensure!(
        ctrl.use_mcq(),
        "controller advertises MCQ but the board has no layout"
    );
    let mk = |ctx: &mut Ctx, id: u8| -> core::result::Result<Hwq, Failure> {
        let c = ctrl
            .mcq_queue_config(id, id * DEPTH, DEPTH, PRDT)
            .map_err(err)?;
        let sq = alloc(ctx, c.sq_bytes(), 1024)?;
        let cq = alloc(ctx, c.cq_bytes(), 1024)?;
        let ucds = alloc(ctx, c.ucd_bytes(), 128)?;
        HwQueue::new(c, hw.regs, sq, cq, ucds).map_err(err)
    };
    let mut qs = [mk(ctx, 0)?, mk(ctx, 1)?];
    println!(
        "  [mcq] queue 0 regs {:x?}, tag from {}",
        qs[0].config().regs,
        if qs[0].config().tag_in_cqe {
            "CQE"
        } else {
            "UCD address"
        }
    );
    let mut dev = dev_slot(ctx, &ctrl)?;
    let tm = alloc(ctx, utmrl_bytes(ctrl.nutmrs()), 1024)?;
    let mut tasks = Tasks::new(ctrl.nutmrs(), ctrl.quirks(), hw.regs, tm).map_err(err_dbg)?;
    let hal = &ctx.hal;
    let info = block_on(
        ctrl.bring_up(
            hal,
            &mut McqQueues { queues: &mut qs },
            &mut dev,
            &mut tasks,
        ),
        || {},
    )
    .map_err(err)?;
    print_info(&ctrl, &info, "mcq");
    let [q0, q1] = &mut qs;
    io_roundtrip(ctx, q1, 0x33, "mcq q1")?;
    io_roundtrip(ctx, q0, 0x44, "mcq q0")?;
    let _ = block_on(ctrl.stop(&ctx.hal), || {});
    Ok(())
}
