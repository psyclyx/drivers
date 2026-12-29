//! SD through `halos-sdhci` against QEMU's `-device sdhci-pci` with an
//! `sd-card` behind it, polled, no interrupts.
//!
//! The crate's "wiring it into a kernel" sequence: configuration from PCI
//! config space (the class row), attach with an ADMA2 table, `add_host`,
//! SD attach (power up, CMD0/8, ACMD41, CID, RCA, CSD, select, SCR, SD
//! Status, CMD6, high speed, 4-bit bus), then a multi-block write of a
//! pattern, a read back into a two-segment scatter list, a single-block
//! read, and power off.

use core::fmt;
use halos::pure::drivers::sdhci;

use hal_baremetal::CoherentDma;
use halos::pure::drivers::hw::PciId;
use halos::pure::drivers::hw::pci::PciKey;
use halos::pure::drivers::hw::{DmaBuffer, hal::block_on};
use halos::pure::drivers::sdhci::card;
use halos::pure::drivers::sdhci::{Config, Controller, Segment};

use crate::bus::FunctionConfig;
use crate::bus::bar0;
use crate::ctx::{Ctx, VENDOR_REDHAT_QEMU};
use crate::runner::{Failure, Result};
use crate::{ensure, fail, println, skip};

/// QEMU's `sdhci-pci` (`PCI_DEVICE_ID_REDHAT_SDHCI`).
const DEVICE_QEMU_SDHCI: u16 = 0x0007;
/// Sectors written and read back.
const SECTORS: u16 = 16;
/// Where on the card.
const LBA: u64 = 64;

fn err(what: &str, e: impl fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

fn alloc(ctx: &mut Ctx, len: usize) -> core::result::Result<CoherentDma, Failure> {
    ctx.dma.alloc_pages(len).ok_or_else(|| {
        Failure::new(
            false,
            format_args!("dma: out of memory allocating {len} bytes"),
        )
    })
}

/// Bring the host and card up, write a pattern, read it back.
pub fn sd_roundtrip(ctx: &mut Ctx) -> Result {
    let Some(func) = ctx
        .pci
        .find(PciId::new(VENDOR_REDHAT_QEMU, DEVICE_QEMU_SDHCI))
        .copied()
    else {
        skip!("no sdhci-pci on the bus");
    };
    let regs = bar0(&func)?;
    let fcfg = FunctionConfig::new(&ctx.cfg, func.bdf);
    let Some(cfg) = Config::for_pci(PciKey::read_from(&fcfg)) else {
        fail!("sdhci-pci would not bind {}", func.bdf);
    };
    let table = alloc(ctx, 4096)?;
    let mut ctrl = Controller::new(regs, Some(table), cfg).map_err(|e| err("attach", e))?;
    let info = *ctrl.info();
    println!(
        "  host: spec {} {} base {} MHz, ocr {:#010x}, 4-bit {}, auto CMD12/23 {}/{}",
        sdhci::regs::spec_name(info.version),
        if info.use_adma {
            "ADMA2"
        } else if info.use_sdma {
            "SDMA"
        } else {
            "PIO"
        },
        info.clock.max_clk / 1_000_000,
        info.ocr_avail,
        info.can_4bit(),
        info.auto_cmd12,
        info.auto_cmd23
    );
    let hal = &ctx.hal;
    block_on(ctrl.add_host(hal), || {}).map_err(|e| err("add_host", e))?;
    if !ctrl.card_present() {
        skip!("no card in the slot");
    }

    let mut scratch = alloc(ctx, 4096)?;
    let hal = &ctx.hal;
    let t0 = hal.now();
    let sd = block_on(card::sd::attach(&mut ctrl, hal, &mut scratch), || {})
        .map_err(|e| err("SD attach", e))?;
    println!(
        "  card: \"{}\" rca {:#06x}, {} sectors ({} addressed), {:?} {:?}, {} Hz, cmd23 {}, ro {}; up in {:?}",
        sd.cid.name(),
        sd.rca,
        sd.sectors,
        if sd.blockaddr { "block" } else { "byte" },
        sd.timing,
        sd.bus_width,
        ctrl.actual_clock(),
        sd.can_cmd23(true),
        sd.readonly,
        hal.now() - t0
    );
    ensure!(sd.sectors > LBA + u64::from(SECTORS), "card too small");
    ensure!(!sd.readonly, "card is read-only");

    let len = usize::from(SECTORS) * 512;
    let mut wbuf = alloc(ctx, len)?;
    for i in 0..len {
        wbuf.write_u8(i, (i as u8).wrapping_mul(31) ^ (i >> 9) as u8);
    }
    let rbuf = alloc(ctx, len)?;
    let one = alloc(ctx, 512)?;
    let hal = &ctx.hal;

    let ws = [Segment::new(wbuf.bus_addr(), len as u32)];
    block_on(
        card::io::write(&mut ctrl, hal, &sd, LBA, SECTORS, &ws),
        || {},
    )
    .map_err(|e| err("write", e))?;
    // Read back into two segments: the second half first, to check the
    // ADMA table order.
    let half = len / 2;
    let rs = [
        Segment::new(rbuf.bus_addr(), half as u32),
        Segment::new(rbuf.bus_addr().offset(half as u64), half as u32),
    ];
    block_on(
        card::io::read(&mut ctrl, hal, &sd, LBA, SECTORS, &rs),
        || {},
    )
    .map_err(|e| err("read", e))?;
    for i in 0..len {
        let (a, b) = (wbuf.read_u8(i), rbuf.read_u8(i));
        if a != b {
            fail!("byte {i} differs: wrote {a:#04x}, read {b:#04x}");
        }
    }
    let os = [Segment::new(one.bus_addr(), 512)];
    block_on(card::io::read(&mut ctrl, hal, &sd, LBA + 3, 1, &os), || {})
        .map_err(|e| err("single read", e))?;
    for i in 0..512 {
        ensure!(
            one.read_u8(i) == wbuf.read_u8(3 * 512 + i),
            "single-block read differs at {i}"
        );
    }
    println!("  {SECTORS} sectors written, read back over 2 segments, and 1 re-read: intact");

    block_on(card::ops::power_off(&mut ctrl, hal), || {}).map_err(|e| err("power off", e))?;
    block_on(ctrl.remove_host(hal), || {}).map_err(|e| err("remove_host", e))?;
    Ok(())
}
