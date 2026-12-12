//! The on-chip MIPS CPUs and the firmware the driver loads into them
//! (Linux `tg3_pause_cpu()`, `tg3_rxcpu_pause()`, `tg3_halt_cpu()`,
//! `tg3_resume_cpu()`, `tg3_load_firmware_cpu()`,
//! `tg3_pause_cpu_and_set_pc()`, `tg3_load_5701_a0_firmware_fix()`,
//! `tg3_load_tso_firmware()`).
//!
//! The image is the caller's bytes, validated by [`crate::wire::fw`]. Its
//! words go into the CPU's scratch memory, through configuration space
//! (`tg3_write_indirect_reg32()`) on the parts before the 5705, through
//! the NIC SRAM window (`tg3_write_mem()`) on the 5705 whose TSO firmware
//! runs from the MBUF pool. The CPU is halted for the load and started at
//! the image's `base_addr`.

use hw::{Diag, Mmio, PciConfig, Reg, Sleep, wait};

use crate::ctx::Hw;
use crate::error::{Error, Result, Wait};
use crate::nvram::{self, Nvram};
use crate::regs::{NVRAM_SWARB, TG3PCI_REG_BASE_ADDR, TG3PCI_REG_DATA, cpu, nvram as nv};
use crate::wire::fw::{Image, Need, Target, targets};

const fn reg(base: u32, off: u32) -> Reg<u32> {
    Reg::new((base + off) as usize)
}

/// `tg3_pause_cpu()`: write `CPU_STATE` and `CPU_MODE_HALT` until the
/// halt reads back (`iters` = 10000 looks, [`Timeouts::cpu_pause`](crate::Timeouts::cpu_pause)).
async fn pause<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, base: u32) -> Result<()> {
    wait::until(hw.hal, Wait::CpuHalt(base), hw.t.cpu_pause, || {
        hw.w(reg(base, cpu::STATE), 0xffff_ffff);
        hw.w(reg(base, cpu::MODE), cpu::MODE_HALT);
        let m = hw.r(reg(base, cpu::MODE));
        // linux: "if (pci_channel_offline(tp->pdev)) return -EBUSY;"
        if m == u32::MAX && hw.is_gone() {
            return Some(Err(Error::Gone));
        }
        (m & cpu::MODE_HALT != 0).then_some(Ok(()))
    })
    .await?
}

/// `tg3_halt_cpu()` for the RX or TX CPU (not the 5906's VCPU): pause it
/// (the RX CPU written halted once more, with `udelay(10)`), then clear
/// the bootcode's NVRAM arbitration request.
pub async fn halt<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    base: u32,
    nvram_interface: bool,
) -> Result<()> {
    let r = pause(hw, base).await;
    if base == cpu::RX_CPU_BASE {
        // tg3_rxcpu_pause()
        hw.w(reg(base, cpu::STATE), 0xffff_ffff);
        hw.wf(reg(base, cpu::MODE), cpu::MODE_HALT);
        hw.delay(hw.t.cpu_pause_settle).await;
    }
    r?;
    // "Clear firmware's nvram arbitration."
    if nvram_interface {
        hw.w(NVRAM_SWARB, nv::SWARB_REQ_CLR0);
    }
    Ok(())
}

/// `tg3_resume_cpu()`.
pub fn resume<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, base: u32) {
    hw.w(reg(base, cpu::STATE), 0xffff_ffff);
    hw.wf(reg(base, cpu::MODE), 0);
}

/// `tg3_pause_cpu_and_set_pc()`: write the start address until `CPU_PC`
/// reads it back (5 looks 1 ms apart, halting again between them).
pub async fn set_pc<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    base: u32,
    pc: u32,
) -> Result<()> {
    hw.w(reg(base, cpu::STATE), 0xffff_ffff);
    hw.wf(reg(base, cpu::PC), pc);
    let mut w = wait::Paced::start(hw.hal, Wait::CpuPc(base), hw.t.cpu_set_pc);
    loop {
        let v = hw.r(reg(base, cpu::PC));
        if v == pc {
            w.ready(());
            return Ok(());
        }
        hw.present()?;
        hw.w(reg(base, cpu::STATE), 0xffff_ffff);
        hw.w(reg(base, cpu::MODE), cpu::MODE_HALT);
        hw.wf(reg(base, cpu::PC), pc);
        w.not_yet(v).await?;
    }
}

/// How the scratch memory is written.
fn write_scratch<H: Sleep + Diag + ?Sized, M: Mmio, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H, M>,
    pci: &C,
    t: &Target,
    off: u32,
    v: u32,
) {
    if t.sram {
        hw.write_mem(t.scratch_base + off, v);
    } else {
        // tg3_write_indirect_reg32()
        pci.write32(TG3PCI_REG_BASE_ADDR.offset as u16, t.scratch_base + off);
        pci.write32(TG3PCI_REG_DATA.offset as u16, v);
    }
}

/// `tg3_load_firmware_cpu()` for an unfragmented image: halt the CPU
/// under the NVRAM lock ("It is possible that bootcode is still loading
/// at this point"; a lock never granted is ignored, as Linux does), clear
/// its scratch, hold it halted, write the image at `base_addr & 0xffff`.
pub async fn load<H: Sleep + Diag + ?Sized, M: Mmio, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H, M>,
    pci: &C,
    nv: &Nvram,
    img: &Image<'_>,
    t: &Target,
) -> Result<()> {
    let locked = if nv.interface {
        match nvram::lock(hw).await {
            Err(Error::Gone) => return Err(Error::Gone),
            Ok(()) => true,
            r => {
                hw::ignore(hw.hal, Wait::FirmwareStep, r);
                false
            }
        }
    } else {
        false
    };
    let r = halt(hw, t.cpu_base, nv.interface).await;
    if locked {
        nvram::unlock(hw);
    }
    r?;
    let mut off = 0;
    while off < t.scratch_size {
        write_scratch(hw, pci, t, off, 0);
        off += 4;
    }
    hw.w(reg(t.cpu_base, cpu::STATE), 0xffff_ffff);
    let m = hw.r(reg(t.cpu_base, cpu::MODE));
    hw.w(reg(t.cpu_base, cpu::MODE), m | cpu::MODE_HALT);
    for i in 0..img.words() {
        write_scratch(hw, pci, t, img.word_offset(i), img.word(i));
    }
    hw.present()
}

/// `tg3_load_5701_a0_firmware_fix()` / `tg3_load_tso_firmware()`: load
/// `img` into every CPU `need` names, start the one it runs on at
/// `base_addr` and resume it.
pub async fn load_and_start<H: Sleep + Diag + ?Sized, M: Mmio, C: PciConfig + ?Sized>(
    hw: &Hw<'_, H, M>,
    pci: &C,
    nv: &Nvram,
    img: &Image<'_>,
    need: Need,
) -> Result<()> {
    let (ts, start) = targets(need, img.hdr.len);
    for t in ts.iter().flatten() {
        load(hw, pci, nv, img, t).await?;
    }
    set_pc(hw, start, img.hdr.base_addr).await?;
    resume(hw, start);
    Ok(())
}
