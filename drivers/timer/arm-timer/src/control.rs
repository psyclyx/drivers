//! Control frame access and interrupt selection for memory timers.
//! Linux arm_arch_timer.c, arch_timer_mem_find_best_frame and
//! arch_timer_mem_frame_register. The caller supplies the enabled
//! frame slots and maps the selected frame's separate CNTBaseN.
use crate::{ArchTimer, Config, Error, MemFrame, Result, Timer, Unsupported, regs::control as r};
use hw::Mmio;

/// Frame SPIs as GIC interrupt IDs in firmware order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Interrupts {
    /// Physical timer.
    pub physical: Option<u32>,
    /// Virtual timer.
    pub virtual_timer: Option<u32>,
}

/// Frame chosen after reading back its grants.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Selection {
    /// CNTBaseN index.
    pub index: usize,
    /// Timer to drive.
    pub timer: Timer,
    /// Matching shared peripheral interrupt.
    pub irq: u32,
    /// Granted CNTACR permissions.
    pub access: u32,
}

impl Selection {
    /// Attach a timer to the corresponding memory frame. Supply a
    /// firmware clock frequency to override the frame's CNTFRQ.
    pub fn attach<M: Mmio>(
        self,
        frame: M,
        rate_override: Option<u32>,
    ) -> Result<ArchTimer<MemFrame<M>>> {
        ArchTimer::new(
            MemFrame::new(frame),
            Config {
                rate_override,
                ..Config::for_cpu(self.timer, None)
            },
        )
    }
}
#[inline]
pub(crate) const fn granted(virtual_timer: bool, access: u32) -> Option<Timer> {
    const VIRT: u32 = r::CNTACR_RWVT | r::CNTACR_RVCT;
    const PHYS: u32 = r::CNTACR_RWPT | r::CNTACR_RPCT;
    if virtual_timer && access & VIRT == VIRT {
        Some(Timer::Virt)
    } else if access & PHYS == PHYS {
        Some(Timer::Phys)
    } else {
        None
    }
}

/// Probe only supplied slots. Request timer access and prefer the
/// first usable virtual timer, falling back to the last usable physical
/// timer. As in Linux, permissions remain set on the probed frames.
/// The selected timer must have an interrupt. A missing IRQ is a
/// firmware error even if another timer has one.
pub fn select(m: &impl Mmio, slots: &[Option<Interrupts>; r::FRAMES]) -> Result<Selection> {
    let tidr = m.read(r::CNTTIDR);
    if tidr == u32::MAX {
        return Err(Error::Gone);
    }
    let mut selected = None;
    for (i, slot) in slots.iter().enumerate() {
        let Some(spi) = slot else {
            continue;
        };
        let reg = r::CNTACR.at(i, 4);
        m.write(reg, r::ACCESS);
        let access = m.read(reg);
        if access == u32::MAX {
            return Err(Error::Gone);
        }
        let virt = tidr & (2 << (i * 4)) != 0;
        if let Some(timer) = granted(virt, access) {
            selected = Some((i, timer, access, spi));
            if timer == Timer::Virt {
                break;
            }
        }
    }
    let (index, timer, access, spi) = selected.ok_or(Unsupported::NoFrame)?;
    let irq = match timer {
        Timer::Phys => spi.physical,
        Timer::Virt => spi.virtual_timer,
    }
    .filter(|n| *n != 0)
    .ok_or(Unsupported::NoInterrupt)?;
    Ok(Selection {
        index,
        timer,
        irq,
        access,
    })
}
