//! # halos-gic
//!
//! A pure, verified, `no_std` driver for the Arm Generic Interrupt
//! Controller: GICv3/v4 (distributor, redistributors, system-register CPU
//! interface) and GICv2 (memory-mapped distributor and CPU interface). The
//! hardware knowledge of Linux `drivers/irqchip/irq-gic-v3.c`,
//! `irq-gic.c` and `irq-gic-common.c` with
//! `include/linux/irqchip/arm-gic-v3.h`/`arm-gic.h`, without the kernel:
//! no `irq_domain`, no `irq_chip` callbacks, no cpuhp, no static keys, no
//! ITS/LPIs.
//!
//! The GICv3 CPU interface is a set of system registers (`ICC_*_EL1`);
//! reaching them is the caller's (`mrs`/`msr` at EL1, a trap handler in a
//! hypervisor, a model in a test), so [`CpuInterface`] is generic over a
//! [`CpuIf`] the caller implements. Everything else is MMIO.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | `GICD_*`, `GICR_*`, `ICC_*`, `GICC_*` offsets and bit fields with Linux's names |
//! | [`wire`] | INTID ranges and bank positions, affinity and `ICC_SGI1R` encodings, priorities (pure) |
//! | [`sysreg`] | the [`CpuIf`] trait |
//! | [`quirks`] | `gic_quirks[]` of both drivers as data, the [`Quirks`] set |
//! | [`ctrl`] | [`Config`], [`Timeouts`] |
//! | [`dist`] | the GICv3 [`Distributor`] |
//! | [`partition`] | private interrupts shared by disjoint sets of PEs |
//! | [`rdist`] | [`rdist::find`] and the [`Redistributor`] |
//! | [`cpuif`] | the GICv3 [`CpuInterface`]: acknowledge, EOI, SGIs |
//! | [`v2`] | the GICv2 [`v2::Distributor`] and [`v2::CpuInterface`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! Carved by who may touch it, not by Linux's `struct gic_chip_data`:
//!
//! * one [`Distributor`] per system, shared by every PE. Its methods take
//!   `&self` and change hardware state; the caller serialises them (Linux
//!   holds the `irq_desc` lock).
//! * one [`Redistributor`] and one [`CpuInterface`] per PE, owned by code
//!   running on that PE. The CPU interface is the data path: [`ack`](CpuInterface::ack)
//!   and [`eoi`](CpuInterface::eoi) are a system-register read and write each, no
//!   waiting, no logging.
//! * the decisions [`Priorities`] records (`gic_prio_init`)
//!   are plain data the caller computes once and hands to each `init`.
//!
//! Control-path waits (`RWP`, `GICR_WAKER`) are `async` and bounded by
//! [`Timeouts`]. Linux logs and carries on when they expire; here they
//! return [`Error::Timeout`] (and report `Event::Waited`) and the caller
//! may do the same.
//!
//! Masking has a sync half for contexts that cannot wait (an interrupt
//! handler masking a misbehaving line): [`Distributor::mask_nowait`] and
//! [`Redistributor::mask_nowait`] clear the enable bit and return an
//! [`RwpPending`] token at once; the owner of a `hal`
//! awaits `wait_rwp(hal, token)` when it needs the mask to have taken
//! effect. `mask` is the two together (Linux `gic_mask_irq`). The
//! interrupt entry itself is the [`CpuInterface`]: `ack`/`eoi` take `&self`
//! and no `hal`.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Distributor::new`], [`rdist::find`] + [`Redistributor::new`], [`CpuInterface::new`] (read only) | `gic_of_init` → `gic_validate_dist_version`, `gic_init_bases`; `gic_populate_rdist` |
//! | handoff | [`CpuInterface::enable_sre`]; [`Distributor::force_security_disabled`] (RK3399) | `gic_cpu_sys_reg_enable`; `gic_prio_init` |
//! | reset | [`Distributor::init`] starts by disabling the distributor | `gic_dist_init` |
//! | configure | [`Distributor::init`], [`Redistributor::init`], [`set_trigger`](Distributor::set_trigger), [`set_priority`](Distributor::set_priority), [`route`](Distributor::route) | `gic_dist_init`, `gic_cpu_init`, `gic_set_type`, `gic_irq_set_prio`, `gic_set_affinity` |
//! | start | [`Redistributor::wake`], [`CpuInterface::init`] (Group 1 on), [`enable`](Distributor::enable) | `gic_enable_redist(true)`, `gic_cpu_sys_reg_init`, `gic_unmask_irq` |
//! | stop | [`CpuInterface::stop`], [`Redistributor::sleep`] | `gic_cpu_pm_notifier(CPU_PM_ENTER)` |
//! | recover | [`CpuInterface::deactivate_unhandled`]; [`CpuInterface::needs_dist_deactivate`] (GIC-700 2941627) | `gic_deactivate_unhandled`; `gic_eoi_irq` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! cfg  = Config::for_regs(&gicd, &fw, hyp_mode_available)    // gic_enable_quirks, EOI mode
//! dist = Distributor::new(gicd, cfg)?                         // PIDR2, TYPER, IIDR, TYPER2
//! cpu  = CpuInterface::new(icc_sysregs, &cfg); cpu.enable_sre()?
//! prio = Priorities::new(cpu.has_group0(), dist.security_disabled())   // gic_prio_init
//! dist.init(&hal, &prio, cpu_to_affinity(mpidr, false)).await?        // gic_dist_init
//! off  = rdist::find(&gicr_region, len, None, false, aff)?;  rd = Redistributor::new(gicr.window(off), cfg)?
//! rd.wake(&hal).await?; rd.init(&hal, &prio).await?; cpu.init(prio.group0)  // gic_cpu_init
//! rd.set_trigger(27, Trigger::Level)?; rd.enable(27)?         // the virtual timer PPI
//! irq entry: while let Some(i) = cpu.ack() { handle(i); cpu.eoi(i) }
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "gic";

#[cfg(test)]
extern crate std;

mod banks;
pub mod classes;
pub mod cpuif;
pub mod ctrl;
pub mod dist;
pub mod error;
pub mod partition;
pub mod quirks;
pub mod rdist;
pub mod regs;
pub mod sysreg;
pub mod v2;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use classes::{Class, ClassRegs};
pub use cpuif::CpuInterface;
pub use ctrl::{Config, RwpPending, Timeouts};
pub use dist::Distributor;
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use hw::Mmio;
pub use quirks::{Firmware, Quirks};
pub use rdist::Redistributor;
pub use sysreg::CpuIf;
pub use wire::{Priorities, Range, Trigger, cpu_to_affinity};
