//! # halos-apic
//!
//! A pure, verified, `no_std` driver for the x86 Advanced Programmable
//! Interrupt Controllers: the local APIC in xAPIC (MMIO) and x2APIC (MSR)
//! modes with its timer (one-shot, periodic, TSC-deadline) and
//! inter-processor interrupts, and the I/O APIC (redirection table,
//! masking, level/edge, EOI). The hardware knowledge of Linux
//! `arch/x86/kernel/apic/{apic.c,io_apic.c,ipi.c,x2apic_phys.c,x2apic_cluster.c,apic_flat_64.c}`,
//! `smpboot.c`'s INIT/STARTUP sequence and `arch/x86/include/asm/{apicdef.h,io_apic.h,msi.h}`,
//! without the kernel: no irq domains, no vector allocator, no
//! clockevents framework, no CPU hotplug. Interrupt *routing policy*
//! (which vector, which CPU) is the caller's; this crate owns the
//! register protocols and the sequences.
//!
//! The x2APIC and the TSC-deadline timer are MSRs. A crate that forbids
//! `unsafe` and builds for wasm cannot execute `rdmsr`/`wrmsr`, so those
//! go through the caller's [`Msr`], as `halos-gic` takes its `ICC_*`
//! system registers through a `CpuIf`.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | local APIC offsets (`APIC_*`), MSRs, I/O APIC registers, `bitfield!` types with Linux's names |
//! | [`wire`] | vectors and IRR/ISR positions, ICR encodings, redirection entries, MSI messages, MP/ACPI interrupt flags, x2APIC clusters, timer arithmetic, CPUID decoding (pure) |
//! | [`msr`] | the [`Msr`] trait |
//! | [`transport`] | the [`Transport`] trait, [`XApic`] (MMIO), [`X2Apic`] (MSRs) |
//! | [`mode`] | `MSR_IA32_APICBASE`: disabled / xAPIC / x2APIC and the transitions |
//! | [`quirks`] | CPU-keyed decisions: `deadline_match[]`, `modern_apic`, `init_udelay` |
//! | [`ctrl`] | [`Config`], [`Timeouts`] |
//! | [`lapic`] | [`LocalApic`]: set-up, EOI, status, error and spurious handling |
//! | [`ipi`] | IPIs, the AP start sequence |
//! | [`timer`] | [`Timer`]: the clockevent |
//! | [`ioapic`] | [`IoApic`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! Carved by who touches the registers, not by `struct apic`:
//!
//! * one [`LocalApic`] per CPU, owned by code on that CPU. After attach
//!   every method takes `&self`: the registers are the CPU's own, the data
//!   path ([`eoi`](LocalApic::eoi), [`try_send`](LocalApic::try_send))
//!   runs from interrupt context, possibly in the middle of control-path
//!   code, and the only software state is the configuration fixed at
//!   attach.
//! * one [`Timer`] per CPU, the clockevent, over a second handle to the
//!   same registers (`&X` is a [`Transport`]) and an [`Msr`] for the
//!   deadline. It owns `LVTT`/`TDCR`/`TMICT` and its mode; `&mut self`
//!   for mode changes, `&self` to arm.
//! * one [`IoApic`] per chip, shared by every CPU. Every method but
//!   `set_id` takes `&self`; every access goes through the index register,
//!   so the caller serialises calls per I/O APIC (Linux: `ioapic_lock`),
//!   including the pre-0x20 read-modify-write [`IoApic::eoi`].
//! * `MSR_IA32_APICBASE` transitions ([`mode`]) are free functions over
//!   the caller's [`Msr`]: once per CPU at boot.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. A `LocalApic` must only be
//! used on its own CPU (its registers are per-CPU at one address). An
//! `IoApic` needs the caller's exclusion per call (index/data pairs and
//! redirection-entry read-modify-writes are not atomic); the type takes
//! `&self` and documents the invariant instead of demanding `&mut`.
//!
//! ## Waiting
//!
//! [`eoi`](LocalApic::eoi), [`try_send`](LocalApic::try_send),
//! [`Timer::set_next_event`] and the I/O APIC operations never wait. An
//! xAPIC still sending the previous IPI makes `try_send` return
//! `Fault::Busy` where Linux spins; [`send`](LocalApic::send) waits for
//! it under `Timeouts::icr_idle`. [`start_ap`](LocalApic::start_ap) and
//! [`Timer::calibrate`] are `async` and sleep only through [`Sleep::sleep`](hw::Sleep::sleep).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`mode::read_base`], [`LocalApic::new`] (reads `LVR`, `ID`), [`IoApic::new`] (reads registers 0-2) | `check_x2apic`, `apic_read_boot_cpu_id`, `mp_register_ioapic` |
//! | handoff | [`mode::check_x2apic`] / [`mode::enable_x2apic`] / [`mode::disable_x2apic`]; [`IoApic::find_extint`]; stale ISR cleared inside [`LocalApic::setup`] | `x2apic_enable`, `x2apic_disable`, `enable_IO_APIC`, `apic_clear_isr` |
//! | reset | [`LocalApic::clear`], [`IoApic::clear_all`] | `clear_local_APIC`, `clear_IO_APIC` |
//! | configure | [`LocalApic::setup`], [`IoApic::set_route`], [`Timer::calibrate`] | `setup_local_APIC` + `end_local_APIC_setup`, `ioapic_configure_entry`, `calibrate_APIC_clock` |
//! | start | [`IoApic::unmask`], [`Timer::set_state_oneshot`] + [`set_next_event`](Timer::set_next_event), [`LocalApic::try_send`], [`LocalApic::start_ap`] | `unmask_ioapic_irq`, `lapic_timer_set_oneshot`, `lapic_next_event`, `__apic_send_IPI*`, `wakeup_secondary_cpu_via_init` |
//! | stop | [`Timer::shutdown`], [`IoApic::mask`], [`LocalApic::soft_disable`], [`IoApic::restore_virtual_wire`] + [`LocalApic::disconnect`] | `lapic_timer_shutdown`, `mask_ioapic_irq`, `disable_local_APIC`, `native_restore_boot_irq_mode` + `disconnect_bsp_APIC` |
//! | recover | [`LocalApic::handle_error`], [`LocalApic::handle_spurious`], [`LocalApic::eoi_level`] + [`IoApic::eoi`], [`IoApic::clear_pin`] | `sysvec_error_interrupt`, `handle_spurious_interrupt`, `ioapic_ack_level`, `clear_IO_APIC_pin` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! features = Features::from_cpuid(..); cpu = CpuId::from_signature(..)
//! if features.x2apic { mode::enable_x2apic(&msr, &features)? }          // or stay in xAPIC
//! regs = X2Apic(&msr)  /  XApic(mmio_at(mode::base_address(&msr)))
//! cfg  = Config::for_regs(&regs, &cpu, features, is_bsp)                 // quirks, deadline, delays
//! apic = LocalApic::new(regs, cfg)?; apic.setup(&hal)?                    // setup_local_APIC
//! timer = Timer::new(apic.regs(), &msr, &cfg, apic.is_integrated())
//! timer.calibrate(&hal, cfg.timeouts.calibration).await? (unless cfg.tsc_deadline / timer_hz)
//! timer.set_state_oneshot(&hal); timer.set_next_event(delta) / set_next_deadline(delta)
//! io = IoApic::new(mmio_at(madt.ioapic_addr), madt.gsi_base, false)?; io.clear_all(&hal)?
//! pin = io.route_gsi(gsi, vector, apic.id(), trigger, polarity)?; io.unmask(pin)?
//! irq entry (vector v): handle(v); if level { if apic.eoi_level(v) { io.eoi(pin, v)? } } else { apic.eoi() }
//! IPI: apic.try_send(&hal, Ipi::to(Dest::Physical(id), RESCHEDULE_VECTOR))
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "apic";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod ioapic;
pub mod ipi;
pub mod lapic;
pub mod mode;
pub mod msr;
pub mod quirks;
pub mod regs;
pub mod timer;
pub mod transport;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, ExtNmi, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use ioapic::IoApic;
pub use lapic::{LocalApic, Spurious};
pub use mode::{Mode, X2ApicState};
pub use msr::{Msr, NoMsr};
pub use quirks::Quirks;
pub use timer::{Timer, TimerMode};
pub use transport::{Transport, X2Apic, XApic};
pub use wire::{DeliveryMode, Dest, Ipi, Polarity, Route, Trigger};
