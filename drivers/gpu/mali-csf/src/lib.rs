//! # halos-mali-csf
//!
//! A pure, verified, `no_std` driver for Arm Mali GPUs with a command stream
//! frontend (CSF), architecture 11: the Mali-G715 (tTUx) of the Pixel 9 Pro.
//! It resets and powers the GPU, runs its firmware, manages address spaces,
//! and schedules groups of command queues. What the streams say is the
//! business of a user-mode driver.
//!
//! Nothing here has run on hardware yet. The README has a section on the
//! first run, and a list of what only silicon can tell.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`], [`iface`] | register map, and the words shared with the firmware |
//! | [`wire`] | firmware image parser, timer units; inside, instruction encoders |
//! | `chip` | which GPU this is, and its errata |
//! | `power` | reset, L2, the one cache-flush channel |
//! | [`mmu`], `slots` | address spaces and the hardware slots they share |
//! | [`fw`], `request` | firmware loading, its interface, requests and their answers |
//! | [`sched`] | who runs (`plan`, pure) and making it so |
//! | [`heap`] | tiler memory |
//! | [`jobs`] | optional: a queue that the kernel fills |
//!
//! ## Who owns what
//!
//! | Value | Context | Holds |
//! |-------|---------|-------|
//! | [`Controller<M, D, N, Q>`](Controller) | control | registers, firmware memory, MMU slots, group slots, [`State`] |
//! | [`Groups<D, Q, G>`](sched::Groups) | caller | every [`Group`](sched::Group) with its [`Queue`](sched::Queue)s |
//! | [`Space<D, C>`](mmu::Space) | caller | page tables of one address space |
//! | [`Heap<D, N>`](heap::Heap) | caller | tiler chunks of one address space |
//! | [`Jobs<D, J>`](jobs::Jobs) | caller | ring and sync objects of one kernel-filled queue |
//! | [`JobIrqHandle`], [`MmuIrqHandle`], [`GpuIrqHandle`] | interrupt | registers only |
//!
//! `N` group slots and `Q` queues per group are what the caller has room
//! for. If the firmware offers more, the rest stays unused.
//!
//! All memory comes from the caller and goes back through `into_buffers`,
//! `into_chunks` or [`Groups::remove`](sched::Groups::remove). The GPU is not
//! coherent with the CPU: memory the caller fills must be handed over with
//! [`sync_for_device`](hw::DmaBuffer::sync_for_device). For its own memory the
//! driver does that.
//!
//! From the start of the firmware on, the GPU may use any of it, until a
//! reset was seen to finish, [`suspend`](Controller::suspend) is through, or
//! the power was lost. Meanwhile a failed or interrupted driver gives nothing
//! back and changes no page table: recover first.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. One control context owns the
//! `Controller` and drives it. The three interrupt handles may be used at the
//! same time from anywhere: they share no mask that both sides change. A
//! user-mode producer writes `INSERT` and its group's doorbell page itself and
//! needs nobody. See [`Group::doorbell`](sched::Group::doorbell).
//!
//! ## Waiting
//!
//! Only `async fn`s wait, only through [`Sleep`](hw::Sleep), and every wait has
//! a name ([`Wait`]) and a bound ([`Timeouts`]). Any future may be dropped at
//! any await. What had been asked of the hardware is noted beforehand, and the
//! next call finishes it. A dropped step of the lifecycle leaves
//! [`State::Interrupted`], and [`Controller::recover`] continues from there.
//!
//! Submitting ([`kick`](Controller::kick), [`submit`](Controller::submit)),
//! polling and the `on_` methods never wait.
//!
//! ## Interrupts
//!
//! | Line | In the handler | Then, in the control context |
//! |------|----------------|------------------------------|
//! | JOB | [`JobIrqHandle::take_irq`] | [`Controller::on_job_irq`] |
//! | MMU | [`MmuIrqHandle::take_irq`], masks the line | [`Controller::on_mmu_irq`], unmasks it |
//! | GPU | [`GpuIrqHandle::take_irq`] | [`Controller::on_gpu_irq`] |
//!
//! Each returns [`Seen`](sched::Seen), which says what to do next. An interrupt
//! is only a hint: [`Controller::tick`] looks at every slot itself. The lines
//! must be disabled at the interrupt controller while the rails are off,
//! because the handles read registers and do not know.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (touches nothing), [`identify`](Controller::identify) | `panthor_hw_init()`, `panthor_gpu_init()` |
//! | handoff | none | |
//! | reset | [`reset`](Controller::reset), [`power_l2`](Controller::power_l2) | `panthor_gpu_soft_reset()`, `panthor_gpu_l2_power_on()`; kbase `kbase_pm_init_hw()` |
//! | configure | [`boot`](Controller::boot), [`init_global`](Controller::init_global) | `panthor_fw_load()`, `panthor_fw_start()`, `panthor_fw_init_ifaces()` |
//! | start | [`attach`](Controller::attach), [`tick`](Controller::tick) | `panthor_group_create()`, `tick_work()` |
//! | stop | [`detach`](Controller::detach), [`suspend`](Controller::suspend) and [`resume`](Controller::resume) | `panthor_group_destroy()`, `panthor_device_suspend()`, `panthor_device_resume()` |
//! | recover | [`recover`](Controller::recover), [`power_lost`](Controller::power_lost) | `panthor_device_reset_work()` |
//!
//! [`Controller::start`] is `identify` to `init_global` in one.
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe: rails, stage-2 filter and clocks on (README, "Power")
//!   image = Image::parse(bytes)?
//!   gpu   = Controller::new(mmio, memory(image.footprint()), tables, &Config::zuma_pro(timer))
//!   gpu.start(hal, &image).await?        // CycleRails: rails off, power_lost, rails on, recover
//!   irqs  = gpu.job_irq_handle(), gpu.mmu_irq_handle(), gpu.gpu_irq_handle()
//!
//! client:
//!   space = gpu.new_space(chunk)?        ; gpu.map(hal, &mut space, va, extents, attributes).await?
//!   group = Group::new(state, class, endpoints) ; group.set_queue(0, Queue::new(..)?)
//!   h     = groups.insert(group)?        ; gpu.attach(hal, &mut groups, h, &mut space).await?
//!
//! work:
//!   user-filled queue:   user moves INSERT and rings its doorbell page.
//!                        Off its slot it cannot: gpu.kick(..) on its behalf
//!   kernel-filled queue: gpu.submit(..)? -> (Point, tick)
//!
//! control loop, on an interrupt, a `tick` flag, or at Tick::next at the latest:
//!   seen = gpu.on_*_irq(..)?
//!   seen.sync   -> gpu.poll_jobs(..)? for each queue with jobs, jobs.next_done(); gpu.wake(..)
//!   seen.memory -> while let Some(o) = gpu.out_of_memory(&groups): heap.answer, gpu.answer(..)
//!                  (false: heap.put_back)
//!   seen.tick   -> Tick { next, idle, seen } = gpu.tick(hal, &mut groups, peek).await?
//!   groups.report() -> Fault: one submission went wrong
//!                      Ended: gpu.poll_jobs(..) once more fails what is left; tell the client.
//!                      With Scope::Space also space.fail(fault)
//!
//! a CPU wrote a sync object: gpu.signalled(..)
//! any Err other than Invalid or Unsupported: gpu.recover(hal, &mut groups, &image).await
//! power down: gpu.suspend(hal, &mut groups).await?, interrupt lines off, rails off
//! power up:   rails on, gpu.resume(hal, Rails::Lost).await?, interrupt lines on
//! client gone: gpu.detach(..).await?, groups.remove(h), gpu.release_space(..).await?, space.into_chunks()
//! ```
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "mali-csf";

#[cfg(test)]
extern crate std;

mod chip;
mod config;
mod ctrl;
mod error;
mod fault;
pub mod fw;
pub mod heap;
pub mod iface;
mod irq;
pub mod jobs;
pub mod mmu;
mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod request;
pub mod sched;
mod slots;
pub mod wire;
pub use chip::{Chip, Errata};
pub use config::{Config, Timeouts};
pub use ctrl::{Controller, Rails, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{GpuEvents, GpuIrqHandle, JobIrqHandle, MmuIrqHandle, PageFaults};
pub use power::Escalation;
