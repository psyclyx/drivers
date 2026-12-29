//! # halos-mlx5
//!
//! A pure, verified, `no_std` host driver for NVIDIA (Mellanox) ConnectX-4
//! and later NICs: the hardware knowledge of Linux
//! `drivers/net/ethernet/mellanox/mlx5/core/` without the kernel. The
//! device runs firmware; this crate is the host side of the contract
//! with it: the initialization segment, the command queue with its
//! mailbox chains, firmware pages, event queues, completion queues and
//! the cyclic work queues of one Ethernet queue pair. Register and PRM
//! layouts, the bring-up order, timeouts, the page protocol and the
//! health ladder come from Linux and are cited where used; nothing of
//! Linux's structure (workqueues, notifier chains, `struct
//! mlx5_core_dev`, the command entry cache, napi) is.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | BAR0: the initialization segment and UAR doorbells, big-endian ([`regs::Be`]) |
//! | [`wire`] | the PRM codec, `mlx5_ifc.h` fields, command entry and mailboxes, commands, capabilities, EQE/CQE/WQE codecs; usable alone |
//! | [`cmdq`] | the command queue: slots, mailbox chains, submit/poll |
//! | [`pages`] | the firmware page pool trait and the page request as data |
//! | [`eq`] / [`cq`] | event and completion queues over caller memory |
//! | [`tx`] / [`rx`] | the data path: a send queue and a cyclic receive queue, each with its CQ |
//! | [`wq`] | work-queue index arithmetic (Kani) |
//! | [`health`] | the health poll as a sync function returning an [`Escalation`] |
//! | [`ctrl`] | the async control path: [`Controller`], [`Config`], [`Timeouts`] |
//! | [`steering`] | receive steering: the L2 table, the traffic-type classifier, RQTs and RSS TIRs (more `Controller` methods) |
//! | [`port`] | the physical port through ACCESS_REG: PAOS, PMTU (more `Controller` methods) |
//! | [`quirks`] | `mlx5_core_pci_table` |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR0,
//! [`DmaBuffer`](hw::DmaBuffer) over device-visible memory,
//! [`Barrier`](hw::Barrier) for the data path, [`Sleep`](hw::Sleep) +
//! [`Diag`](hw::Diag) for the control path, and a
//! [`PagePool`] of 4 KiB pages for the firmware.
//!
//! * one [`Controller<M, D, P>`](ctrl::Controller): BAR0, the command
//!   queue page and mailbox arena, the page pool, the async EQ (page
//!   requests, port changes, errors), the UAR number and the lifecycle.
//!   Driven by one task.
//! * one [`Eq<M, D>`](eq::Eq) per completion vector, owned by whoever
//!   handles that vector.
//! * one [`TxQueue<M, D>`](tx::TxQueue) / [`RxQueue<M, D>`](rx::RxQueue)
//!   per queue: ring, doorbell record and CQ memory, a BAR0 handle for
//!   the UAR doorbells. Each is the unit of exclusive access on the data
//!   path.
//! * [`RxSteering`], [`RssTirs`]
//!   and RQT numbers: plain numbers (and the L2 entries in use) the caller
//!   keeps and hands back to destroy.
//! * [`EthResources`] (PD, transport domain, memory
//!   key, TIS) and TIR numbers: plain numbers the caller keeps.
//! * a [`HealthMonitor`]: plain state for the
//!   caller's timer.
//! * all frame buffers: posted as [`hw::Segment`]s; the driver never
//!   touches payload.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes
//! `&mut self`. Queues share nothing with each other or with the
//! controller once created (each writes only its own doorbell record and
//! its own UAR doorbell offsets), so they run concurrently with any
//! control-path operation. The health monitor only reads registers.
//!
//! Memory ordering is the driver's: the command doorbell, a CQ arm and a
//! send doorbell each follow a [`Fence::DmaWrite`](hw::Fence) (two for a
//! send: before the doorbell record and before the BlueFlame write, as
//! `mlx5e_notify_hw()`); every EQE, CQE and command completion is read
//! after a `Fence::DmaRead` that follows its ownership check, with
//! `DmaBuffer::sync_for_*` around each access.
//!
//! ## Waiting
//!
//! Data-path methods never wait, format or take a `Duration`. The command
//! channel is sync primitives ([`submit`](ctrl::Controller::submit),
//! [`poll_command`](ctrl::Controller::poll_command),
//! [`service`](ctrl::Controller::service)) under the async
//! [`exec`](ctrl::Controller::exec); every wait is a labelled `hw::wait`
//! bounded by [`Timeouts`] (Linux's `tout_def_sw_val[]`, two of them
//! replaceable by the initialization segment).
//!
//! ## Interrupts
//!
//! mlx5 has no interrupt cause register: a vector means "look at the EQ
//! on this vector". So there is no `IrqHandle`: the async vector's
//! handler calls [`Controller::service`](ctrl::Controller::service) (or
//! only wakes a waiting control future, which services itself); a
//! completion vector's handler drains its [`Eq`](struct@Eq), calls
//! `note_event` and `reap`/`receive` on the queue each
//! [`Event::Completion`](wire::Event::Completion) names, `rearm`s them and
//! updates the EQ.
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `fw_rev`) | `mlx5_pci_init()` |
//! | handoff | [`enable`](ctrl::Controller::enable): firmware ready, command queue, ENABLE_HCA, ISSI, boot pages, DTOR timeouts | `mlx5_function_enable()` |
//! | reset | [`recover`](ctrl::Controller::recover) (firmware reset through `nic_interface`) | `mlx5_error_sw_reset()` |
//! | configure | [`open`](ctrl::Controller::open) (HOST_ENDIANNESS, SET_HCA_CAP, init pages, INIT_HCA), [`alloc_uar`](ctrl::Controller::alloc_uar), EQs, [`create_eth_resources`](ctrl::Controller::create_eth_resources) | `mlx5_function_open()`, `mlx5_load()`, `mlx5e_create_mdev_resources()` |
//! | start | [`create_tx_queue`](ctrl::Controller::create_tx_queue) / [`create_rx_queue`](ctrl::Controller::create_rx_queue) (RST → RDY), [`create_tir`](ctrl::Controller::create_tir), RSS ([`create_rqt`](ctrl::Controller::create_rqt), [`create_rss_tirs`](ctrl::Controller::create_rss_tirs)), [`create_rx_steering`](ctrl::Controller::create_rx_steering), [`start_port`](ctrl::Controller::start_port) (PMTU, PAOS up) | `mlx5e_open_channels()`, `mlx5e_create_flow_steering()`, `mlx5e_set_dev_port_mtu()`, `mlx5e_open()` |
//! | stop | [`stop_port`](ctrl::Controller::stop_port), `destroy_*` (steering first), [`teardown`](ctrl::Controller::teardown) (TEARDOWN_HCA, page reclaim, DISABLE_HCA) | `mlx5e_close_channels()`, `mlx5_function_teardown()` |
//! | recover | [`HealthMonitor::poll`](health::HealthMonitor::poll) → `Escalation::Recover` → [`recover`](ctrl::Controller::recover) → enable, open, recreate | `poll_health()`, `mlx5_health_try_recover()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci(PciKey::read_from(&pci_config))?       // mlx5_core_pci_table
//!   ctrl = Controller::new(bar0, cmd_page, mailboxes, page_pool, cfg)?
//!   ctrl.enable(hal).await?                 // fw ready, cmdq, ENABLE_HCA, ISSI, boot pages, DTOR
//!   health = ctrl.health_monitor()          // poll at health.poll(&bar0, now).next
//!   ctrl.open(hal).await?                   // HOST_ENDIANNESS, SET_HCA_CAP, init pages, INIT_HCA
//!   uar  = ctrl.alloc_uar(hal).await?
//!   ctrl.attach_async_eq(Eq::new(buf, ctrl.mmio_handle(), log)?)
//!   ctrl.start_async_events(hal, 0).await?  // page requests, port changes
//!   eqn  = ctrl.create_eq(hal, &mut comp_eq, 1).await?
//!   res  = ctrl.create_eth_resources(hal).await?
//!   ctrl.create_tx_queue(hal, &mut tx, &res, eqn).await?
//!   ctrl.create_rx_queue(hal, &mut rx, &res, eqn).await?
//!   tir  = ctrl.create_tir(hal, &rx, &res).await?      // channel 0's direct TIR
//!   // RSS over several RQs (else TtcDests::direct(tir)):
//!   rqt  = ctrl.create_rqt(hal, &[rq0, rq1, ..], log_size).await?
//!   rss  = ctrl.create_rss_tirs(hal, &res, rqt, &key).await?
//!   fs   = ctrl.create_rx_steering(hal, mac, &TtcDests::rss(&rss, tir)).await?
//!   mtu  = ctrl.start_port(hal, 1500).await?           // PMTU + vport MTU, PAOS up
//!   rx.post(buf)...; rx.ring(hal)
//!
//! async vector:     ctrl.service(hal); while let Some(e) = ctrl.take_event() { .. }
//!                   if ctrl.pages_pending() { ctrl.settle_pages(hal).await? }
//! completion vector: comp_eq.drain(hal, |e| if let Event::Completion { cqn } = e { mark cqn })
//!                   tx: tx.note_event(); while let Some(d) = tx.reap(hal) { free up to d.counter }; tx.rearm(hal)
//!                   rx: rx.note_event(); while let Some(r) = rx.receive(hal) { deliver, re-post }; rx.ring(hal); rx.rearm(hal)
//! transmit:         h = tx.transmit(hal, &segments, TxFlags { csum })?
//!                   or tx.post_lso(&headers, &payload, mss)?; tx.ring(hal)
//! rx filter:        ctrl.add_l2_address(hal, &mut fs, mc)? / remove_l2_address / set_allmulti
//! health timer:     match health.poll(&bar0, now).escalation {
//!                     Report { .. } => dump HealthInfo::read(&bar0),
//!                     Recover { sensor } => stop queues, ctrl.recover(hal, sensor).await?, reset
//!                                           tx/rx/eqs, enable + open + recreate }
//! remove:           ctrl.stop_port, destroy_rx_steering(fs), destroy_rss_tirs, destroy_rqt, destroy_tir, destroy_*_queue, destroy_eth_resources, destroy_eq,
//!                   ctrl.teardown(hal).await?; ctrl.into_parts(); tx/rx/eq.into_buffers()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "mlx5";

#[cfg(test)]
extern crate std;

pub mod cmdq;
pub mod cq;
pub mod ctrl;
pub mod eq;
pub mod error;
pub mod health;
pub mod pages;
pub mod port;
pub mod quirks;
pub mod regs;
pub mod rx;
pub mod steering;
pub mod tx;
pub mod wire;
pub mod wq;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, EthResources, State, Timeouts};
pub use eq::Eq;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use health::{Escalation, HealthMonitor, Sensor};
pub use pages::PagePool;
pub use rx::{Rx, RxIds, RxQueue, RxState};
pub use steering::{RssTirs, RxSteering, TtcDests};
pub use tx::{TxDone, TxError, TxFlags, TxHandle, TxIds, TxQueue, TxState};
