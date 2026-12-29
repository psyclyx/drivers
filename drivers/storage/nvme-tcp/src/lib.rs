//! # halos-nvme-tcp
//!
//! A pure, verified, `no_std` NVMe/TCP host: the protocol knowledge of
//! Linux `drivers/nvme/host/tcp.c` and `fabrics.c` (and the parts of
//! `core.c` a fabrics controller goes through), without the kernel and
//! without sockets. The caller connects the TCP streams; the crate speaks
//! NVMe/TCP over them through a non-blocking [`Stream`] trait.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | PDU codecs (ICReq/ICResp, capsules, H2CData/C2HData, R2T, termination) and CRC32C digests, usable alone |
//! | [`stream`] | the byte-stream trait a queue runs over |
//! | [`queue`] | one connection: PDU framing, command slots, R2T-driven sends, C2H reassembly into caller buffers |
//! | [`ctrl`] | the control path: Connect, Property Get/Set bring-up, identify, keep-alive, shutdown, reconnect policy |
//! | [`error`] | the error type |
//!
//! The NVMe structures the PDUs carry (SQE, CQE, status, identify,
//! Connect, Property Get/Set) are `nvme_spec`'s, shared with the PCIe
//! driver. There is no register map: a fabrics controller's registers are
//! properties, read and written with commands (`nvme_spec::property`).
//!
//! ## Who owns what
//!
//! * one [`Controller<S, N>`](ctrl::Controller): the admin queue (its
//!   stream `S`, `N` command slots), the controller's state, `CAP`/`CC`,
//!   identity and the Keep Alive and AER bookkeeping. Driven by one task.
//! * zero or more [`Queue<S, M>`](queue::Queue)s, one per I/O queue: each
//!   owns its own stream (NVMe/TCP is one connection per queue) and its
//!   command slots, and is the unit of exclusive access on the data path.
//! * the caller owns every byte of payload: a [`Payload`]
//!   lends each command's data to `poll` by command id and offset, so
//!   writes go out of and reads land in the caller's buffers directly.
//! * the caller owns the network: connecting, TLS, readiness (`epoll`),
//!   and the clock that drives Keep Alive and the I/O deadline.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. The controller is driven from one task (its `async fn`s hold
//! `&mut self` across awaits). Each queue is used from one context at a
//! time; different queues share nothing and may run on different CPUs.
//! [`connect_io_queue`](ctrl::Controller::connect_io_queue) takes `&self`,
//! so I/O queues connect while the admin queue is idle but borrowed.
//!
//! ## Waiting
//!
//! The data path ([`Queue::submit`](queue::Queue::submit),
//! [`Queue::poll`](queue::Queue::poll)) never waits: a stream that would
//! block ends the call. Control-path methods are `async fn` that yield
//! only through [`Sleep::sleep`](hw::Sleep::sleep) inside a labelled
//! [`hw::wait`] bounded by [`ctrl::Timeouts`]: ICResp (10 s, the socket
//! receive timeout Linux sets), every admin and fabrics command (60 s),
//! `CSTS.RDY` from `CAP.TO`/`CRTO`, shutdown from `RTD3E`. The poll
//! interval is a latency bound: a caller whose stream signals readiness
//! wakes the future early. Keep Alive is timer-shaped and returns its next
//! deadline ([`keep_alive`](ctrl::Controller::keep_alive)).
//!
//! The admin queue is a command channel with sync primitives under the
//! async convenience: [`submit_admin`](ctrl::Controller::submit_admin) and
//! [`poll_admin`](ctrl::Controller::poll_admin) never wait;
//! [`admin_command`](ctrl::Controller::admin_command) submits, polls under
//! [`Timeouts::admin`](ctrl::Timeouts::admin) and matches the command id.
//!
//! ## Interrupts
//!
//! None: the transport is a stream. The caller's readiness notification
//! (socket readable/writable) is when to call `poll` (and wakes a sleeping
//! control future early).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (sends nothing) | `nvme_tcp_alloc_ctrl()` |
//! | handoff | none | |
//! | reset | [`connect`](ctrl::Controller::connect): ICReq/ICResp and the admin Connect give a fresh controller | `nvme_tcp_alloc_admin_queue()`, `nvme_tcp_start_queue(0)`, `nvmf_connect_admin_queue()` |
//! | configure | [`enable`](ctrl::Controller::enable), [`identify_controller`](ctrl::Controller::identify_controller), [`set_io_queue_count`](ctrl::Controller::set_io_queue_count), [`configure_async_events`](ctrl::Controller::configure_async_events), [`connect_io_queue`](ctrl::Controller::connect_io_queue) | `nvme_enable_ctrl()`, `nvme_init_ctrl_finish()`, `nvme_tcp_configure_io_queues()` |
//! | start | implicit: a connected queue is live; Keep Alive starts with identify | `nvme_start_ctrl()` |
//! | stop | [`shutdown`](ctrl::Controller::shutdown), then the caller closes the streams | `nvme_tcp_teardown_ctrl(ctrl, true)` |
//! | recover | [`ctrl::escalation`] of the error; [`Controller::reconnect`](ctrl::Controller::reconnect) and [`Queue::reconnect`](queue::Queue::reconnect) with new streams, then connect again | `nvme_tcp_error_recovery_work()`, `nvme_tcp_reconnect_ctrl_work()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (the caller has connected TCP streams a0, q1.. to the target):
//!   cfg  = Config::linux(host_nqn, subsys_nqn, host_id)       // nvmf_parse_options() defaults
//!   ctrl = Controller::<_, 32>::new(a0, cfg)
//!   ctrl.connect(hal).await?                                 // ICReq/ICResp, Connect qid 0
//!   ctrl.enable(hal).await?                                  // Property Get CAP, Set CC, wait CSTS.RDY
//!   id   = ctrl.identify_controller(hal, &mut buf4k).await?  // fabrics checks, Keep Alive armed
//!   n    = ctrl.set_io_queue_count(hal, cpus).await?
//!   for each qid in 1..=n: q = Queue::<_, 64>::new(stream, ctrl.io_queue_params(qid)?)
//!                          ctrl.connect_io_queue(hal, &mut q).await?
//!
//! data path (owner of q, on submit or when its stream is ready):
//!   cid = q.submit(ReadWrite::new(nsid, lba, nlb).read()?, Data::FromController(len))?
//!   while let Some(Completion { cid, status, .. }) = q.poll(&mut my_payload)? { .. }
//!
//! control loop (owner of ctrl):
//!   on admin stream ready: while let Some(c) = ctrl.poll_admin(&mut NoData)? {}; ctrl.take_event()
//!   at the returned deadline: next = ctrl.keep_alive(now)?
//!   per I/O deadline (Timeouts::io) or any queue error: escalation(&e, attempts, &cfg)
//!
//! recovery (Escalation::Reconnect { after }): after `after`, new streams;
//!   ctrl.reconnect(hal, a0'); q.reconnect(qN') (returns the aborted cids); connect again
//! stop: ctrl.shutdown(hal).await?; close the streams (into_stream)
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "nvme-tcp";

#[cfg(test)]
extern crate std;

pub mod ctrl;
pub mod error;
pub mod queue;
pub mod stream;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{Config, Controller, Escalation, State, Timeouts};
pub use error::Error;
pub use queue::{Completion, Data, Payload, Queue, QueueParams};
pub use stream::{Stream, StreamError};
