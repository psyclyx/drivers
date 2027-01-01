//! | [`seal`] | a secret that only comes back while the PCRs are what its policy says: [`Controller::seal`], [`Controller::unseal`] and their steps |
//! | [`eventlog`] | what the firmware says it measured, and the PCRs that follow from it; pure, usable alone |
//! # halos-tpm
//!
//! A pure, verified, `no_std` TPM 2.0 driver: the hardware knowledge of
//! Linux `drivers/char/tpm/` (`tpm_tis_core.c`, `tpm_tis.c`, `tpm_crb.c`,
//! `tpm2-cmd.c`, `tpm-interface.c`, `tpm-buf.c`) without the kernel: no
//! character device, no resource manager (`tpm2-space.c`), no HMAC
//! sessions, no PPI, no hwrng registration, no interrupts.
//! Every register sequence, timeout and retry policy is Linux's and is
//! cited where it is used.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the TIS/FIFO register map per locality (`TPM_ACCESS`, `TPM_STS` with the burst count, `TPM_DATA_FIFO`, `TPM_INT_*`, `TPM_INTF_CAPS`, `TPM_INTF_ID`, `TPM_DID_VID`, `TPM_RID`) and the CRB control area (`TPM_LOC_*`, `TPM_CRB_CTRL_*`), Linux's names and bits |
//! | [`wire`] | the TPM 2.0 framing: header, response codes (format one/zero), command encoders and response decoders over caller buffers, `TPM_ALG_*`, the per-command duration table; pure, usable alone |
//! | [`tis`] | [`Tis`]: the FIFO protocol, locality handshake, `send_data`/`recv_data` with the burst count and `dataExpect` rules, Linux's `TPM_RETRY` loops |
//! | [`crb`] | [`Crb`]: `cmdReady`/`goIdle`, locality, `memcpy_toio` + `CTRL_START`, the layout probe of `crb_map_io`; the ACPI start methods as data |
//! | [`ctrl`] | [`Interface`] (Linux `tpm_class_ops` as a trait), [`Controller`]: `tpm_chip_start`/`stop`, `tpm2_probe`, `tpm2_auto_startup`, `tpm_transmit` with its retry back-off, the `tpm2_*` commands; [`Config`], [`Timeouts`] |
//! | [`quirks`] | `TPM_DID_VID`-keyed behaviour: `enum tpm_tis_flags`, the Infineon/Winbond/Atmel checks, the vendor cancellation forms, `vendor_timeout_overrides` |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements the `halos-hw` effect traits: [`Mmio`](hw::Mmio)
//! over the TPM's register region (the LPC window at `0xFED40000` for TIS,
//! the ACPI `TPM2` table's region for CRB), and [`Sleep`](hw::Sleep) +
//! [`Barrier`](hw::Barrier) + [`Diag`](hw::Diag) for the clock, sleeping,
//! CRB's one fence and diagnostics. A TPM does no DMA: the CRB "buffers"
//! are registers, so no `DmaBuffer` is involved. Every mutable piece of
//! driver state is a value the caller owns:
//!
//! * one [`Controller<X>`]: the interface, the locality nesting count,
//!   the TPM 2.0 flag, the timeouts in force, the PCR bank allocation.
//!   Driven by one task; every command goes through it, serialised the way
//!   `tpm_mutex` serialises them in Linux.
//! * one [`Tis<M>`] or [`Crb<M>`] inside it: the register handle, the
//!   current locality, the vendor flags (TIS) or the layout and start
//!   method (CRB).
//! * the command/response buffer (`TPM_BUFSIZE` = 4096 bytes is Linux's)
//!   as a `&mut [u8]` the caller passes to every command; the response
//!   overwrites the command in place, as `tpm_transmit` does.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. One command is in flight at a time by
//! construction (the buffer is borrowed for the call). The interface's
//! waits are polls; a caller with the TPM interrupt wired may still call
//! nothing from its handler: Linux's interrupt path only shortens the same
//! polls.
//!
//! CRB's one memory-ordering requirement, the `wmb()` between filling the
//! command buffer and writing `CTRL_START`, is issued by the driver as
//! [`Fence::DmaWrite`](hw::Fence); the caller only implements fences.
//!
//! ## Waiting
//!
//! The data-path methods ([`Tis::write_fifo`], [`Tis::read_fifo`],
//! [`Tis::status`], [`Tis::burst_count_now`], [`Crb::copy_to_cmd`],
//! [`Crb::copy_from_rsp`], [`Crb::status`]) never wait. Everything else is
//! an `async fn` yielding only through `Sleep::sleep`; every wait is a
//! labelled `hw::wait` bounded by a [`Timeouts`] value taken from Linux and
//! carried in [`Config::timeouts`] (retry counts are [`Config::retries`]), except the per-command duration, which is the pure
//! table [`wire::ordinal_duration`] (capped by `Timeouts::response_cap` for
//! tests).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (one `TPM_DID_VID` / `CTRL_STS` read; writes nothing) | `tpmm_chip_alloc` |
//! | handoff | [`Controller::init`] → [`Tis::init`](ctrl::Interface::init) (`tpmRegValidSts`, interrupts off, vendor flags from `TPM_DID_VID`), [`CrbLayout::identify`](crb::CrbLayout::identify) (`crb_map_io`) | `tpm_tis_core_init`, `crb_map_io` |
//! | reset | none: a TPM has no software reset; `TPM2_Startup(CLEAR)` after a platform reset is [`Controller::startup`] | `tpm2_startup` |
//! | configure | [`Controller::identify`], [`Controller::auto_startup`], [`Controller::get_pcr_allocation`] | `tpm2_probe`, `tpm_chip_bootstrap` → `tpm2_auto_startup`, `tpm2_get_pcr_allocation` |
//! | start / stop | [`Controller::start`] / [`Controller::stop`] (locality held / released) | `tpm_chip_start` / `tpm_chip_stop` |
//! | recover | `tpm_transmit`'s `RETRY`/`TESTING` back-off, the `TPM_RETRY` send/receive loops, `cancel` on a timed-out command; [`Controller::shutdown`] | `tpm_transmit`, `tpm_tis_send_main`, `tpm_tis_recv`, `tpm_try_transmit`'s cancel, `tpm2_shutdown` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (TIS):
//!   tis  = Tis::new(lpc_window)                       // 0xFED40000, 0x5000 bytes
//!   tpm  = Controller::new(tis, Config::LINUX)?
//!   tpm.init(hal).await?                              // tpm_tis_core_init: valid bit, interrupts off
//!   tpm.start(hal).await?; tpm.identify(hal, &mut buf).await?   // tpm2_probe (+ probe_itpm)
//!   st = tpm.auto_startup(hal, &mut buf).await?       // self test, Startup(CLEAR) if needed
//!   banks = tpm.get_pcr_allocation(hal, &mut buf).await?
//!
//! probe (CRB):
//!   layout = CrbLayout::identify(hal, &Config::LINUX, &regs, CrbRegion { pa, len, control_pa: tpm2_table.control_address }, start).await?
//!   crb    = Crb::new(regs, layout, start, hid == "MSFT0101")
//!   tpm    = Controller::new(crb, Config::LINUX)?;  tpm.init(hal).await?;  ... as above
//!
//! use:
//!   tpm.start(hal).await?                             // tpm_try_get_ops
//!   n = tpm.get_random(hal, &mut buf, &mut out).await?
//!   tpm.pcr_extend(hal, &mut buf, 10, &digests).await?
//!   tpm.pcr_read(hal, &mut buf, 10, &mut digest).await?
//!   tpm.stop(hal).await?                              // tpm_put_ops
//!
//! shutdown: tpm.start; tpm.shutdown(hal, &mut buf, StartupType::State); tpm.stop
//! ```
//!
//! [`Tis<M>`]: tis::Tis
//! [`Crb<M>`]: crb::Crb
//! [`Controller<X>`]: ctrl::Controller

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "tpm";

#[cfg(test)]
extern crate std;

pub mod crb;
pub mod ctrl;
pub mod error;
pub mod eventlog;
pub mod quirks;
pub mod regs;
pub mod seal;
pub mod tis;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use crb::{Crb, CrbLayout, CrbRegion, StartMethod};
pub use ctrl::{BUFSIZE, Config, Controller, Interface, Kind, Retries, Startup, Timeouts};
pub use error::{BadResponse, Error, Fault, Invalid, Io, Result, Unsupported, Wait};
pub use quirks::{DidVid, TisFlags};
pub use seal::Sealed;
pub use tis::{Tis, TisInfo};
pub use wire::{Alg, Banks, Digest, Header, Rc, StartupType};
