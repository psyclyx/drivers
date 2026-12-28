//! Qualcomm inline crypto engine for UFSHCI and CQHCI hosts.
//!
//! ## Layers
//!
//! [Profile] describes the host capabilities. [Engine] controls ICE and
//! [keys::Slots] tracks the acknowledged bindings.
//!
//! ## Who owns what
//!
//! The host owns the engine. Program the host's general enable only
//! after [`Engine::start`] and restore each slot through the caller's
//! secure service before submitting its first request. Firmware or HWKM
//! owns the opaque wrapped inputs. [hwkm::Slots] programs them through
//! the caller's secure monitor on engines with a key manager slave.
//!
//! ## Concurrency contract
//!
//! Serialize engine transitions with the host's suspend and recovery
//! paths. Drain outstanding users before reassigning their slot.
//!
//! ## Lifecycle
//!
//! | Stage | Action |
//! |---|---|
//! | attach | [`Engine::new`], [`Profile::discover`] on the host |
//! | handoff | Caller owns the external clock, reset and secure service |
//! | reset | Caller resets ICE with the storage host |
//! | configure | [`Engine::start`] checks revision and fuses, enables low power, waits for BIST |
//! | start | Host enables descriptors, caller restores slots using [`Profile::binding`] |
//! | stop | Drain I/O, clear general enable, [`Engine::stop`], revoke slots before releasing power |
//! | recover | Quiesce the host on [`Irq`], reset and repeat start including slot restore |
//!
//! ## Wiring it into a kernel
//!
//! Bind the ICE window and clock to the storage host's power lifecycle.
//! Forward errors to its recovery worker. Revalidate slot bindings after a
//! reset before allowing encrypted requests to reach the device.
//!
//! linux: `drivers/soc/qcom/crypto-qti-common.c` and
//! `crypto-qti-ice-regs.h`, `drivers/scsi/ufs/ufshcd-crypto-qti.c`,
//! `drivers/mmc/host/cqhci-crypto-qti.c`.

#![no_std]
#![forbid(unsafe_code)]

mod ctrl;
pub mod hwkm;
pub mod keys;
mod profile;
#[cfg(kani)]
mod proofs;
pub mod regs;

pub use ctrl::{Config, Engine, Irq, IrqHandle, State, Timeouts, Version};
pub use profile::{Binding, Context, Profile, size_mask};

/// Diagnostic label.
pub const DEVICE: &str = "qcom-ice";

hw::errors! {
    /// Hardware wait labels.
    pub enum Wait {
        /// Both streams have completed built-in self-test.
        Bist => "ICE built-in self-test",
    }
    /// Caller input rejected by the engine.
    pub enum Invalid {
        /// Wrapped keys were not configured, or the engine is not ready.
        KeyManager => "ICE key manager is not started",
        /// The provider does not serve this slot or is unavailable.
        Manager(u8) => "no ready key provider for ICE slot {}",
        /// A previously started change must be reconciled.
        Pending(u8) => "ICE slot {} has an unresolved key update",
        /// Requested slot and data-unit size have no active binding.
        Unbound(u8) => "unbound ICE slot or data-unit size on {}",
        /// The slot lies outside the host's configuration table.
        Slot(u8) => "invalid ICE slot {}",
        /// This size is absent from the host's AES-XTS-256 capabilities.
        DataUnit(u32) => "unsupported data unit size {}",
        /// A transfer must contain at least one complete data unit.
        Length(u32) => "bad ICE transfer length {}",
        /// The final data unit would wrap the descriptor's DUN field.
        Dun => "data unit number out of range",
    }
    /// Hardware variants without this register interface.
    pub enum Unsupported {
        /// Pre-v3 ICE.
        Version(u32) => "unsupported ICE version {:#x}",
        /// Wrapped keys need ICE 3.2 or later.
        KeyManager { major: u8, minor: u8 } => "ICE {major}.{minor} has no key manager",
        /// Secure policy forbids software-selected slots.
        Fuses(u32) => "restricted ICE fuse setting {:#x}",
        /// No host AES-XTS-256 support.
        Algorithm => "host lacks AES-XTS-256 support",
    }
    /// Hardware failures.
    pub enum Fault {
        /// Key service failure classified at the provider boundary.
        Manager(hw::Kind) => "ICE manager {:?}",
        /// The test completed with an error.
        SelfTest(u32) => "ICE self-test error {:#x}",
        /// The key manager slave failed its own self-test.
        KeyManager(u32) => "ICE key manager status {:#x}",
        /// A posted write did not reach the engine.
        Write(usize) => "ICE register {:#x} did not latch",
    }
}

fn read<M: hw::Mmio>(m: &M, r: hw::Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}
