//! Secure-world ownership of a media engine or MFC firmware mapping.
//!
//! linux: include/linux/soc/samsung/exynos-smc.h, mfc_core_ops.c
//! __mfc_core_prot_firmware, mfc_core_pm.c mfc_core_protection_on,
//! bigo.c bigo_worker_thread, exynos_drm_dpp.c set_protection.
//!
//! One owner serializes changes for a resource. Platform code provides
//! the authorized monitor and keeps the underlying mappings and power
//! live while protection is held or a reply is outstanding. A successful
//! call only covers this resource. It does not secure the client's DMA
//! buffers, bus mappings or display route.
use crate::{Function, Monitor, Registers};
use hw::error::BusError;

/// SMC_PROTECTION_SET.
pub const SET: Function = Function(0x8200_2010);
/// SMC_DRM_PPMP_MFCFW_PROT.
pub const PROTECT_FIRMWARE: Function = Function(0x8200_2112);
/// SMC_DRM_PPMP_MFCFW_UNPROT.
pub const UNPROTECT_FIRMWARE: Function = Function(0x8200_2113);

/// Individually acknowledged protection commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Resource {
    /// Secure-world engine identifier (independent of the Linux device index).
    Engine(u32),
    /// MFC firmware device virtual address in the secure address space.
    MfcFirmware(u32),
}

impl Resource {
    /// Complete SMC32 request, with every unused register zero.
    #[inline]
    #[must_use]
    pub const fn frame(self, enable: bool) -> Registers {
        match self {
            Self::Engine(id) => SET.frame([0, id as u64, enable as u64, 0, 0, 0, 0]),
            Self::MfcFirmware(iova) => {
                let op = if enable {
                    PROTECT_FIRMWARE
                } else {
                    UNPROTECT_FIRMWARE
                };
                op.frame([iova as u64, 0, 0, 0, 0, 0, 0])
            }
        }
    }
}

/// Most recent reliable acknowledgement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No monitor ownership.
    Free,
    /// Protection acknowledged.
    Held,
    /// The command may have reached the monitor. Keep resources pinned
    /// until release is positively acknowledged or the platform resets.
    Uncertain,
}

/// A failed protection change.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A monitor response other than DRMDRV_OK (low 32 bits).
    Status(u32),
    /// The outcome of the underlying call is unknown.
    Transport(hw::Kind),
    /// A lost acknowledgement must be resolved before reacquisition.
    Uncertain,
}

/// Tracks a resource initially known to be unprotected. No operations
/// happen in `Drop`. Always release explicitly before discarding it.
#[derive(Debug)]
#[must_use]
pub struct Protection {
    resource: Resource,
    state: State,
}

impl Protection {
    /// Associate the exclusive owner with a resource, without issuing a call.
    pub const fn new(resource: Resource) -> Self {
        Self {
            resource,
            state: State::Free,
        }
    }

    /// Monitor command target.
    #[must_use]
    pub const fn resource(&self) -> Resource {
        self.resource
    }

    /// Last observed resource state.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }

    /// Request or release protection. A negative acknowledgement leaves
    /// the previous state intact. A transport failure retains the lease,
    /// even on initial acquisition. Only a successful release clears it.
    pub fn set<M: Monitor + ?Sized>(&mut self, monitor: &mut M, enable: bool) -> Result<(), Error> {
        let target = if enable { State::Held } else { State::Free };
        let previous = self.state;
        if previous == target {
            return Ok(());
        }
        if previous == State::Uncertain && enable {
            return Err(Error::Uncertain);
        }
        self.state = State::Uncertain;
        let result = monitor
            .invoke(self.resource.frame(enable))
            .map_err(|e| Error::Transport(e.bus_kind()))?;
        let status = result[0] as u32;
        if status != 0 {
            self.state = previous;
            return Err(Error::Status(status));
        }
        self.state = target;
        Ok(())
    }
}
