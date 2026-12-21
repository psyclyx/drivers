//! Optional HLOS minidump metadata on Qualcomm SMEM.
//! Only the HLOS entry is written. The platform owns SMEM allocation,
//! any required lock and all crash data mappings. Keep the same mappings
//! pinned while enabled. Quiesce firmware before replacement or removal.
mod elf;
pub mod wire;
use crate::{Error, Fault, Invalid, Result, Unsupported};
use hw::{Barrier, Diag, DmaBuffer, Fence, lifecycle::enter};
use wire::{
    BASE, COUNT, DISABLED, DONE, ENABLE, ENABLED, HOST, INIT, NONE, NOT_REQUIRED, POLICY, REQUIRED,
    REVISION, START, STATUS, TOC,
};
pub use wire::{Entry, Layout, Name};
/// Host security policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encryption {
    /// Require firmware encryption.
    Required,
    /// Plain delivery explicitly authorized by the host.
    NotRequired,
}

/// Caller-supplied ELF identity and platform policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config<'a> {
    /// Linux CONFIG_MINIDUMP_MAX_ENTRIES plus one.
    pub slots: u16,
    /// Firmware encryption choice.
    pub encryption: Encryption,
    /// Virtual address identifying the host registration table.
    pub table_virtual: u64,
    /// Virtual address of the host version banner.
    pub banner_virtual: u64,
    /// Physical address of the original host version banner.
    pub banner_physical: hw::BusAddr,
    /// Public version string without a trailing NUL.
    pub banner: &'a str,
}

impl Config<'_> {
    /// Buffer size for both the firmware regions and ELF header.
    pub fn layout(self) -> Result<Layout> {
        Layout::new(self.slots, self.banner.len())
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No SMEM publication.
    Attached,
    /// Region array owned by firmware.
    Running,
    /// Host can release the metadata and client mappings.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
    }
}
/// SMEM global directory and private contiguous metadata area.
pub struct Controller<'a, T, D> {
    toc: T,
    metadata: D,
    layout: Layout,
    cfg: Config<'a>,
    count: u32,
    state: State,
}
impl<'a, T: DmaBuffer, D: DmaBuffer> Controller<'a, T, D> {
    /// Bind SMEM item 602 and a metadata allocation without I/O.
    /// Return both on a geometry error.
    pub fn new(toc: T, metadata: D, cfg: Config<'a>) -> core::result::Result<Self, (Error, T, D)> {
        let validate = || -> Result<Layout> {
            let layout = cfg.layout()?;
            if toc.len() < TOC || metadata.len() < layout.bytes {
                return Err(Invalid::Capacity.into());
            }
            let start = toc.bus_addr().0;
            let data = metadata.bus_addr();
            let end = start.checked_add(TOC as u64).ok_or(Invalid::Address)?;
            if !toc.bus_addr().is_aligned(8) || !data.is_aligned(8) {
                return Err(Invalid::Address.into());
            }
            layout.check(data, cfg, &[])?;
            if cfg.banner_physical.0 < end
                && start < cfg.banner_physical.0 + (cfg.banner.len() + 1) as u64
            {
                return Err(Invalid::Overlap.into());
            }
            if start < data.0 + layout.bytes as u64 && data.0 < end {
                return Err(Invalid::Overlap.into());
            }
            Ok(layout)
        };
        match validate() {
            Ok(layout) => Ok(Self {
                toc,
                metadata,
                cfg,
                layout,
                state: State::Attached,
                count: 0,
            }),
            Err(e) => Err((e, toc, metadata)),
        }
    }
    /// Publication state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Published count including KELF_HEADER, or zero.
    pub const fn count(&self) -> u32 {
        self.count
    }
    fn check_owner(&self, h: &impl Barrier, active: bool) -> Result<()> {
        self.toc.sync_for_cpu(0, HOST + 32);
        let init = self.toc.read_u32_le(0);
        if init == u32::MAX {
            return Err(Error::Gone);
        }
        if init == 0 {
            return Err(Unsupported::Service.into());
        }
        h.fence(Fence::DmaRead);
        self.toc.sync_for_cpu(4, HOST + 28);
        let version = self.toc.read_u32_le(4);
        if version != REVISION {
            return Err(Unsupported::Version(version).into());
        }
        if self.toc.read_u32_le(STATUS) == START {
            return Err(Fault::Busy.into());
        }
        let valid = self.toc.read_u32_le(INIT);
        let enable = self.toc.read_u32_le(ENABLE);
        if active {
            if valid != 1
                || enable != ENABLED
                || self.toc.read_u32_le(COUNT) != self.count
                || self.toc.read_u64_le(BASE) != self.metadata.bus_addr().0
            {
                return Err(Fault::Changed.into());
            }
        } else if valid != 0 || enable == ENABLED {
            return Err(Fault::Busy.into());
        }
        Ok(())
    }
    fn invalidate(&mut self, h: &impl Barrier) {
        self.toc.write_u32_le(INIT, 0);
        self.toc.sync_for_device(INIT, 4);
        h.fence(Fence::Full);
    }
    /// Publish or replace the complete list with exclusive host ownership.
    /// Validation is complete before an existing table is withdrawn.
    /// Keep old payloads pinned through a successful replacement.
    pub fn publish(&mut self, h: &(impl Barrier + Diag), entries: &[Entry]) -> Result<()> {
        self.layout
            .check(self.metadata.bus_addr(), self.cfg, entries)?;
        let smem = self.toc.bus_addr().0;
        if entries
            .iter()
            .any(|e| e.payload.addr.0 < smem + TOC as u64 && smem < e.payload.end())
        {
            return Err(Invalid::Overlap.into());
        }
        let active = self.state == State::Running;
        self.check_owner(h, active)?;
        if self.toc.read_u32_le(8) == DISABLED {
            return Err(Unsupported::Service.into());
        }
        let (status, policy) = match self.cfg.encryption {
            Encryption::Required => (NONE, REQUIRED),
            Encryption::NotRequired => {
                if !matches!(self.toc.read_u32_le(POLICY), 0 | NOT_REQUIRED) {
                    return Err(Invalid::Encryption.into());
                }
                (DONE, NOT_REQUIRED)
            }
        };
        if active {
            self.invalidate(h);
        }
        elf::encode(&mut self.metadata, self.layout, self.cfg, entries);
        self.metadata.sync_for_device(0, self.layout.bytes);
        self.count = entries.len() as u32 + 1;
        self.toc.write_u32_le(STATUS, status);
        self.toc.write_u32_le(POLICY, policy);
        self.toc.write_u32_le(COUNT, self.count);
        self.toc.write_u64_le(BASE, self.metadata.bus_addr().0);
        self.toc.write_u32_le(ENABLE, ENABLED);
        self.toc.sync_for_device(ENABLE, 28);
        h.fence(Fence::DmaWrite);
        self.toc.write_u32_le(INIT, 1);
        self.toc.sync_for_device(INIT, 4);
        h.fence(Fence::Full);
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    /// Withdraw only this host's registration. Leave the global flags,
    /// encryption requirement and other subsystem entries intact.
    pub fn stop(&mut self, h: &(impl Barrier + Diag)) -> Result<()> {
        if self.state == State::Running {
            self.check_owner(h, true)?;
            self.invalidate(h);
            self.toc.write_u32_le(ENABLE, DISABLED);
            self.toc.write_u32_le(COUNT, 0);
            self.toc.write_u64_le(BASE, 0);
            self.toc.sync_for_device(ENABLE, 28);
            h.fence(Fence::Full);
        }
        self.count = 0;
        enter(h, &mut self.state, State::Stopped);
        Ok(())
    }
    /// The host has confirmed firmware and SMEM reset. No publication
    /// references this metadata or any of its previous client regions.
    pub fn after_reset(&mut self, h: &(impl Barrier + Diag)) {
        h.fence(Fence::Full);
        self.count = 0;
        enter(h, &mut self.state, State::Stopped);
    }
    /// Release SMEM and the region/header buffer only when quiescent.
    pub fn into_buffers(self) -> core::result::Result<(T, D), Self> {
        if self.state == State::Running {
            Err(self)
        } else {
            Ok((self.toc, self.metadata))
        }
    }
}
