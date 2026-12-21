//! GS watchdog notices and status records. Linux hardlockup-debug.c,
//! debug-snapshot.c and SMC_CMD_LOCKUP_NOTICE in exynos-smc.h.
//!
//! EL3 owns the notification after registration. The host supplies a trusted
//! kernel handler and a dedicated coherent parameter allocation with its own
//! architecture-specific resume routine already installed and synchronized.
//! The driver does not install or execute instructions. Keep the handler,
//! parameter allocation and DSS header pinned until monitor reset.
use super::{Controller, State, publish, w};
use crate::{Fault, Invalid, Item, Result};
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Fence, lifecycle::enter};
use smccc::{Function, Monitor, Registers};

/// SMC_CMD_LOCKUP_NOTICE.
pub const REGISTER: Function = Function::parse(0x8200_007c).unwrap();
/// SMC_CMD_KERNEL_PANIC_NOTICE.
pub const PANIC_NOTICE: Function = Function::parse(0x8200_007a).unwrap();
/// Offset of the kernel-provided resume routine.
pub const RESUME: usize = 16;
/// Firmware-published pending FIQ identification word.
pub const PENDING: usize = 36;
/// Size of hardlockup_param_type on ARM64.
pub const BYTES: usize = 40;
/// First per-CPU FIQ/SGI marker, with an eight-byte stride.
pub const MARKERS: usize = w::LAST_PC + 8 * w::CPUS;
// Marker 3 occupies the quick directory pointer when both features use
// the same header. The reservation validation rejects that combination.
const _: () = assert!(MARKERS + 3 * 8 == w::QD_ENTRY);

/// Monitor route and CPU identification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Address of the pinned kernel exception entry.
    pub handler: u64,
    /// Primary watchdog warning interrupt.
    pub hwirq: u32,
    /// Logical CPU stride per cluster in the pending word.
    pub cluster_stride: u8,
}

impl Config {
    /// Linux CLUSTER_0_CORE_NR.
    pub const LINUX_STRIDE: u8 = 6;
    fn validate(self) -> Result<()> {
        if self.handler == 0 || !self.handler.is_multiple_of(4) {
            return Err(Invalid::Address.into());
        }
        if !(32..=1019).contains(&self.hwirq) || self.cluster_stride == 0 {
            return Err(Invalid::Record.into());
        }
        Ok(())
    }
}
/// Lockup monitor ownership.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Registration {
    /// No notice holds the allocation.
    Free,
    /// The monitor may have consumed the registration.
    Pending,
    /// The watchdog handler is registered.
    Active,
    /// A panic notice has been submitted.
    Notified,
    /// Registration released. Start another snapshot before registering again.
    Retired,
}
hw::staged! {
    Registration {
        Free => Attached,
        Pending => Handoff,
        Active => Running,
        Notified => Running,
        Retired => Stopped,
    }
}
pub(super) struct Notice {
    phase: Registration,
    cfg: Option<Config>,
    requested: u16,
}
impl Notice {
    pub(super) const fn new() -> Self {
        Self {
            phase: Registration::Free,
            cfg: None,
            requested: 0,
        }
    }
}

/// Exception source reported by EL3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// EL1 watchdog.
    El1Fiq,
    /// EL1 software interrupt.
    El1Sgi,
    /// EL2 watchdog.
    El2Fiq,
    /// EL2 software interrupt.
    El2Sgi,
}

impl Source {
    /// Recognize only the four firmware markers.
    #[inline]
    pub const fn parse(raw: u32) -> Option<Self> {
        match raw {
            0xdead_beef => Some(Self::El1Fiq),
            0xdead_bef0 => Some(Self::El1Sgi),
            0xdead_beeb => Some(Self::El2Fiq),
            0xdead_beec => Some(Self::El2Sgi),
            _ => None,
        }
    }
}
/// One stable firmware observation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Origin of the record.
    pub source: Source,
    /// Saved PC, absent when the pending FIQ requires the live register.
    pub pc: Option<u64>,
}

/// Decode a nonzero FIQ stamp without allowing a bad MPIDR to alias a CPU.
#[inline]
pub const fn pending(word: u32, stride: u8, cpus: u8) -> Option<u8> {
    if word == 0 || stride == 0 {
        return None;
    }
    let cpu = (word & 0xff) * (stride as u32) + ((word >> 8) & 0xff);
    if cpu < cpus as u32 {
        Some(cpu as u8)
    } else {
        None
    }
}

// exynos_smc passes native unsigned long values directly to arm_smccc_smc,
// including the kernel entry and up to 36 address bits. Do not truncate
// these legacy vendor arguments to W registers based on the function ID.
fn call(h: &(impl Barrier + ?Sized), m: &mut impl Monitor, r: Registers) -> Result<()> {
    let status = super::monitor_status(h, m, r)?;
    if status != 0 {
        return Err(Fault::Status(status).into());
    }
    Ok(())
}
impl<D: DmaBuffer> Controller<'_, D> {
    /// Whether a registration might still hold the allocations.
    pub const fn registration(&self) -> Registration {
        self.notice.phase
    }
    fn pc_base(&self) -> BusAddr {
        self.regions[self.header]
            .memory
            .bus_addr()
            .offset(w::LAST_PC as u64)
    }
    fn live(&self) -> Result<Config> {
        self.require(State::Running)?;
        self.notice.cfg.ok_or(Invalid::State.into())
    }
    /// Register a trusted kernel entry and its prepared parameter page.
    /// Bytes `RESUME..PENDING` are owned by the host. A failed call may
    /// have reached the monitor. Resolve it with [Self::after_monitor_reset].
    pub fn register_lockup(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        m: &mut impl Monitor,
        cfg: Config,
    ) -> Result<()> {
        self.require(State::Running)?;
        cfg.validate()?;
        if self.registration() != Registration::Free {
            return Err(Invalid::State.into());
        }
        let i = self.plan.get(Item::Lockup).ok_or(Invalid::Region)?;
        let pc = self.pc_base();
        let d = &mut self.regions[i].memory;
        let physical = d.bus_addr();
        d.write_u64_le(0, pc.0);
        d.write_u64_le(8, physical.0 + RESUME as u64);
        d.write_u32_le(PENDING, 0);
        d.sync_for_device(0, BYTES);
        enter(h, &mut self.notice.phase, Registration::Pending);
        call(
            h,
            m,
            [
                u64::from(REGISTER.raw()),
                cfg.handler,
                u64::from(cfg.hwirq),
                physical.0,
                0,
                0,
                0,
                0,
            ],
        )?;
        self.notice.cfg = Some(cfg);
        enter(h, &mut self.notice.phase, Registration::Active);
        Ok(())
    }
    /// Ask EL3 to notify the other online CPUs on a host panic. Issue this
    /// only for a host-originated panic. The caller owns the rendezvous
    /// deadline. A lost reply must not cause a repeated request.
    pub fn notify_panic(
        &mut self,
        h: &(impl Barrier + Diag + ?Sized),
        m: &mut impl Monitor,
        online: u16,
        current: u8,
    ) -> Result<u16> {
        let cfg = self.live()?;
        self.cpu(current)?;
        if self.registration() != Registration::Active {
            return Err(Invalid::State.into());
        }
        if online >> self.cfg.cpus != 0 || online & (1 << current) == 0 {
            return Err(Invalid::Cpu.into());
        }
        let peers = online & !(1 << current);
        if peers != 0 {
            if self.locked_cpus(h, online)? != 0 {
                return Err(Invalid::State.into());
            }
            self.notice.requested = peers;
            enter(h, &mut self.notice.phase, Registration::Notified);
            call(
                h,
                m,
                [
                    u64::from(PANIC_NOTICE.raw()),
                    u64::from(peers),
                    cfg.handler,
                    self.pc_base().0,
                    0,
                    0,
                    0,
                    0,
                ],
            )?;
        }
        Ok(peers)
    }
    /// Mask of online CPU slots carrying recognized lockup markers.
    #[inline]
    pub fn locked_cpus(&self, h: &(impl Barrier + ?Sized), online: u16) -> Result<u16> {
        self.live()?;
        if online >> self.cfg.cpus != 0 {
            return Err(Invalid::Cpu.into());
        }
        let d = &self.regions[self.header].memory;
        d.sync_for_cpu(MARKERS, 8 * usize::from(self.cfg.cpus));
        let mut locked = 0;
        for i in 0..usize::from(self.cfg.cpus) {
            if online & (1 << i) != 0 && Source::parse(d.read_u32_le(MARKERS + 8 * i)).is_some() {
                locked |= 1 << i;
            }
        }
        h.fence(Fence::DmaRead);
        Ok(locked)
    }
    /// Observe a published CPU status after the FIQ, outside the trap entry.
    /// A pending CPU uses the live exception context.
    #[inline]
    pub fn lockup_status(&self, h: &(impl Barrier + ?Sized), cpu: u8) -> Result<Option<Report>> {
        let cfg = self.live()?;
        let i = self.cpu(cpu)?;
        let d = &self.regions[self.header].memory;
        let param = &self.regions[self.plan.get(Item::Lockup).ok_or(Invalid::Region)?].memory;
        let marker = MARKERS + 8 * i;
        d.sync_for_cpu(marker, 4);
        let raw = d.read_u32_le(marker);
        let Some(source) = Source::parse(raw) else {
            return Ok(None);
        };
        h.fence(Fence::DmaRead);
        param.sync_for_cpu(PENDING, 4);
        let stamp = param.read_u32_le(PENDING);
        let pc = if pending(stamp, cfg.cluster_stride, self.cfg.cpus) == Some(cpu) {
            None
        } else {
            let at = w::LAST_PC + 8 * i;
            d.sync_for_cpu(at, 8);
            Some(d.read_u64_le(at))
        };
        h.fence(Fence::DmaRead);
        d.sync_for_cpu(marker, 4);
        param.sync_for_cpu(PENDING, 4);
        if d.read_u32_le(marker) != raw || param.read_u32_le(PENDING) != stamp {
            return Err(Fault::Changed.into());
        }
        Ok(Some(Report { source, pc }))
    }
    /// Publish the cache-flush flag after the host has completed its cache
    /// maintenance and saved every affected online core's context.
    pub fn complete_lockup(&mut self, h: &(impl Barrier + ?Sized), online: u16) -> Result<bool> {
        let affected = self.locked_cpus(h, online)? | self.notice.requested;
        if affected == 0 || affected & !self.saved != 0 {
            return Ok(false);
        }
        publish(h, &mut self.regions[self.header].memory, w::FLUSH, 1);
        Ok(true)
    }
    /// Confirm that EL3 and all handlers have stopped using the registration.
    /// Required before withdrawing a registered header.
    pub fn after_monitor_reset(&mut self, h: &(impl Barrier + Diag + ?Sized)) {
        h.fence(Fence::Full);
        self.notice.cfg = None;
        self.notice.requested = 0;
        enter(h, &mut self.notice.phase, Registration::Retired);
    }
}
