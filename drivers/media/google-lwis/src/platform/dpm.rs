//! LWIS dynamic power manager and bus traffic shaper (BTS). Linux
//! `lwis_device_dpm.c`, `lwis_commands.h`, and the Anchorage, Busan
//! and Casablanca implementations of `lwis_platform_dpm_update_qos`.
use super::failure;
use crate::{Fault, Invalid, Result};
use hw::{BusAddr, Diag, Sleep, error::BusError};
use lwis::{EventId, Flags, event::PAGE_FAULT};

/// Throughput classes in LWIS clock-family order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Family {
    /// Camera processing domain.
    Cam,
    /// Camera interconnect.
    IntCam,
    /// Temporal noise reduction.
    Tnr,
    /// Memory interface.
    Mif,
    /// Internal interconnect.
    Int,
}
impl Family {
    /// The MIF and INT families use a frequency vote only when
    /// targeting the DPM itself. Other devices use a BTS block.
    #[must_use]
    pub const fn bus(self) -> bool {
        matches!(self, Self::Mif | Self::Int)
    }
}

const FAMILIES: [Family; 5] = [
    Family::Cam,
    Family::IntCam,
    Family::Tnr,
    Family::Mif,
    Family::Int,
];

/// Bandwidth request in kB/s. A zero request releases the block.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Bandwidth {
    /// Read traffic.
    pub read: u32,
    /// Write traffic.
    pub write: u32,
    /// Peak, or zero for the Linux estimate.
    pub peak: u32,
    /// Real-time requirement.
    pub realtime: u32,
}

impl Bandwidth {
    /// No traffic.
    pub const IDLE: Self = Self {
        read: 0,
        write: 0,
        peak: 0,
        realtime: 0,
    };
    /// Directional BTS request in bytes per second. Resolve an absent
    /// LWIS peak in kB/s before changing units. Preserve the real-time
    /// component independently of the sustained read and write rates.
    #[must_use]
    pub const fn traffic(self) -> interconnect::Traffic {
        let bw = self.effective();
        interconnect::Traffic::kbps(bw.read, bw.write, bw.peak, bw.realtime)
    }
    /// Linux estimates a missing peak as a quarter of the larger direction.
    #[must_use]
    pub const fn effective(self) -> Self {
        if self.peak != 0 {
            return self;
        }
        let largest = if self.read > self.write {
            self.read
        } else {
            self.write
        };
        Self {
            peak: largest / 4,
            ..self
        }
    }
}

/// Power-on policy for a target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Startup {
    /// Casablanca and devices without an initial clock request.
    Deferred,
    /// Anchorage and Busan use a core floor and a 200 MHz INT vote.
    Legacy(Family),
}

/// One target's capabilities. Resolve optional BTS block names to
/// provider IDs before constructing this value.
#[derive(Debug, Clone, Copy)]
pub struct Profile<'a> {
    /// Device ID for the provider.
    pub owner: u16,
    /// True for the DPM device itself.
    pub manager: bool,
    /// Initial clock policy.
    pub startup: Startup,
    /// Each implemented traffic block, in caller-defined order.
    pub blocks: &'a [u16],
}

/// A requested change using LWIS user-facing units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Setting {
    /// Minimum processing clock, or bus clock on the DPM.
    Frequency {
        /// Target class.
        family: Family,
        /// Frequency in hertz. Zero removes the request.
        hz: u64,
    },
    /// Traffic at one BTS block.
    Traffic {
        /// Provider ID. Omit only for a single default block.
        block: Option<u16>,
        /// Requested traffic.
        bandwidth: Bandwidth,
    },
}

/// A normalized platform service request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Vote {
    /// Throughput floor in kHz, or removal.
    Minimum(Family, Option<u32>),
    /// BTS traffic with peak resolved. Use [Bandwidth::traffic] with
    /// a directional [interconnect::Path].
    Bandwidth(u16, Bandwidth),
}

/// Physical QoS provider. Each request replaces the prior value for
/// this owner and class or block. Calls must be idempotent.
pub trait Service {
    /// Service failure.
    type Error: BusError;
    /// Commit a single normalized vote.
    fn apply<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        owner: u16,
        vote: Vote,
    ) -> impl core::future::Future<Output = core::result::Result<(), Self::Error>>;
}

/// Convert Hz to the signed kHz domain used by Exynos PM QoS.
/// Reject a nonzero request that would silently become zero.
pub fn khz(hz: u64) -> Result<Option<u32>> {
    if hz == 0 {
        return Ok(None);
    }
    let rate = hz / 1000;
    if rate == 0 || rate > i32::MAX as u64 {
        return Err(Invalid::Vote.into());
    }
    Ok(Some(rate as u32))
}

/// Committed votes for one LWIS target. The caller serializes updates
/// across all requesters and enables each target before accepting votes.
pub struct Dpm<'a> {
    cfg: Profile<'a>,
    rates: [Option<u32>; 5],
    traffic: &'a mut [Bandwidth],
    pending: Option<Vote>,
    enabled: bool,
    completed: usize,
}
impl<'a> Dpm<'a> {
    /// Bind one shadow value per traffic block. No provider access.
    pub fn new(traffic: &'a mut [Bandwidth], cfg: Profile<'a>) -> Result<Self> {
        for (i, b) in cfg.blocks.iter().enumerate() {
            if cfg.blocks[..i].contains(b) {
                return Err(Invalid::Vote.into());
            }
        }
        let traffic = traffic.get_mut(..cfg.blocks.len()).ok_or(Invalid::Vote)?;
        traffic.fill(Bandwidth::IDLE);
        Ok(Self {
            cfg,
            rates: [None; 5],
            traffic,
            pending: None,
            enabled: false,
            completed: 0,
        })
    }
    /// Effective minimum in kHz.
    #[must_use]
    pub const fn minimum(&self, family: Family) -> Option<u32> {
        self.rates[family as usize]
    }
    /// Effective bandwidth on an implemented block.
    pub fn bandwidth(&self, id: u16) -> Result<Bandwidth> {
        Ok(self.traffic[self.index(id)?])
    }
    /// Prior value to restore after an interrupted update.
    #[must_use]
    pub const fn pending(&self) -> Option<Vote> {
        self.pending
    }
    /// Completed entries in the last validated user update.
    #[must_use]
    pub const fn completed(&self) -> usize {
        self.completed
    }
    /// Startup sequence completed and teardown has not begun.
    #[must_use]
    pub const fn enabled(&self) -> bool {
        self.enabled
    }
    fn index(&self, id: u16) -> Result<usize> {
        self.cfg
            .blocks
            .iter()
            .position(|v| *v == id)
            .ok_or_else(|| Invalid::Vote.into())
    }
    fn resolve(&self, setting: Setting) -> Result<Vote> {
        match setting {
            Setting::Frequency { family, hz } => {
                if family.bus() && !self.cfg.manager {
                    return Err(Invalid::Vote.into());
                }
                Ok(Vote::Minimum(family, khz(hz)?))
            }
            Setting::Traffic { block, bandwidth } => {
                let id = match (block, self.cfg.blocks) {
                    (Some(id), _) => {
                        self.index(id)?;
                        id
                    }
                    (None, [id]) => *id,
                    _ => return Err(Invalid::Vote.into()),
                };
                Ok(Vote::Bandwidth(id, bandwidth.effective()))
            }
        }
    }
    fn prior(&self, v: Vote) -> Result<Vote> {
        Ok(match v {
            Vote::Minimum(f, _) => Vote::Minimum(f, self.minimum(f)),
            Vote::Bandwidth(b, _) => Vote::Bandwidth(b, self.bandwidth(b)?),
        })
    }
    fn idle(&self) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Pending.into());
        }
        Ok(())
    }
    async fn set<H: Sleep + Diag + ?Sized, P: Service + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        vote: Vote,
    ) -> Result<()> {
        let old = self.prior(vote)?;
        if old == vote {
            return Ok(());
        }
        self.pending = Some(old);
        p.apply(h, self.cfg.owner, vote)
            .await
            .map_err(|e| failure(e, Fault::Vote))?;
        match vote {
            Vote::Minimum(family, rate) => self.rates[family as usize] = rate,
            Vote::Bandwidth(block, bw) => {
                let i = self.index(block)?;
                self.traffic[i] = bw;
            }
        }
        self.pending = None;
        Ok(())
    }
    /// Establish this target's initial requests. Recover a failed
    /// provider call before retrying or unwinding with `stop`.
    pub async fn start<H: Sleep + Diag + ?Sized, P: Service + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.idle()?;
        if self.enabled {
            return Ok(());
        }
        if let Startup::Legacy(f) = self.cfg.startup {
            self.set(p, h, Vote::Minimum(f, Some(67_000))).await?;
            self.set(p, h, Vote::Minimum(Family::Int, Some(200_000)))
                .await?;
        }
        self.enabled = true;
        Ok(())
    }
    /// Preflight all votes. Commit in order, keeping successful earlier
    /// votes if a later request fails.
    pub async fn update<H: Sleep + Diag + ?Sized, P: Service + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
        settings: &[Setting],
    ) -> Result<()> {
        self.idle()?;
        if !self.enabled {
            return Err(Invalid::State.into());
        }
        for &setting in settings {
            self.resolve(setting)?;
        }
        self.completed = 0;
        for &setting in settings {
            let vote = self.resolve(setting)?;
            self.set(p, h, vote).await?;
            self.completed += 1;
        }
        Ok(())
    }
    /// Restore the previous committed vote after cancellation or failure.
    pub async fn recover<H: Sleep + Diag + ?Sized, P: Service + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        if let Some(v) = self.pending {
            p.apply(h, self.cfg.owner, v)
                .await
                .map_err(|e| failure(e, Fault::Vote))?;
            self.pending = None;
        }
        Ok(())
    }
    /// Withdraw traffic, then throughput floors, including partially
    /// committed startup requests.
    pub async fn stop<H: Sleep + Diag + ?Sized, P: Service + ?Sized>(
        &mut self,
        p: &mut P,
        h: &H,
    ) -> Result<()> {
        self.idle()?;
        self.enabled = false;
        for &block in self.cfg.blocks {
            self.set(p, h, Vote::Bandwidth(block, Bandwidth::IDLE))
                .await?;
        }
        for f in FAMILIES {
            self.set(p, h, Vote::Minimum(f, None)).await?;
        }
        Ok(())
    }
}

/// Payload from `lwis_iommu_fault_handler`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PageFault {
    /// Device virtual address.
    pub address: BusAddr,
    /// Platform fault flags.
    pub flags: u32,
}

impl PageFault {
    /// Convert a first-stage SysMMU fault. The Linux v9 notifier
    /// publishes the fault IOVA and sets PASID_VALID for nonzero VIDs.
    /// Stage-two violations report a physical address separately.
    /// linux: samsung-iommu-fault-v9.c, lwis_iommu_fault_handler().
    #[must_use]
    pub const fn from_sysmmu(fault: iommu::Fault) -> Self {
        let flags = match fault.pasid {
            None | Some(0) => 0,
            Some(_) => 1,
        };
        Self {
            address: BusAddr(fault.iova),
            flags,
        }
    }

    /// Two little-endian 64-bit fields in the LWIS
    /// `lwis_mem_page_fault_event_payload` from `lwis_commands.h`.
    #[must_use]
    pub fn payload(self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[..8].copy_from_slice(&self.address.0.to_le_bytes());
        b[8..].copy_from_slice(&u64::from(self.flags).to_le_bytes());
        b
    }

    /// Event ID to accompany this payload in a client's critical queue.
    #[must_use]
    pub const fn event(owner: u16) -> EventId {
        // The nonzero code makes this valid even with owner zero.
        match EventId::new(owner, PAGE_FAULT, Flags::NONE) {
            Some(id) => id,
            None => unreachable!(),
        }
    }
}

#[cfg(kani)]
#[kani::proof]
fn iommu_event_payload_round_trip() {
    let iova: u64 = kani::any();
    let vid: Option<u32> = kani::any();
    let p = PageFault::from_sysmmu(iommu::Fault {
        device: 0,
        iova,
        access: iommu::Access::Write,
        reason: iommu::Reason::Unmapped,
        pasid: vid,
        code: 1,
    })
    .payload();
    assert_eq!(u64::from_le_bytes(p[..8].try_into().unwrap()), iova);
    assert_eq!(
        u64::from_le_bytes(p[8..].try_into().unwrap()),
        u64::from(vid.unwrap_or(0) != 0)
    );
}
