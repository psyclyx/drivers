//! A linear context-descriptor table in caller memory, and updating one
//! descriptor while the SMMU may be using it (IHI 0070 §5.4; Linux
//! `arm_smmu_alloc_cd_tables()` for the linear case,
//! `arm_smmu_write_cd_entry()`, `arm_smmu_sync_cd()`,
//! `arm_smmu_clear_cd()`).
//!
//! One table belongs to one master (every StreamID of a device shares
//! it); its descriptor 0 is the context of the device's non-PASID
//! traffic. Linux allocates a two-level CD table when the SMMU supports
//! SubstreamIDs beyond `CTXDESC_LINEAR_CDMAX`; this driver builds linear
//! tables only (see the README).

use hw::{DmaBuffer, Fence, Hal, Mmio};

use crate::error::{Invalid, Result};
use crate::queue::CmdQueue;
use crate::strtab::store_qwords;
use crate::wire::cd::{CD_SHIFT, CD_SIZE, CTXDESC_LINEAR_CDMAX};
use crate::wire::entry::{Plan, plan};
use crate::wire::ste::{CdTablePtr, STRTAB_STE_0_S1FMT_LINEAR};
use crate::wire::{Cd, Cmd};

/// A linear CD table of `2^s1cdmax` descriptors.
#[derive(Debug)]
pub struct CdTable<D> {
    buf: D,
    s1cdmax: u8,
}

impl<D: DmaBuffer> CdTable<D> {
    /// A table of `2^s1cdmax` invalid descriptors over `buf` (64-byte
    /// aligned; at most `CTXDESC_LINEAR_CDMAX` and the SMMU's
    /// `IDR1.SSIDSIZE`, which the caller checks against
    /// [`Caps::ssid_bits`](crate::Caps::ssid_bits)).
    pub fn new(mut buf: D, s1cdmax: u8) -> Result<Self> {
        if s1cdmax > CTXDESC_LINEAR_CDMAX {
            return Err(Invalid::SubstreamId { ssid: 1 << s1cdmax }.into());
        }
        let size = CD_SIZE << s1cdmax;
        if buf.len() < size {
            return Err(Invalid::BufferTooSmall {
                need: size,
                have: buf.len(),
            }
            .into());
        }
        if !buf.bus_addr().is_aligned(CD_SIZE as u64) {
            return Err(Invalid::BufferMisaligned {
                align: CD_SIZE as u64,
            }
            .into());
        }
        buf.zero(0, size);
        buf.sync_for_device(0, size);
        Ok(Self { buf, s1cdmax })
    }

    /// What a stage-1 STE needs to point here.
    #[must_use]
    pub fn ptr(&self) -> CdTablePtr {
        CdTablePtr {
            addr: self.buf.bus_addr().0,
            s1fmt: STRTAB_STE_0_S1FMT_LINEAR as u8,
            s1cdmax: self.s1cdmax,
        }
    }

    fn offset(&self, ssid: u32) -> Result<usize> {
        if u64::from(ssid) >> self.s1cdmax != 0 {
            return Err(Invalid::SubstreamId { ssid }.into());
        }
        Ok((ssid as usize) << CD_SHIFT)
    }

    /// The descriptor in memory for `ssid`.
    pub fn cd(&self, ssid: u32) -> Result<Cd> {
        let off = self.offset(ssid)?;
        self.buf.sync_for_cpu(off, CD_SIZE);
        let mut b = [0u8; CD_SIZE];
        self.buf.read_bytes(off, &mut b);
        Ok(Cd::from_bytes(&b))
    }

    /// The plan [`write_cd`](Self::write_cd) follows.
    pub fn plan_cd(&self, ssid: u32, target: &Cd) -> Result<Plan> {
        let cur = self.cd(ssid)?;
        Ok(plan(
            &cur.0,
            &target.0,
            &cur.used(),
            &target.used(),
            &[0; 8],
        ))
    }

    /// Store one step of a plan (the qwords that change, each one 64-bit
    /// store). The caller then issues `CFGI_CD(sid, ssid, leaf)` for each
    /// of the master's StreamIDs and a `CMD_SYNC`.
    pub fn store_step(&mut self, ssid: u32, step: &[u64; 8]) -> Result<()> {
        let off = self.offset(ssid)?;
        let cur = self.cd(ssid)?;
        store_qwords(&mut self.buf, off, &cur.0, step);
        Ok(())
    }

    /// Store `cd` for `ssid` with no sequencing and no invalidation: only
    /// for a table no STE points at yet (afterwards use
    /// [`write_cd`](Self::write_cd)).
    pub fn preset(&mut self, ssid: u32, cd: &Cd) -> Result<()> {
        let off = self.offset(ssid)?;
        let cur = self.cd(ssid)?;
        store_qwords(&mut self.buf, off, &cur.0, &cd.0);
        Ok(())
    }

    /// `arm_smmu_write_cd_entry()`: move descriptor `ssid` to `target`,
    /// invalidating the copies the SMMU caches for each of `sids` after
    /// each step (`arm_smmu_sync_cd()`).
    pub async fn write_cd<H, M, D2>(
        &mut self,
        hal: &H,
        cmdq: &mut CmdQueue<M, D2>,
        sids: &[u32],
        ssid: u32,
        target: &Cd,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D2: DmaBuffer,
    {
        let plan = self.plan_cd(ssid, target)?;
        hal.fence(Fence::DmaWrite);
        for step in plan.steps() {
            self.store_step(ssid, step)?;
            cmdq.issue(
                hal,
                sids.iter()
                    .copied()
                    .map(move |sid| Cmd::cfgi_cd(sid, ssid, true)),
            )
            .await?;
        }
        Ok(())
    }

    /// `arm_smmu_clear_cd()`: make descriptor `ssid` invalid.
    pub async fn clear_cd<H, M, D2>(
        &mut self,
        hal: &H,
        cmdq: &mut CmdQueue<M, D2>,
        sids: &[u32],
        ssid: u32,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D2: DmaBuffer,
    {
        self.write_cd(hal, cmdq, sids, ssid, &Cd::INVALID).await
    }

    /// The table memory.
    pub fn buffer(&self) -> &D {
        &self.buf
    }

    /// Give the memory back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}
