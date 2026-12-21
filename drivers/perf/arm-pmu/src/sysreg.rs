//! Caller-owned system register access. Execute MRS/MSR and ISB on
//! the bound processor, or a CPU attached to the DSU. The interface is
//! shared with an IRQ handle, which never touches the selector.
use crate::{
    Detected, Event, Fault, Invalid, Layout, Result, Unit, Unsupported,
    error::bus,
    regs::{
        AMCNTENSET0_EL0, CHAIN, CLUSTERPMCCNTR_EL1, CLUSTERPMCEID0_EL1, CLUSTERPMCEID1_EL1,
        CLUSTERPMCNTENCLR_EL1, CLUSTERPMCNTENSET_EL1, CLUSTERPMCR_EL1, CLUSTERPMINTENCLR_EL1,
        CLUSTERPMINTENSET_EL1, CLUSTERPMOVSCLR_EL1, CLUSTERPMSELR_EL1, CLUSTERPMXEVCNTR_EL1,
        CLUSTERPMXEVTYPER_EL1, CYCLE, ID_AA64DFR0_EL1, ID_AA64PFR0_EL1, INCLUDE_EL2, PMCCFILTR_EL0,
        PMCCNTR_EL0, PMCEID0_EL0, PMCEID1_EL0, PMCNTENCLR_EL0, PMCNTENSET_EL0, PMCR_C, PMCR_EL0,
        PMCR_LC, PMCR_LP, PMCR_P, PMINTENCLR_EL1, PMINTENSET_EL1, PMMIR_EL1, PMOVSCLR_EL0,
        PMUSERENR_EL0, Register, pmevcntr, pmevtyper,
    },
    wire::event_bitmap,
};
pub use arm_sysreg::Access;
#[derive(Clone)]
pub(crate) struct Bank<S> {
    pub(crate) port: S,
    pub(crate) unit: Unit,
}
impl<S: Access> Bank<S> {
    #[inline]
    fn reg(&self, cpu: Register, cluster: Register) -> Register {
        match self.unit {
            Unit::Core => cpu,
            Unit::Dsu => cluster,
        }
    }
    #[inline]
    pub(crate) fn read(&self, reg: Register) -> Result<u64> {
        self.port.read(reg).map_err(bus)
    }
    #[inline]
    pub(crate) fn write(&self, reg: Register, v: u64) -> Result<()> {
        self.port.write(reg, v).map_err(bus)
    }
    #[inline]
    fn sync(&self) -> Result<()> {
        self.port.isb().map_err(bus)
    }
    fn control(&self) -> Register {
        self.reg(PMCR_EL0, CLUSTERPMCR_EL1)
    }
    pub(crate) fn switch(&self, on: bool) -> Result<()> {
        let pmcr = self.read(self.control())? & 0xf8;
        self.sync()?;
        self.write(self.control(), pmcr | u64::from(on))?;
        self.sync()
    }
    /// linux: __armv8_pmuv3_probe_pmu, dsu_pmu_probe_pmu.
    pub(crate) fn probe(&self, activity: bool) -> Result<Detected> {
        let core = self.unit == Unit::Core;
        let version = if core {
            let v = ((self.read(ID_AA64DFR0_EL1)? >> 8) & 15) as u8;
            if !matches!(v, 1 | 4..=9) {
                return Err(Unsupported::Version(v).into());
            }
            v
        } else {
            0
        };
        let pmcr = self.read(self.control())?;
        let counters = ((pmcr >> 11) & 31) as u8;
        if !core && counters == 0 {
            return Err(Unsupported::Missing.into());
        }
        let events = [
            self.read(self.reg(PMCEID0_EL0, CLUSTERPMCEID0_EL1))?,
            self.read(self.reg(PMCEID1_EL0, CLUSTERPMCEID1_EL1))?,
        ];
        let pmmir = if version >= 5 {
            self.read(PMMIR_EL1)? as u32
        } else {
            0
        };
        let activity = if core && activity && (self.read(ID_AA64PFR0_EL1)? >> 44) & 15 != 0 {
            (self.read(AMCNTENSET0_EL0)? & 15) as u8
        } else {
            0
        };
        // Probe DSU widths only after disabling all event sources.
        self.switch(false)?;
        let (long, cycle) = if core {
            (version >= 6, true)
        } else {
            self.cluster_write(0, CLUSTERPMXEVCNTR_EL1, u64::MAX)?;
            let wide = self.cluster_read(0)? == u64::MAX;
            self.write(CLUSTERPMCCNTR_EL1, u64::MAX)?;
            self.sync()?;
            (wide, self.read(CLUSTERPMCCNTR_EL1)? == u64::MAX)
        };
        Ok(Detected {
            unit: self.unit,
            version,
            counters,
            cycle,
            long,
            common: event_bitmap(events, false),
            extended: if core { event_bitmap(events, true) } else { 0 },
            pmmir,
            activity,
            implementer: (pmcr >> 24) as u8,
            id: (pmcr >> 16) as u8,
        })
    }
    pub(crate) fn reset(&self, d: Detected) -> Result<()> {
        let mask = d.mask();
        self.disable(mask)?;
        let mut control = PMCR_P | PMCR_C | PMCR_LC;
        if self.unit == Unit::Core {
            if d.long {
                control |= PMCR_LP;
            }
            self.write(PMUSERENR_EL0, 0)?;
        }
        self.sync()?;
        self.write(self.control(), control)?;
        self.sync()
    }
    #[inline]
    fn status(&self) -> Register {
        self.reg(PMOVSCLR_EL0, CLUSTERPMOVSCLR_EL1)
    }
    /// Only the handler writes back the pending flags that it observed.
    #[inline]
    pub(crate) fn ack(&self, mask: u32) -> Result<u32> {
        let pending = self.read(self.status())? as u32 & mask;
        if pending != 0 {
            self.write(self.status(), pending.into())?;
            self.sync()?;
        }
        Ok(pending)
    }
    pub(crate) fn disable(&self, bits: u32) -> Result<()> {
        let mask = u64::from(bits);
        self.write(self.reg(PMCNTENCLR_EL0, CLUSTERPMCNTENCLR_EL1), mask)?;
        self.sync()?;
        self.write(self.reg(PMINTENCLR_EL1, CLUSTERPMINTENCLR_EL1), mask)?;
        self.sync()?;
        self.write(self.status(), mask)?;
        self.sync()
    }
    fn cluster_select(&self, index: u8) -> Result<()> {
        self.write(CLUSTERPMSELR_EL1, index.into())?;
        self.sync()
    }
    fn cluster_read(&self, index: u8) -> Result<u64> {
        self.cluster_select(index)?;
        self.read(CLUSTERPMXEVCNTR_EL1)
    }
    fn cluster_write(&self, index: u8, reg: Register, value: u64) -> Result<()> {
        self.cluster_select(index)?;
        self.write(reg, value)?;
        self.sync()
    }
    #[inline]
    fn value(&self, i: u8) -> Result<u64> {
        if i == CYCLE {
            return self.read(self.reg(PMCCNTR_EL0, CLUSTERPMCCNTR_EL1));
        }
        match self.unit {
            Unit::Core => self.read(pmevcntr(i).ok_or(Invalid::Reserved)?),
            Unit::Dsu => self.cluster_read(i),
        }
    }
    #[inline]
    pub(crate) fn count(&self, layout: Layout, reads: u8) -> Result<u64> {
        let hi = layout.index();
        if !layout.paired() {
            return Ok(self.value(hi)? & layout.mask());
        }
        // Bound coherent samples across a low-counter rollover. No wait.
        let mut upper = self.value(hi)? as u32;
        for _ in 0..reads {
            let low = self.value(layout.low())? as u32;
            let check = self.value(hi)? as u32;
            if upper == check {
                return Ok((u64::from(upper) << 32) | u64::from(low));
            }
            upper = check;
        }
        Err(Fault::Unstable.into())
    }
    /// linux: armv8pmu_write_counter, __dsu_pmu_write_counter.
    pub(crate) fn load(&self, layout: Layout, value: u64) -> Result<()> {
        let encoded = layout.encode(value);
        if layout.index() == CYCLE {
            self.write(self.reg(PMCCNTR_EL0, CLUSTERPMCCNTR_EL1), encoded)?;
        } else if self.unit == Unit::Dsu {
            self.cluster_write(layout.index(), CLUSTERPMXEVCNTR_EL1, encoded)?;
        } else {
            let low = pmevcntr(layout.low()).ok_or(Invalid::Reserved)?;
            if layout.paired() {
                let high = pmevcntr(layout.index()).ok_or(Invalid::Reserved)?;
                self.write(high, encoded >> 32)?;
                self.write(low, encoded & 0xffff_ffff)?;
            } else {
                self.write(low, encoded)?;
            }
        }
        Ok(())
    }
    /// linux: armv8pmu_write_event_type, dsu_pmu_start.
    pub(crate) fn program(&self, layout: Layout, event: Event, start: u64) -> Result<()> {
        self.load(layout, start)?;
        let selector = event.selector(self.unit);
        if layout.index() == CYCLE {
            if self.unit == Unit::Core {
                self.write(PMCCFILTR_EL0, event.filter.bits())?;
            }
        } else if self.unit == Unit::Dsu {
            self.cluster_write(layout.index(), CLUSTERPMXEVTYPER_EL1, selector)?;
        } else {
            self.write(pmevtyper(layout.low()).ok_or(Invalid::Reserved)?, selector)?;
            if layout.paired() {
                self.write(
                    pmevtyper(layout.index()).ok_or(Invalid::Reserved)?,
                    u64::from(CHAIN) | INCLUDE_EL2,
                )?;
            }
        }
        self.write(
            self.reg(PMINTENSET_EL1, CLUSTERPMINTENSET_EL1),
            1 << layout.index(),
        )?;
        self.sync()?;
        self.write(
            self.reg(PMCNTENSET_EL0, CLUSTERPMCNTENSET_EL1),
            layout.bits().into(),
        )?;
        self.sync()
    }
}
