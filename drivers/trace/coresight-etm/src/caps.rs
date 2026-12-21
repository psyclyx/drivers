//! Read-only trace identification and capacity checks.
//! linux: etm4_init_arch_data and etm4_init_iomem_access.
use crate::{
    Result, Unsupported,
    regs::{ETE, ETMV4},
};
/// Trace unit architecture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Arch {
    /// ETMv4 minor version.
    Etm(u8),
    /// Embedded Trace Extension minor version.
    Ete(u8),
}

/// Implemented object counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Resources {
    /// Address comparator pairs.
    pub pairs: u8,
    /// Highest processor selector.
    pub processors: u8,
    /// Processor comparators.
    pub pe: u8,
    /// Resource selector count including fixed selectors.
    pub selectors: u8,
    /// Single-shot comparators.
    pub single: u8,
    /// Context ID comparators.
    pub contexts: u8,
    /// VMID comparators.
    pub vmids: u8,
    /// Physical external inputs.
    pub inputs: u16,
    /// External input selectors.
    pub external: u8,
    /// Sequencer states.
    pub states: u8,
    /// Event counters.
    pub counters: u8,
}

/// Trace unit capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Caps {
    /// Trace architecture.
    pub arch: Arch,
    /// Resource limits.
    pub resources: Resources,
    /// Trace source identifier width.
    pub id_bits: u8,
    /// Timestamp size encoding.
    pub timestamp_bits: u8,
    /// Minimum cycle threshold.
    pub minimum: u16,
    /// Implemented secure exception levels.
    pub secure: u8,
    /// Implemented nonsecure exception levels.
    pub nonsecure: u8,
    /// Number of instruction event slots.
    pub events: u8,
    /// Context identifier size encoding.
    pub context_bits: u8,
    /// VMID size encoding.
    pub vmid_bits: u8,
    /// Host trace filter implemented.
    pub filtering: bool,
    /// Optional trace facilities.
    pub features: Features,
}

hw::flags! {
    /// Optional facilities advertised by the trace unit.
    pub struct Features(u16){
        /// Instruction branch broadcast.
        BRANCH=0,"branch";
        /// Conditional instruction trace.
        CONDITIONAL=1,"conditional";
        /// Cycle counting.
        CYCLES=2,"cycles";
        /// Return stack.
        RETURN=3,"return";
        /// Stall control.
        STALL=4,"stall";
        /// Stall the processing element.
        SYSTEM_STALL=5,"system-stall";
        /// Synchronization period is fixed.
        FIXED_SYNC=6,"fixed-sync";
        /// No-overflow mode.
        NO_OVERFLOW=7,"no-overflow";
        /// ATB trigger.
        ATB_TRIGGER=8,"atb-trigger";
        /// Low-power override.
        OVERRIDE=9,"low-power";
        /// Trace system errors.
        TRACE_ERROR=10,"error";
        /// Q elements with instruction counts.
        Q=11,"q";
        /// Both counted and uncounted Q elements.
        Q_BOTH=12,"q-both";
    }
}
impl Caps {
    pub(crate) fn validate(self) -> Result<()> {
        let r = self.resources;
        if r.pairs > 8
            || r.pe > 8
            || r.single > 8
            || r.contexts > 8
            || r.vmids > 8
            || r.processors > 31
            || r.selectors > 32
            || r.external > 4
            || r.inputs > 256
            || r.states > 4
            || r.counters > 4
            || self.id_bits > 7
            || self.events == 0
            || self.events > 4
            || self.secure > 15
            || self.nonsecure > 15
        {
            return Err(Unsupported::Size.into());
        }
        Ok(())
    }
    /// Decode DEVARCH and TRCIDR0 through TRCIDR5. A legacy MMIO source
    /// with no DEVARCH can report its version via TRCIDR1. Use the
    /// system-register trace feature only if advertised by the CPU.
    pub fn decode(devarch: u32, id: [u32; 6], dfr: u64, system: bool) -> Result<Self> {
        let [r0, r1, r2, r3, r4, r5] = id;
        if system && (dfr >> 4) & 15 != 1 {
            return Err(Unsupported::Architecture.into());
        }
        let revision = (devarch >> 16) as u8 & 15;
        let arch = match devarch & 0xfff0_ffff {
            ETMV4 => Arch::Etm(revision),
            ETE => Arch::Ete(revision),
            _ if !system && devarch == 0 && (r1 >> 8) & 15 == 4 => Arch::Etm((r1 >> 4) as u8 & 15),
            _ => return Err(Unsupported::Architecture.into()),
        };
        let pairs = field(r4, 16);
        let selectors = if pairs == 0 && !matches!(arch, Arch::Etm(0..=2)) {
            0
        } else {
            (pairs + 1) * 2
        };
        let resources = Resources {
            pairs: field(r4, 0),
            processors: (((r3 >> 28) & 7) | (((r3 >> 12) & 3) << 3)) as u8,
            pe: field(r4, 12),
            selectors,
            single: field(r4, 20),
            contexts: field(r4, 24),
            vmids: field(r4, 28),
            inputs: (r5 & 511) as u16,
            external: field(r5, 9) & 7,
            states: field(r5, 25) & 7,
            counters: field(r5, 28) & 7,
        };
        let id_bits = ((r5 >> 16) & 63) as u8;
        let mut features = Features::NONE;
        for (word, bit, feature) in [
            (r0, 5, Features::BRANCH),
            (r0, 6, Features::CONDITIONAL),
            (r0, 7, Features::CYCLES),
            (r0, 9, Features::RETURN),
            (r3, 26, Features::STALL),
            (r3, 27, Features::SYSTEM_STALL),
            (r3, 25, Features::FIXED_SYNC),
            (r3, 31, Features::NO_OVERFLOW),
            (r5, 22, Features::ATB_TRIGGER),
            (r5, 23, Features::OVERRIDE),
            (r3, 24, Features::TRACE_ERROR),
        ] {
            if word & (1u32 << bit) != 0 {
                features |= feature;
            }
        }
        if r0 & (3 << 15) != 0 {
            features |= Features::Q;
        }
        if r0 & (1 << 16) != 0 {
            features |= Features::Q_BOTH;
        }
        let caps = Self {
            arch,
            resources,
            id_bits,
            timestamp_bits: ((r0 >> 24) & 31) as u8,
            minimum: (r3 & 0xfff) as u16,
            secure: field(r3, 16),
            nonsecure: field(r3, 20),
            events: (field(r0, 10) & 3) + 1,
            context_bits: ((r2 >> 5) & 31) as u8,
            vmid_bits: ((r2 >> 10) & 31) as u8,
            filtering: dfr >> 40 & 15 == 1,
            features,
        };
        caps.validate()?;
        Ok(caps)
    }
}
const fn field(r: u32, bit: u8) -> u8 {
    (r >> bit) as u8 & 15
}
