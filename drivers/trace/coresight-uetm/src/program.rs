//! What to trace. The fields are opaque here: their bits belong to the
//! processor and come from its trace tools.
use crate::Kind;
use coresight::TraceId;

/// linux: UETM_ATB_CFG_ATID_MASK.
const ATID: u64 = 0x7f;

/// One of the four trigger states. The second element of a pair is for the
/// second comparator, which core monitors lack.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct State {
    /// Data mask.
    pub data_mask: [u64; 2],
    /// Trigger mask.
    pub trigger_mask: [u64; 2],
    /// Data match.
    pub data_match: [u64; 2],
    /// Trigger match.
    pub trigger_match: [u64; 2],
    /// What to do in this state.
    pub control: u64,
    /// Counter setting.
    pub counter: [u64; 2],
}
/// The register image. All zero after `default`, like after a reset by the
/// vendor driver. linux: struct uetm_reg_config.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Program {
    /// Logic analyser control. linux: ocla_cfg.
    pub analyser: u64,
    /// Two more of these in an uncore monitor. linux: ocla_cfg1, ocla_cfg2.
    pub analyser_uncore: [u64; 2],
    /// Trace bus control. The driver puts the trace ID in bits 0 to 6.
    pub bus: u64,
    /// Monitor control. linux: uetm_cfg.
    pub control: u64,
    /// Trigger states.
    pub states: [State; 4],
    /// Mask for tracing differences only.
    pub difference_mask: [u64; 2],
    /// Trace selection of the register unit. linux: reu_hwtrace_cfg.
    pub register_unit: u64,
    /// Trace selection of the load and store unit. linux: lsu_hwtrace_cfg.
    pub load_store: u64,
    /// Trace selection of the MMU. linux: mmu_hwtrace_cfg.
    pub mmu: u64,
}
impl Program {
    /// The words in register order, [`Kind::words`] of them.
    /// linux: uetm_store_config.
    pub fn words(&self, kind: Kind, id: TraceId) -> impl Iterator<Item = u64> + '_ {
        let lanes = kind.lanes();
        let uncore = kind == Kind::Uncore;
        let table = move |field: fn(&State) -> &[u64; 2]| {
            self.states
                .iter()
                .flat_map(move |s| field(s)[..lanes].iter().copied())
        };
        let first = if uncore {
            self.analyser_uncore[0]
        } else {
            self.analyser
        };
        let last = [self.analyser_uncore[1], self.analyser];
        [first, self.bus & !ATID | u64::from(id.get()), self.control]
            .into_iter()
            .chain(table(|s| &s.data_mask))
            .chain(table(|s| &s.trigger_mask))
            .chain(table(|s| &s.data_match))
            .chain(table(|s| &s.trigger_match))
            .chain(self.states.iter().map(|s| s.control))
            .chain(table(|s| &s.counter))
            .chain(last.into_iter().take(if uncore { 2 } else { 0 }))
            .chain(self.difference_mask[..lanes].iter().copied())
            .chain([self.register_unit, self.load_store, self.mmu])
    }
}
