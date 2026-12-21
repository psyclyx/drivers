//! Holi NoC arbitration registers and RPM bandwidth endpoint.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use qcom_icc::{holi::RESOURCES, vote::BW};
use rpm::{Resource, Rpm, Set, Value, Vote};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
/// Clock recording and failure injection.
pub type Clocks = clock_model::Model<u16>;
/// Initial value of each arbitration control word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Pattern used for the fields shared with other clients.
    pub reset: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self { reset: RESET }
    }
}
/// Fault affecting one QoS generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The selected byte offset is isolated. Other ports remain accessible.
    Isolate(usize),
    /// Writes at the selected offset disappear while reads still work.
    Unlatched(usize),
}
/// One aperture. Unrelated bits start set for read-modify-write tests.
pub struct Model {
    cfg: ModelConfig,
    fault: Option<Fault>,
    presence: Presence,
    words: BTreeMap<usize, u32>,
}
/// Reset value used to detect unrelated writes.
pub const RESET: u32 = 0xa5a5_5a5a;
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initialize an independent BIMC or System NoC window.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: None,
            presence: Presence::new(0x4_0000),
            words: BTreeMap::new(),
        }
    }
    /// Initial register values.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Isolate one register or restore its normal access.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Register at the given offset.
    pub fn get(&self, o: usize) -> u32 {
        self.words.get(&o).copied().unwrap_or(self.cfg.reset)
    }
    /// Count of distinct registers touched.
    pub fn touched(&self) -> usize {
        self.words.len()
    }
    /// Simulate power loss or removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if self.fault == Some(Fault::Isolate(o)) {
            return u32::MAX;
        }
        self.get(o)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, value: u32) {
        if !matches!(self.fault, Some(Fault::Isolate(i) | Fault::Unlatched(i)) if o == i) {
            self.words.insert(o, value);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
/// RPM with the 19 bandwidth resources.
#[derive(Default)]
pub struct Service {
    /// History and fault injection.
    pub backend: rpm_model::Model,
}
impl Rpm for Service {
    type Error = Kind;
    async fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        r: Resource,
        v: &[Vote],
    ) -> Result<(), Kind> {
        if !RESOURCES.contains(&r)
            || !matches!(
                v,
                [Vote {
                    key: BW,
                    value: Value::Wide(_)
                }]
            )
        {
            return Err(Kind::Invalid);
        }
        self.backend.vote(h, set, r, v).await
    }
}
