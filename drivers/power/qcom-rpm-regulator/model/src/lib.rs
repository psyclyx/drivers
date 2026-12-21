//! Firmware view of a single RPM regulator resource.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep, time::us};
use qcom_rpm_regulator::{Config, Key, Type};
use rpm::{Resource, Rpm, Set, Value, Vote};
/// Test switcher with a short ramp.
pub const SWITCHER: Config = Config {
    resource: Resource::new(*b"smpa", 1),
    ty: Type::Smps,
    enable_time: us(80),
    slew_uv_per_us: 5000,
};
/// Model validating keys, resource and generation-specific encodings.
pub struct Model {
    cfg: Config,
    /// History and fault injection.
    pub backend: rpm_model::Model,
}
impl Model {
    /// Register one physical resource.
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            backend: rpm_model::Model::default(),
        }
    }
    /// Effective value accounting for inherited sleep defaults.
    pub fn value(&self, set: Set, key: Key) -> Option<u32> {
        let fetch = |ctx| self.backend.get(ctx, self.cfg.resource, key.code());
        if let Some(Value::Word(w)) = fetch(set).or_else(|| fetch(Set::Active)) {
            Some(w)
        } else {
            None
        }
    }
}
impl Rpm for Model {
    type Error = Kind;
    async fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        context: Set,
        rail: Resource,
        values: &[Vote],
    ) -> Result<(), Kind> {
        if rail != self.cfg.resource {
            return Err(Kind::Gone);
        }
        for (i, v) in values.iter().enumerate() {
            if values[..i].iter().any(|w| w.key == v.key) {
                return Err(Kind::Invalid);
            }
            let key = Key::ALL
                .iter()
                .find(|k| k.code() == v.key)
                .ok_or(Kind::Unsupported)?;
            match v.value {
                Value::Word(w) if key.accepts(self.cfg.ty, w) => (),
                Value::Release => (),
                _ => return Err(Kind::Device),
            }
        }
        self.backend.vote(h, context, rail, values).await
    }
}
