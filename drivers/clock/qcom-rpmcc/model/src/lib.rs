//! Holi RPM clock service validating resource IDs, keys and gate votes.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use qcom_rpmcc::{
    Clock, Kind as Parameter,
    clocks::{ENABLE, SCALING},
};
use rpm::{Resource, Rpm, Set, Value, Vote};
/// Clock-specific RPM model.
#[derive(Default)]
pub struct Model {
    /// Backend, including failure injection.
    pub backend: rpm_model::Model,
}
impl Model {
    /// Last observed vote for one side of a physical pair.
    pub fn vote_for(&self, c: Clock, set: Set) -> u32 {
        match self.backend.get(set, c.resource(), c.key()) {
            Some(Value::Word(v)) => v,
            _ => 0,
        }
    }
    /// Scaling enabled in a given power context.
    pub fn scaling(&self, set: Set) -> bool {
        self.backend.get(set, SCALING, ENABLE) == Some(Value::Word(1))
    }
}
impl Rpm for Model {
    type Error = Kind;
    async fn vote<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        set: Set,
        r: Resource,
        v: &[Vote],
    ) -> Result<(), Kind> {
        let [
            Vote {
                key,
                value: Value::Word(value),
            },
        ] = v
        else {
            return Err(Kind::Invalid);
        };
        if r == SCALING {
            if *key != ENABLE || *value != 1 || set == Set::Active && !self.scaling(Set::Sleep) {
                return Err(Kind::Device);
            }
        } else {
            let c = Clock::ALL
                .iter()
                .find(|c| c.resource() == r)
                .ok_or(Kind::Unsupported)?;
            if *key != c.key() || c.kind() != Parameter::Rate && *value > 1 {
                return Err(Kind::Invalid);
            }
        }
        self.backend.vote(h, set, r, v).await
    }
}
