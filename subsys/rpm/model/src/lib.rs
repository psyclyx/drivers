//! In-memory Resource Power Manager for client drivers.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use rpm::{Resource, Rpm, Set, Value, Vote};
use std::collections::BTreeMap;
/// One submitted resource update.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Message {
    /// Selected context.
    pub set: Set,
    /// Target.
    pub resource: Resource,
    /// Fields in transmission order.
    pub values: Vec<Vote>,
}

/// Recording adapter with per-key state and indexed failure injection.
#[derive(Default)]
pub struct Model {
    /// All attempts, including failed submissions.
    pub sent: Vec<Message>,
    /// Fail a zero-based attempt with the specified error.
    pub fail: Option<(usize, Kind)>,
    map: BTreeMap<(u8, Resource, u32), Value>,
}
impl Model {
    /// Last applied value in this context.
    pub fn get(&self, set: Set, r: Resource, key: u32) -> Option<Value> {
        self.map.get(&(set as u8, r, key)).copied()
    }
    /// Execute and record one request.
    pub fn apply(&mut self, set: Set, resource: Resource, values: &[Vote]) -> Result<(), Kind> {
        let idx = self.sent.len();
        self.sent.push(Message {
            set,
            resource,
            values: values.to_vec(),
        });
        if let Some((n, e)) = self.fail
            && idx == n
        {
            return Err(e);
        }
        if values.is_empty() {
            return Err(Kind::Invalid);
        }
        for v in values {
            let key = (set as u8, resource, v.key);
            if v.value == Value::Release {
                self.map.remove(&key);
            } else {
                self.map.insert(key, v.value);
            }
        }
        Ok(())
    }
}
impl Rpm for Model {
    type Error = Kind;
    fn vote<H: Diag + Sleep + ?Sized>(
        &mut self,
        _: &H,
        set: Set,
        r: Resource,
        values: &[Vote],
    ) -> impl core::future::Future<Output = Result<(), Kind>> {
        core::future::ready(self.apply(set, r, values))
    }
}

// An immediate transport never buffers votes.
impl rpm::sleep::Votes for Model {
    type Error = Kind;
    fn available(&self) -> bool {
        true
    }
    fn dirty(&self) -> bool {
        false
    }
    fn flush(&mut self, _: usize) -> Result<usize, Kind> {
        Ok(0)
    }
}
