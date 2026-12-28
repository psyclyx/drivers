//! Secure firmware that sorts CPUs into classes for the GIC.
use crate::endpoint::Service;
use scm::{Mode, Reply, Request};
use sim::Bus;
use std::collections::BTreeMap;

/// The two classes.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Classes {
    /// CPUs that exist, by MPIDR, with their class.
    pub cpus: BTreeMap<u32, u8>,
}
impl Classes {
    /// All CPUs start in class 0.
    pub fn new(cpus: impl IntoIterator<Item = u32>) -> Self {
        Self {
            cpus: cpus.into_iter().map(|c| (c, 0)).collect(),
        }
    }
    /// Decode one call by position, or `None` for another command.
    pub fn accept(&mut self, r: &Request) -> Option<Reply> {
        if r.command.id() != 0x0200_1d02 {
            return None;
        }
        // Two plain values in a fast call.
        assert_eq!((r.mode, r.arginfo()), (Mode::Fast, 2));
        let [cpu, class @ (0 | 1), ..] = *r.words() else {
            panic!("no such class");
        };
        let cpu = u32::try_from(cpu).expect("the low word of an MPIDR");
        *self.cpus.get_mut(&cpu).expect("no such CPU") = class as u8;
        Some(Reply([0; 3]))
    }
}
impl Service for Classes {
    fn reply(&mut self, _: &mut Bus, r: &Request) -> Option<Reply> {
        self.accept(r)
    }
}
