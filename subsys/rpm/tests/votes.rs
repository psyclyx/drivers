//! Vote merging and active/sleep isolation.
use proptest::prelude::*;
use rpm::{Fields, Resource, Rpm, Set, Value, Vote};
use rpm_model::Model;
proptest! {
#[test]
fn atomic_merge(data in prop::collection::vec((0u32..10,any::<u32>()),0..64)){
let mut model=std::collections::BTreeMap::new();
let mut fields=Fields::<5>::new();
for batch in data.chunks(3){
let mut candidate=model.clone();
let values=batch.iter().map(|&(key,v)|{candidate.insert(key,Value::Word(v));Vote::word(key,v)}).collect::<Vec<_>>();
prop_assert_eq!(fields.merge(&values),candidate.len()<=5);
if candidate.len()<=5{model=candidate;}
prop_assert_eq!(fields.len(),model.len());
for (key,value) in &model{prop_assert_eq!(fields.get(*key),Some(*value));}
}
}
}
#[test]
fn context() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let r = Resource::new(*b"smpa", 1);
    let mut m = Model::default();
    s.run(m.vote(&s, Set::Active, r, &[Vote::word(1, 2)]))
        .unwrap();
    s.run(m.vote(&s, Set::Sleep, r, &[Vote::wide(1, 3)]))
        .unwrap();
    s.run(m.vote(&s, Set::Active, r, &[Vote::release(1)]))
        .unwrap();
    assert_eq!(m.get(Set::Active, r, 1), None);
    assert_eq!(m.get(Set::Sleep, r, 1), Some(Value::Wide(3)));
}

#[test]
fn disabled() {
    use rpm::sleep::{Votes, Wake};
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    assert!(!().available() && !().ready() && !().dirty());
    assert_eq!(().flush(1), Err(hw::Kind::Unsupported));
    assert_eq!(h.run(().prepare(&h, None)), Err(hw::Kind::Unsupported));
    assert_eq!(().notify(&h), Err(hw::Kind::Unsupported));
    assert_eq!(().resume(&h), Err(hw::Kind::Unsupported));
}
