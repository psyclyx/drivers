//! Cleanup correlation and restart selection.
use crate::{
    Demand, Node, Protocol,
    wire::{Cleanup, completed, done},
};
#[kani::proof]
fn matching_cleanup() {
    let request: u32 = kani::any();
    let response: u32 = kani::any();
    assert_eq!(
        completed(&done(response)) == Ok(request),
        request == response
    );
}
#[kani::proof]
fn cleanup_header() {
    let data: [u8; 12] = kani::any();
    if let Ok(id) = completed(&data) {
        assert_eq!(done(id), data);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn cleanup_label() {
    let name: [u8; 3] = kani::any();
    let request = Cleanup {
        sequence: kani::any(),
        name: &name,
    };
    if let Ok(encoded) = request.bytes() {
        assert!(!name.contains(&0));
        assert_eq!(Cleanup::parse(&encoded).unwrap(), request);
    } else {
        assert!(name.contains(&0));
    }
}
#[kani::proof]
fn no_implicit_restart() {
    let i: usize = kani::any();
    let target: usize = kani::any();
    let node = Node::new(b"s", Some(kani::any()), Some(Protocol::Legacy), kani::any());
    let group = Some(kani::any());
    assert_eq!(Demand::Boot(target).select(i, group, node), i == target);
    assert_eq!(Demand::Shutdown(target).select(i, group, node), i == target);
}
#[kani::proof]
fn restart_groups() {
    let target: usize = kani::any();
    let i: usize = kani::any();
    let group: u16 = kani::any();
    let peer: u16 = kani::any();
    let active: bool = kani::any();
    let node = Node::new(b"s", Some(peer), None, active);
    let req = Demand::Crash(target);
    assert_eq!(
        req.select(i, Some(group), node),
        i == target || group == peer && active
    );
    assert_eq!(req.select(i, None, node), i == target);
}
#[kani::proof]
fn disjoint_members() {
    let target: usize = kani::any();
    let i: usize = kani::any();
    let node = Node::new(b"s", None, None, kani::any());
    assert_eq!(
        Demand::Restart(target).select(i, Some(kani::any()), node),
        i == target
    );
}
