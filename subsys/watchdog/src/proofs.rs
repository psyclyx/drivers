//! No stale ping or incomplete round can grant service.
use crate::Round;
#[kani::proof]
fn replies() {
    let online: u64 = kani::any();
    let exempt: u64 = kani::any();
    let replies: u64 = kani::any();
    let user: bool = kani::any();
    let fresh: bool = kani::any();
    let mut round = Round::new(3, online, exempt, true);
    round.acknowledge(if fresh { 3 } else { 1 }, replies, user);
    if round.ready() {
        assert!(fresh && user);
        assert_eq!(online & !exempt & !replies, 0);
    }
}
