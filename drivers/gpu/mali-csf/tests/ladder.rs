//! Up, down and up again, rung by rung.

mod common;

use common::*;
use mali_csf::sched::Class;
use mali_csf::{Escalation, Invalid, Rails, State};

#[test]
fn comes_up_and_runs_a_job() {
    let mut w = world().up();
    assert_eq!(w.c.state(), State::Running);
    let a = w.client(Class::Medium);
    let n = w.submit(a, 0, &store(SHARED + 8, 0xcafe));
    w.drain();
    assert_eq!(w.result(a, 0, n), Some(true));
    assert_eq!(w.shared(a, 8), 0xcafe);
    w.retire(a);
    w.clean();
}
