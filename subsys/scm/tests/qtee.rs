//! Rejected calls and ambiguous transport completion are different.
use hw::{Bound, Kind, NopHal, hal::block_on, time::ms};
use scm::{
    Error, Fault, Invalid, Mode, Reply, Wait,
    qtee::{BUSY, Service},
    service,
};
use scm_model::Model;
#[test]
fn only_the_documented_application_status_retries() {
    for code in [(-315i64).cast_unsigned(), 0xffff_fec5] {
        let reply = Reply([code, 1, 2]);
        assert!(Service::Application.rejected_busy(reply));
        assert!(!Service::Object.rejected_busy(reply));
    }
    for code in [0, 1, 2, 315, 0x1234_ffff_fec5, u64::MAX] {
        assert!(!Service::Application.rejected_busy(Reply([code, 0, 0])));
    }
}
#[test]
fn transport_timeout_never_replays() {
    let mut m = Model::default();
    m.replies.push_back(Err(Kind::Timeout));
    let r = service::feature(1);
    let call = Service::Object.call(&mut m, &NopHal, r, BUSY);
    hw::testing::assert_send(&call);
    assert_eq!(
        block_on(call, || unreachable!()),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    assert_eq!(m.calls, [r.with_mode(Mode::Once)]);
}
#[test]
fn a_zero_budget_allows_exactly_one_attempt() {
    let mut m = Model::default();
    m.status(0xffff_fec5);
    let r = service::feature(1);
    let run = |m: &mut Model, b| {
        block_on(
            Service::Application.call(m, &NopHal, r, b),
            || unreachable!(),
        )
    };
    assert_eq!(
        run(&mut m, Bound::new(ms(30), ms(0))),
        Err(Error::Invalid(Invalid::Timing))
    );
    assert_eq!(m.calls.len(), 0);
    assert!(matches!(
        run(&mut m, Bound::new(ms(0), ms(0))),
        Err(Error::Timeout {
            waiting_for: Wait::Busy,
            ..
        })
    ));
    assert_eq!(m.calls.len(), 1);
}
