//! PIL interconnect ownership and recovery across group lifetimes.
use hw::{
    DmaBuffer, Kind, NopHal,
    time::{ms, us},
};
use interconnect::Bandwidth;
use interconnect_model::Sink;
use mdt::Segment;
use qcom_pas::{
    Buffers, Config, Controller, Ports, Power as _, Signals, Stop, Vote, power::Reservation,
};
use qcom_pas_model::{Firmware, Model, Power};
use scm::service::Pas;
use sim::{DMA_BASE, FlatRegs, Sim};
const BOTH: [Vote; 2] = [Vote::Proxy, Vote::Secure];
fn reservation() -> Reservation {
    Reservation::new(&BOTH, Reservation::LINUX).unwrap()
}
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
#[test]
fn one_path_is_held_to_the_last_selected_release() {
    let h = world();
    let mut power = Power::default();
    let mut path = Sink::default();
    let mut r = reservation();
    assert!(Reservation::new(&[], Reservation::LINUX).is_err());
    assert!(Reservation::new(&[Vote::Proxy; 2], Reservation::LINUX).is_err());
    assert!(Reservation::new(&BOTH, Bandwidth::ZERO).is_err());
    for group in [Vote::Proxy, Vote::Active, Vote::Secure] {
        h.run(r.port(&mut power, &mut path, &mut ()).vote(&h, group, true))
            .unwrap();
        assert_eq!(r.held(group), group != Vote::Active);
        assert_eq!(r.granted(), Some(true));
    }
    h.run(
        r.port(&mut power, &mut path, &mut ())
            .vote(&h, Vote::Proxy, false),
    )
    .unwrap();
    assert_eq!(path.accepted, [Reservation::LINUX]);
    assert!(!r.held(Vote::Proxy));
    h.run(
        r.port(&mut power, &mut path, &mut ())
            .vote(&h, Vote::Secure, false),
    )
    .unwrap();
    assert_eq!(path.accepted, [Reservation::LINUX, Bandwidth::ZERO]);
    assert_eq!(r.granted(), Some(false));
    assert_eq!(power.active, [false, true, false]);
    h.run(
        r.port(&mut power, &mut path, &mut ())
            .vote(&h, Vote::Active, false),
    )
    .unwrap();
    assert_eq!(power.active, [false; 3]);
}
#[test]
fn failed_acquisition_does_not_issue_any_supply_or_clock_request() {
    let h = world();
    for failure in [None, Some(Kind::Gone), Some(Kind::Timeout)] {
        let mut power = Power::default();
        let mut path = Sink {
            reject: failure,
            delay: ms(1),
            ..Sink::default()
        };
        let mut r = reservation();
        let timeout = if failure.is_some() { ms(5) } else { us(1) };
        let result = h.run_within(
            timeout,
            r.port(&mut power, &mut path, &mut ())
                .vote(&h, Vote::Secure, true),
        );
        assert_eq!(result, failure.map(Err));
        assert_eq!(r.granted(), None);
        assert!(r.held(Vote::Secure));
        h.run(
            r.port(&mut power, &mut path, &mut ())
                .vote(&h, Vote::Secure, false),
        )
        .unwrap();
        assert_eq!(power.trace.len(), 0);
        assert_eq!(path.accepted, [Bandwidth::ZERO]);
        assert_eq!(r.granted(), Some(false));
    }
}
#[test]
fn cancelled_power_vote_and_path_release_advance_once() {
    let h = world();
    let mut power = Power {
        latency: ms(1),
        ..Power::default()
    };
    let mut path = Sink::default();
    let mut r = reservation();
    assert_eq!(
        h.run_within(
            us(1),
            r.port(&mut power, &mut path, &mut ())
                .vote(&h, Vote::Proxy, true)
        ),
        None
    );
    assert!(r.held(Vote::Proxy));
    assert_eq!(r.granted(), Some(true));
    assert!(power.active[0]);
    path.delay = ms(1);
    assert_eq!(
        h.run_within(
            us(1500),
            r.port(&mut power, &mut path, &mut ())
                .vote(&h, Vote::Proxy, false)
        ),
        None
    );
    assert_eq!(r.granted(), None);
    assert!(r.held(Vote::Proxy));
    assert!(!power.active[0]);
    h.run(
        r.port(&mut power, &mut path, &mut ())
            .vote(&h, Vote::Proxy, false),
    )
    .unwrap();
    assert_eq!(power.trace, [(Vote::Proxy, true), (Vote::Proxy, false)]);
    assert_eq!(path.accepted, [Reservation::LINUX, Bandwidth::ZERO]);
}
#[test]
fn failed_inner_release_keeps_bandwidth_until_the_retry() {
    let h = world();
    let mut power = Power {
        fault: Some((Vote::Proxy, false)),
        ..Power::default()
    };
    let mut path = Sink::default();
    let mut r = reservation();
    h.run(
        r.port(&mut power, &mut path, &mut ())
            .vote(&h, Vote::Proxy, true),
    )
    .unwrap();
    assert_eq!(
        h.run(
            r.port(&mut power, &mut path, &mut ())
                .vote(&h, Vote::Proxy, false)
        ),
        Err(Kind::Device)
    );
    assert_eq!(r.granted(), Some(true));
    assert!(r.held(Vote::Proxy));
    assert_eq!(path.accepted, [Reservation::LINUX]);
    h.run(
        r.port(&mut power, &mut path, &mut ())
            .vote(&h, Vote::Proxy, false),
    )
    .unwrap();
    assert_eq!(r.granted(), Some(false));
    assert_eq!(path.accepted, [Reservation::LINUX, Bandwidth::ZERO]);
}
#[test]
fn path_is_active_for_loading_and_authenticated_shutdown() {
    let h = world();
    let fw = Firmware::new(0, true, b"load", 32);
    let image = h.alloc(4096, 4096);
    let mut scratch = [Segment::EMPTY];
    let plan = fw.plan(image.bus_addr().0, &mut scratch);
    let cfg = Config::firmware(Pas(77));
    let mut controller = Controller::new(
        Buffers {
            image,
            metadata: h.alloc(4096, 4096),
            assignment: None,
            extra: &mut [],
        },
        cfg,
    )
    .unwrap();
    let mut secure = Model::new(&h, cfg.pas, plan);
    let mut power = Power::default();
    let mut path = Sink::default();
    let mut r = reservation();
    for boot in [true, false] {
        let mut bus = ();
        let mut ports = Ports {
            power: &mut r.port(&mut power, &mut path, &mut bus),
            secure: &mut secure,
            sideband: &mut Signals::default(),
        };
        if boot {
            h.run(controller.boot(&mut ports, &h, plan)).unwrap();
        } else {
            h.run(controller.shutdown(&mut ports, &h, Stop::Immediate))
                .unwrap();
        }
        assert_eq!(r.granted(), Some(false));
    }
    assert_eq!(power.active, [false; 3]);
    assert_eq!(
        path.accepted,
        [
            Reservation::LINUX,
            Bandwidth::ZERO,
            Reservation::LINUX,
            Bandwidth::ZERO
        ]
    );
}
#[test]
fn firmware_path_through_qcom_icc_and_rpm_clocks() {
    use qcom_icc::{
        Config as Policy, Controller as Icc, Path,
        holi::{MASTER_AMPSS_M0, SLAVE_EBI},
    };
    use qcom_rpmcc::{Config as ClockPolicy, Controller as Clocks};
    let h = Sim::new(qcom_icc_model::Model::default(), DMA_BASE);
    let memory = Sim::new(qcom_icc_model::Model::default(), DMA_BASE);
    let mut bus = rpm_model::Model::default();
    let mut cc = Clocks::new(ClockPolicy::LINUX);
    let mut icc = Icc::<_, _, 1>::new(memory.mmio(), h.mmio(), Policy::HOLI).unwrap();
    let mut power = Power::default();
    let mut r = reservation();
    let route = Path::new(MASTER_AMPSS_M0, SLAVE_EBI).unwrap();
    h.run_within(ms(1000), async {
        cc.start(&mut bus, &h).await.unwrap();
        icc.start(&mut bus, &mut cc, &h).await.unwrap();
        icc.sync(&mut bus, &mut cc, &h).await.unwrap();
        cc.sync(&mut bus, &h).await.unwrap();
        for on in [true, false] {
            let mut port = icc.port(&mut cc, 0, route, true).unwrap();
            r.port(&mut power, &mut port, &mut bus)
                .vote(&h, Vote::Secure, on)
                .await
                .unwrap();
            assert_eq!(
                icc.clients()[0].map(|v| v.bandwidth),
                on.then_some(Reservation::LINUX)
            );
        }
        icc.stop(&mut bus, &mut cc, &h).await.unwrap();
        cc.stop(&mut bus, &h).await.unwrap();
    })
    .unwrap();
    assert_eq!(r.granted(), Some(false));
}
#[test]
fn binding_is_send() {
    let mut path = Sink::default();
    let mut power = Power::default();
    let mut r = reservation();
    let mut bus = ();
    let mut port = r.port(&mut power, &mut path, &mut bus);
    let f = port.vote(&NopHal, Vote::Secure, true);
    hw::testing::assert_send(&f);
    println!("interconnect vote {}", size_of_val(&f));
}
