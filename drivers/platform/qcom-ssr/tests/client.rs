//! Monitor state transitions, indication ordering and cancellation.
use hw::{Bound, Kind, NopHal, time::ms};
use ipc::Packet;
use qcom_ssr::{
    CleanupClient, Driven, Error, Event, Exchange, Fault, Outcome, Progress, Protocol, Request,
    Stage, Sysmon, Timeouts, Wait, wire,
};
use qcom_ssr_model::{Command, Model, Ready, Service};
use qmi::{Header, Status, ssctl};
use sim::{DMA_BASE, FlatRegs, Sim};
const FAST: Bound = Bound::new(ms(5), ms(1));
const BOUNDS: Timeouts = Timeouts {
    monitor: FAST,
    shutdown: FAST,
    legacy: FAST,
    cleanup: FAST,
};
fn setup(protocol: Protocol) -> (Sim<FlatRegs>, Sysmon, Model) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let service = if protocol == Protocol::Legacy {
        Service::Legacy
    } else {
        Service::Ssctl
    };
    (
        s,
        Sysmon::new(protocol, BOUNDS).unwrap(),
        Model::new(service),
    )
}
const EVENT: Event<'static> = Event {
    name: b"test",
    stage: Stage::BeforeShutdown,
    driven: Some(Driven::Forced),
};
#[test]
fn monitor_transports() {
    for protocol in [Protocol::Legacy, Protocol::Ssctl] {
        let (s, mut c, mut p) = setup(protocol);
        s.run_within(ms(30), async {
            for req in [Request::Event(EVENT), Request::Shutdown] {
                assert_eq!(c.execute(&mut p, &s, req).await, Ok(Outcome::Ack));
            }
        })
        .unwrap();
        assert_eq!(
            p.requests,
            [
                Command::Event(
                    b"test".to_vec(),
                    Stage::BeforeShutdown,
                    if protocol == Protocol::Legacy {
                        None
                    } else {
                        EVENT.driven
                    }
                ),
                Command::Shutdown
            ]
        );
        assert_eq!(c.state(), Exchange::Idle);
        assert!(c.step(&mut p, &s).is_err());
    }
}
#[test]
fn optional_failure_reasons() {
    let (s, mut c, mut p) = setup(Protocol::Ssctl);
    for reason in [
        None,
        Some(vec![]),
        Some(b"\0bad\x80".to_vec()),
        Some(vec![0xff; 90]),
    ] {
        p.reason = reason;
        let Outcome::Failure(value) = s
            .run(c.execute(&mut p, &s, Request::FailureReason))
            .unwrap()
        else {
            panic!()
        };
        assert_eq!(
            value.as_ref().map(qcom_ssr::Reason::bytes),
            p.reason.as_deref()
        );
    }
}
#[test]
fn both_indication_orders_and_missing_reply() {
    for ready in [Ready::Early, Ready::Late] {
        for silent in [true, false] {
            let (s, mut c, mut p) = setup(Protocol::Confirmed);
            p.ready = ready;
            p.silent = silent;
            let result = s
                .run_within(ms(20), c.execute(&mut p, &s, Request::Shutdown))
                .unwrap();
            assert_eq!(result, Ok(Outcome::Ack));
            assert_eq!(c.state(), Exchange::Idle);
            assert_eq!(p.queue.len(), 0);
        }
    }
}
#[test]
fn stale_indication_and_late_irq() {
    let (s, mut c, mut p) = setup(Protocol::Confirmed);
    p.blocked = true;
    p.indicate();
    c.begin(&s, Request::Shutdown).unwrap();
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Stale));
    assert!(!c.acknowledge());
    p.blocked = false;
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Sent));
    assert!(matches!(
        s.run(c.finish(&mut p, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Shutdown,
            ..
        })
    ));
    assert_eq!(c.state(), Exchange::Ack);
    assert!(c.acknowledge());
    assert!(!c.acknowledge());
    assert_eq!(s.run(c.finish(&mut p, &s)), Ok(Outcome::Ack));
    assert!(!c.acknowledge());
    assert_eq!(p.requests, [Command::Shutdown]);
}
#[test]
fn negative_reply_overrides_irq() {
    let (s, mut c, mut p) = setup(Protocol::Confirmed);
    p.status = Status::failure(37);
    c.begin(&s, Request::Shutdown).unwrap();
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Sent));
    assert!(c.acknowledge());
    assert_eq!(
        c.step(&mut p, &s),
        Err(Error::Device(Fault::Status(p.status)))
    );
    assert_eq!(c.state(), Exchange::Idle);
}
#[test]
fn acknowledgment_decides_after_a_rejection() {
    // Rejected, and the acknowledgment comes before or after that.
    for early in [true, false] {
        let (s, mut c, mut p) = setup(Protocol::Acknowledged);
        p.status = Status::failure(37);
        c.begin(&s, Request::Shutdown).unwrap();
        assert_eq!(c.step(&mut p, &s), Ok(Progress::Sent));
        if early {
            assert!(c.acknowledge());
        } else {
            assert_eq!(c.step(&mut p, &s), Ok(Progress::WaitAck));
            assert!(c.acknowledge());
        }
        assert_eq!(c.step(&mut p, &s), Ok(Progress::Complete(Outcome::Ack)));
        assert_eq!(c.state(), Exchange::Idle);
    }
    // Rejected and nothing else.
    let (s, mut c, mut p) = setup(Protocol::Acknowledged);
    p.status = Status::failure(37);
    let r = s
        .run_within(ms(30), c.execute(&mut p, &s, Request::Shutdown))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Shutdown,
            ..
        })
    ));
    // Everything but a shutdown still reports a rejection.
    let (s, mut c, mut p) = setup(Protocol::Acknowledged);
    p.status = Status::failure(37);
    let r = s.run(c.execute(&mut p, &s, Request::Counted(EVENT, 3)));
    assert_eq!(r, Err(Error::Device(Fault::Status(p.status))));
    assert_eq!(
        p.requests,
        [Command::Counted(
            b"test".to_vec(),
            Stage::BeforeShutdown,
            Some(Driven::Forced),
            3
        )]
    );
    assert_eq!(c.state(), Exchange::Idle);
}
#[test]
fn sm8850_waits_five_seconds_for_a_reply() {
    let (s, _, mut p) = setup(Protocol::Ssctl);
    p.silent = true;
    let mut c = Sysmon::new(Protocol::Ssctl, Timeouts::SM8850).unwrap();
    let r = s.run(c.execute(&mut p, &s, Request::Counted(EVENT, 1)));
    let Err(Error::Timeout { timeout, .. }) = r else {
        panic!("{r:?}")
    };
    assert_eq!(timeout.after, ms(5000));
}
#[test]
fn deadline_after_publication() {
    let (s, mut c, mut p) = setup(Protocol::Confirmed);
    p.silent = true;
    c.begin(&s, Request::Shutdown).unwrap();
    assert!(c.response_expired(&s).is_err());
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Sent));
    assert_eq!(c.response_expired(&s), Ok(Progress::WaitAck));
    let mut bytes = [0; ssctl::MAX_RESPONSE];
    let n = ssctl::Response {
        status: Status::OK,
        reason: None,
    }
    .write(&mut bytes, Header::request(1, ssctl::SHUTDOWN))
    .unwrap();
    p.queue.push_back(bytes[..n].to_vec());
    p.indicate();
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Stale));
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Complete(Outcome::Ack)));
}
#[test]
fn publication_drop_and_late_response() {
    let (s, mut c, mut p) = setup(Protocol::Ssctl);
    p.silent = true;
    assert!(
        s.run_within(ms(1), c.execute(&mut p, &s, Request::Event(EVENT)))
            .is_none()
    );
    assert_eq!(c.state(), Exchange::Waiting);
    assert!(c.begin(&s, Request::Shutdown).is_err());
    assert!(matches!(
        s.run(c.finish(&mut p, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Monitor,
            ..
        })
    ));
    for txn in [7, 1] {
        let mut bytes = [0; ssctl::MAX_RESPONSE];
        let n = ssctl::Response {
            status: Status::OK,
            reason: None,
        }
        .write(&mut bytes, Header::request(txn, ssctl::SUBSYS_EVENT))
        .unwrap();
        p.queue.push_back(bytes[..n].to_vec());
    }
    assert_eq!(s.run(c.finish(&mut p, &s)), Ok(Outcome::Ack));
    assert_eq!(p.requests.len(), 1);
}
#[test]
fn monitor_failure_and_recovery() {
    for protocol in [Protocol::Ssctl, Protocol::Legacy] {
        let (s, mut c, mut p) = setup(protocol);
        p.fault = Some(Kind::Gone);
        assert_eq!(
            s.run(c.execute(&mut p, &s, Request::Shutdown)),
            Err(Error::Gone)
        );
        assert_eq!(c.state(), Exchange::Failed);
        c.reset(&s);
        p.queue.push_back(vec![0; 8]);
        assert!(s.run(c.execute(&mut p, &s, Request::Shutdown)).is_err());
        assert_eq!(c.state(), Exchange::Failed);
        p.queue.clear();
        c.reset(&s);
        assert_eq!(
            s.run(c.execute(&mut p, &s, Request::Shutdown)),
            Ok(Outcome::Ack)
        );
    }
}
#[test]
fn cleanup_timeout_stale_and_removal() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = CleanupClient::new(FAST);
    let mut p = Model::new(Service::Cleanup);
    assert_eq!(c.begin(&h, b"edge"), Ok(1));
    p.blocked = true;
    assert!(matches!(
        h.run(c.finish(&mut p, &h)),
        Err(Error::Timeout {
            waiting_for: Wait::Cleanup,
            ..
        })
    ));
    assert_eq!(c.state(), Exchange::Queued);
    assert_eq!(p.requests.len(), 0);
    p.blocked = false;
    p.silent = true;
    assert!(h.run_within(ms(1), c.finish(&mut p, &h)).is_none());
    for seq in [0, 2, 1] {
        p.queue.push_back(wire::done(seq).to_vec());
    }
    h.run(c.finish(&mut p, &h)).unwrap();
    assert_eq!(p.requests, [Command::Cleanup(b"edge".to_vec(), 1)]);
    assert_eq!(c.begin(&h, b"edge"), Ok(2));
    p.fault = Some(Kind::Gone);
    assert_eq!(c.step(&mut p, &h), Err(Error::Gone));
    assert_eq!(c.state(), Exchange::Failed);
    c.reset(&h);
    assert_eq!(c.begin(&h, b"edge"), Ok(3));
}
#[test]
fn malformed_cleanup_and_undersized_storage() {
    let h = NopHal::new();
    let mut c = CleanupClient::new(FAST);
    let mut p = Model::new(Service::Cleanup);
    c.begin(&h, b"edge").unwrap();
    assert_eq!(c.step(&mut p, &h), Ok(Progress::Sent));
    assert_eq!(p.try_recv(&mut [0; 11]), Err(Kind::Invalid));
    p.queue[0][4] = 0;
    assert_eq!(c.step(&mut p, &h), Err(Error::Device(Fault::Frame)));
    assert_eq!(c.state(), Exchange::Failed);
}
#[test]
fn send_futures() {
    let h = NopHal::new();
    let mut monitor = Sysmon::new(Protocol::Confirmed, BOUNDS).unwrap();
    let mut endpoint = Model::new(Service::Ssctl);
    let mut cleanup = CleanupClient::new(FAST);
    let mut edge = Model::new(Service::Cleanup);
    {
        let f = monitor.execute(&mut endpoint, &h, Request::Shutdown);
        hw::testing::assert_send(&f);
        println!("monitor {}", size_of_val(&f));
    }
    {
        let f = monitor.finish(&mut endpoint, &h);
        hw::testing::assert_send(&f);
        println!("monitor_finish {}", size_of_val(&f));
    }
    {
        let f = cleanup.execute(&mut edge, &h, b"edge");
        hw::testing::assert_send(&f);
        println!("cleanup {}", size_of_val(&f));
    }
    {
        let f = cleanup.finish(&mut edge, &h);
        hw::testing::assert_send(&f);
        println!("cleanup_finish {}", size_of_val(&f));
    }
}

#[test]
fn replacement_endpoint_cannot_complete_shutdown_or_cleanup() {
    for protocol in [Protocol::Legacy, Protocol::Ssctl, Protocol::Confirmed] {
        let (s, mut c, peer) = setup(protocol);
        let mut p = ipc_model::Boot::new(peer, 8);
        c.begin(&s, Request::Shutdown).unwrap();
        assert_eq!(c.step(&mut p, &s), Ok(Progress::Sent));
        if protocol == Protocol::Confirmed {
            assert_eq!(c.step(&mut p, &s), Ok(Progress::WaitAck));
            assert!(c.acknowledge());
        }
        let mut next = ipc_model::Boot::new(setup(protocol).2, 9);
        assert_eq!(s.run(c.finish(&mut next, &s)), Err(Error::Gone));
        assert_eq!(c.state(), Exchange::Failed);
        assert_eq!(next.port.requests.len(), 0);
        c.reset(&s);
        assert_eq!(
            s.run(c.execute(&mut next, &s, Request::Event(EVENT))),
            Ok(Outcome::Ack)
        );
        assert_eq!(next.port.requests.len(), 1);
        c.begin(&s, Request::Shutdown).unwrap();
        assert_eq!(c.step(&mut p, &s), Err(Error::Gone));
        assert_eq!(p.port.requests, [Command::Shutdown]);
    }
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = CleanupClient::new(FAST);
    let mut p = ipc_model::Boot::new(Model::new(Service::Cleanup), 0);
    assert_eq!(c.begin(&s, b"peer"), Ok(1));
    assert_eq!(c.step(&mut p, &s), Ok(Progress::Sent));
    p.generation = None;
    assert_eq!(c.step(&mut p, &s), Err(Error::Gone));
    assert_eq!(c.state(), Exchange::Failed);
    assert_eq!(p.port.queue.len(), 1);
    p.port.queue.clear();
    c.reset(&s);
    s.run(c.execute(&mut p, &s, b"peer")).unwrap();
    assert_eq!(
        p.port.requests.last(),
        Some(&Command::Cleanup(b"peer".to_vec(), 2))
    );
}
