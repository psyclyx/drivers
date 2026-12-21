//! Typed client lifetime, late replies, auxiliary exchanges and packet clearing.
use hw::{Bound, NopHal, time::ms};
use ipc::qmi::{Error, Fault, State, Step, radio::Client};
use ipc_model::radio::{Mode, Peer, Service};
use qmi::{
    Header, Message, ServiceError, ServiceResult, qos,
    radio::{Empty, Method, Notice, Reply, Transaction},
    wds,
};
use sim::{DMA_BASE, FlatRegs, Sim};
const BOUND: Bound = Bound::new(ms(5), ms(1));

struct Radio;
impl Service for Radio {
    fn respond(&mut self, m: Message<'_>, dst: &mut [u8]) -> ServiceResult<usize> {
        match m.header.id {
            wds::GetStatus::ID => {
                wds::GetStatus.request(m)?;
                wds::GetStatus.success(dst, m.header, wds::LinkStatus { state: 2 })
            }
            wds::Abort::ID => {
                wds::Abort.request(m)?;
                wds::Abort.success(dst, m.header, Empty)
            }
            _ => Err(ServiceError::Unexpected(m.header)),
        }
    }
}
type Link = Client<[u8; 32], [u8; 64]>;
fn pair() -> (Link, Peer<Radio>) {
    (
        Client::new(wds::SERVICE, [0; 32], [0; 64]).unwrap(),
        Peer::new(Radio, 64),
    )
}
fn unexpected(_: Message<'_>) -> ServiceResult<()> {
    panic!("undesired notice")
}

#[test]
fn notice_during_exchange() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut c, mut port) = pair();
    port.post(
        wds::SettingsChanged,
        wds::runtime::Changed { mask: Some(7) },
    )
    .unwrap();
    let mut changed = None;
    c.begin(&sim, wds::GetStatus, Empty).unwrap();
    let r = sim
        .run(c.finish(&mut port, &sim, BOUND, wds::GetStatus, &mut |m| {
            changed = wds::SettingsChanged.read(m)?.mask;
            Ok(())
        }))
        .unwrap();
    assert!(matches!(r, Reply::Success(wds::LinkStatus { state: 2 })));
    assert_eq!(changed, Some(7));
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("wait Exchange ready after"))
    );
    assert_eq!(c.pending(), None);
    let (tx, rx) = c.into_buffers();
    assert_eq!(tx, [0; 32]);
    assert_eq!(rx, [0; 64]);
}
#[test]
fn method_identity_guard() {
    let (mut c, mut port) = pair();
    assert!(c.begin(&NopHal, qos::GetNetwork, Empty).is_err());
    c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
    assert!(c.clear().is_err());
    assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Sent));
    assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Reply));
    assert!(c.complete(&NopHal, wds::GetRates).is_err());
    assert_eq!(c.state(), State::Replied);
    assert!(matches!(
        c.complete(&NopHal, wds::GetStatus),
        Ok(Reply::Success(_))
    ));
    assert!(c.complete(&NopHal, wds::GetStatus).is_err());
}
#[test]
fn side_reply_may_follow_waiter() {
    let (mut c, mut port) = pair();
    let req = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
    c.step(&mut port, &NopHal, &mut unexpected).unwrap();
    let mut scratch = [1; 20];
    let abort = Transaction {
        id: req.transaction,
    };
    port.busy = 1;
    assert_eq!(
        c.try_side(&mut port, &NopHal, wds::Abort, abort, &mut scratch),
        Ok(None)
    );
    assert_eq!(scratch, [0; 20]);
    let header = c
        .try_side(&mut port, &NopHal, wds::Abort, abort, &mut scratch)
        .unwrap()
        .unwrap();
    assert_ne!(header.transaction, req.transaction);
    assert_eq!(c.side(), Some(header));
    assert_eq!(port.history, [req, header]);
    assert!(
        c.try_side(&mut port, &NopHal, wds::Abort, abort, &mut scratch)
            .is_err()
    );
    assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Reply));
    c.complete(&NopHal, wds::GetStatus).unwrap();
    assert!(c.begin(&NopHal, wds::GetStatus, Empty).is_err());
    assert_eq!(
        c.step(&mut port, &NopHal, &mut |m| {
            assert!(m.header.matches(header));
            assert!(matches!(wds::Abort.reply(m)?, Reply::Success(Empty)));
            Ok(())
        }),
        Ok(Step::Notice)
    );
    assert_eq!(c.side(), None);
    c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
}
#[test]
fn side_reply_can_precede_completion() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut c, mut port) = pair();
    let req = c.begin(&sim, wds::GetStatus, Empty).unwrap();
    c.step(&mut port, &sim, &mut unexpected).unwrap();
    let side = c
        .try_side(
            &mut port,
            &sim,
            wds::Abort,
            Transaction {
                id: req.transaction,
            },
            &mut [0; 20],
        )
        .unwrap()
        .unwrap();
    port.incoming.swap(0, 1);
    let mut seen = false;
    sim.run(c.finish(&mut port, &sim, BOUND, wds::GetStatus, &mut |m| {
        seen = m.header.matches(side);
        Ok(())
    }))
    .unwrap();
    assert!(seen);
    assert_eq!(c.side(), None);
}
#[test]
fn malformed_notice_does_not_consume_reply() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut c, mut port) = pair();
    let mut empty = vec![0; 7];
    Header::indication(wds::StatusChanged::ID)
        .write(&mut empty, 0)
        .unwrap();
    port.incoming.push_back(empty);
    let req = c.begin(&sim, wds::GetStatus, Empty).unwrap();
    let r = sim.run(c.finish(&mut port, &sim, BOUND, wds::GetStatus, &mut |m| {
        wds::StatusChanged.read(m).map(|_| ())
    }));
    assert!(matches!(r, Err(Error::Device(Fault::Decode(_)))));
    assert_eq!(c.pending(), Some(req));
    sim.run(c.finish(&mut port, &sim, BOUND, wds::GetStatus, &mut unexpected))
        .unwrap();
    assert_eq!(port.history, [req]);
}
#[test]
fn timeout_resume_and_failure_status() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut c, mut port) = pair();
    port.next = Mode::Stale;
    let req = c.begin(&sim, wds::GetStatus, Empty).unwrap();
    let mut stale = None;
    assert!(matches!(
        sim.run(c.finish(&mut port, &sim, BOUND, wds::GetStatus, &mut |m| {
            stale = Some(m.header);
            Ok(())
        })),
        Err(Error::Timeout { .. })
    ));
    assert!(!stale.unwrap().matches(req));
    assert_eq!(c.pending(), Some(req));
    let mut b = vec![0; 14];
    qmi::respond(&mut b, req, qmi::Status::failure(18)).unwrap();
    port.incoming.push_back(b);
    let r = sim
        .run(c.finish(&mut port, &sim, BOUND, wds::GetStatus, &mut unexpected))
        .unwrap();
    assert!(matches!(r,Reply::Rejected(f) if f.status.error==18));
    assert_eq!(port.history, [req]);
    c.clear().unwrap();
}
#[test]
fn failure_and_reset() {
    let (mut c, mut port) = pair();
    c.begin(
        &NopHal,
        wds::Start,
        wds::StartSettings {
            password: Some(b"sample"),
            ..Default::default()
        },
    )
    .unwrap();
    c.cancel_unsent(&NopHal).unwrap();
    assert_eq!(port.history.len(), 0);
    c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
    port.vanish_at = Some(1);
    assert_eq!(
        c.step(&mut port, &NopHal, &mut unexpected),
        Err(Error::Gone)
    );
    assert_eq!(c.state(), State::Failed);
    c.reset(&NopHal);
    assert_eq!(c.state(), State::Idle);
    assert_eq!(c.side(), None);
    assert_eq!(c.into_buffers(), ([0; 32], [0; 64]));
}
#[test]
fn send_finish() {
    let (mut c, mut port) = pair();
    let mut sink = unexpected;
    let f = c.finish(&mut port, &NopHal, BOUND, wds::GetStatus, &mut sink);
    hw::testing::assert_send(&f);
    println!("typed finish {}", size_of_val(&f));
}

#[test]
fn raw_completion_returns_one_matching_response() {
    let (mut c, mut port) = pair();
    let req = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
    port.next = Mode::Reject(53);
    assert!(c.complete_message(&NopHal).is_err());
    assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Sent));
    assert!(c.complete_message(&NopHal).is_err());
    assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Reply));
    let msg = c.complete_message(&NopHal).unwrap();
    assert!(msg.header.matches(req));
    assert_eq!(msg.status().unwrap(), qmi::Status::failure(53));
    assert!(c.complete_message(&NopHal).is_err());
    c.clear().unwrap();
    assert_eq!(c.state(), State::Idle);
}

#[test]
fn disconnect_retains_only_outstanding_headers_until_reset() {
    interrupted_requests(false);
}

#[test]
fn a_new_boot_retires_cached_results_and_inflight_side_commands() {
    interrupted_requests(true);
}

fn interrupted_requests(reboot: bool) {
    use ipc::qmi::radio::{Interrupted, Interruption};
    for stage in 0..=3 {
        let (mut c, mut port) = pair();
        let req = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
        if stage > 0 {
            assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Sent));
        }
        let side = c
            .try_side(
                &mut port,
                &NopHal,
                wds::Abort,
                Transaction {
                    id: req.transaction,
                },
                &mut [0; 24],
            )
            .unwrap()
            .unwrap();
        if stage > 1 {
            assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Reply));
        }
        if stage == 3 {
            c.complete(&NopHal, wds::GetStatus).unwrap();
        }
        if reboot {
            c.verify_transport(None, &NopHal).unwrap();
            assert_eq!(c.verify_transport(Some(1), &NopHal), Err(Error::Gone));
            assert!(c.verify_transport(Some(1), &NopHal).is_err());
        } else {
            c.disconnect(&NopHal);
        }
        c.disconnect(&NopHal);
        let primary = match stage {
            0 => Some(Interrupted::Queued(req)),
            1 => Some(Interrupted::Waiting(req)),
            2 => Some(Interrupted::Replied(req)),
            _ => None,
        };
        assert_eq!(
            c.interruption(),
            Interruption {
                primary,
                side: Some(Interrupted::Waiting(side))
            }
        );
        assert_eq!(c.pending(), None);
        assert_eq!(c.side(), None);
        assert_eq!(c.state(), State::Failed);
        assert!(c.step(&mut port, &NopHal, &mut unexpected).is_err());
        assert!(c.begin(&NopHal, wds::GetStatus, Empty).is_err());
        assert_eq!(c.interruption().primary, primary);
        assert!(c.complete(&NopHal, wds::GetStatus).is_err());
        c.reset(&NopHal);
        assert_eq!(c.interruption(), Interruption::default());
        let new = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
        assert_ne!(new.transaction, req.transaction);
        assert_ne!(new.transaction, side.transaction);
    }
}
#[test]
fn transport_failure_classifies_publication_without_replaying() {
    use ipc::qmi::radio::Interrupted;
    for stage in 0..4 {
        let (mut c, mut port) = pair();
        let req = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
        if stage == 1 {
            port.busy = 1;
        }
        if stage > 1 {
            c.step(&mut port, &NopHal, &mut unexpected).unwrap();
        }
        port.vanish_at = Some(if stage == 0 { 1 } else { 2 });
        if stage == 3 {
            let mut scratch = [5; 24];
            assert_eq!(
                c.try_side(
                    &mut port,
                    &NopHal,
                    wds::Abort,
                    Transaction {
                        id: req.transaction
                    },
                    &mut scratch
                ),
                Err(Error::Gone)
            );
            assert_eq!(scratch, [0; 24]);
            let side = c.interruption().side.unwrap();
            assert!(matches!(side, Interrupted::Sending(_)));
            assert_eq!(side.request().id, wds::Abort::ID);
            assert_ne!(side.request().transaction, req.transaction);
        } else {
            assert_eq!(
                c.step(&mut port, &NopHal, &mut unexpected),
                Err(Error::Gone)
            );
            assert_eq!(c.interruption().side, None);
        }
        c.disconnect(&NopHal);
        let saved = c.interruption().primary.unwrap();
        assert_eq!(
            saved,
            match stage {
                0 => Interrupted::Sending(req),
                1 => Interrupted::Queued(req),
                _ => Interrupted::Waiting(req),
            }
        );
        assert_eq!(saved.request(), req);
        assert_eq!(saved.may_have_run(), stage != 1);
        assert_eq!(port.history.len(), usize::from(stage > 1));
        assert_eq!(c.into_buffers(), ([0; 32], [0; 64]));
    }
}

#[test]
fn replacement_during_side_command_cannot_cancel_a_new_session() {
    use ipc::qmi::Interrupted;
    let (mut c, mut old) = pair();
    let req = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
    assert_eq!(c.step(&mut old, &NopHal, &mut unexpected), Ok(Step::Sent));
    let mut fresh = ipc_model::Boot::new(Peer::new(Radio, 64), 0);
    let mut scratch = [0xcd; 20];
    assert_eq!(
        c.try_side(
            &mut fresh,
            &NopHal,
            wds::Abort,
            Transaction {
                id: req.transaction
            },
            &mut scratch
        ),
        Err(Error::Gone)
    );
    assert_eq!(scratch, [0; 20]);
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.interruption().primary, Some(Interrupted::Waiting(req)));
    assert_eq!(c.interruption().side, None);
    c.reset(&NopHal);
    assert_eq!(c.step(&mut fresh, &NopHal, &mut unexpected), Ok(Step::Idle));
    let next = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
    assert_ne!(next, req);
    assert_eq!(c.step(&mut fresh, &NopHal, &mut unexpected), Ok(Step::Sent));
}

#[test]
fn a_busy_side_channel_still_detects_replacement_and_scrubs_scratch() {
    use ipc::qmi::radio::{Interrupted, Interruption};
    for (replied, busy) in [(false, true), (true, true), (true, false)] {
        let (mut c, mut port) = pair();
        let req = c.begin(&NopHal, wds::GetStatus, Empty).unwrap();
        assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Sent));
        let abort = Transaction {
            id: req.transaction,
        };
        let mut scratch = [0; 20];
        let side = busy.then(|| {
            c.try_side(&mut port, &NopHal, wds::Abort, abort, &mut scratch)
                .unwrap()
                .unwrap()
        });
        let primary = if replied {
            assert_eq!(c.step(&mut port, &NopHal, &mut unexpected), Ok(Step::Reply));
            Interrupted::Replied(req)
        } else {
            Interrupted::Waiting(req)
        };
        scratch.fill(0xcd);
        let mut fresh = ipc_model::Boot::new(Peer::new(Radio, 64), 1);
        assert_eq!(
            c.try_side(&mut fresh, &NopHal, wds::Abort, abort, &mut scratch),
            Err(Error::Gone)
        );
        assert_eq!(scratch, [0; 20]);
        assert_eq!(
            c.interruption(),
            Interruption {
                primary: Some(primary),
                side: side.map(Interrupted::Waiting)
            }
        );
        assert_eq!(
            (c.state(), c.pending(), c.side()),
            (State::Failed, None, None)
        );
        assert_eq!(c.into_buffers(), ([0; 32], [0; 64]));
    }
}
