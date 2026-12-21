//! Bounded packet loss and full DMA/fence/removal audit on a QRTR edge.
mod common;
use common::{LIMITS, ignore, pair, session, subscription};
use hw::{Kind, time::ms};
use qcom_loc::{Controller, Event, State, Step};
use qcom_loc_model::Model;
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qmi::{
    loc::{self, fix},
    radio::{Empty, Notice},
};

fn direct(vanish_at: Option<u64>) -> (u64, Result<(), Kind>) {
    let (s, mut c, mut p) = pair();
    p.peer.vanish_at = vanish_at;
    p.peer.busy = 1;
    let result = s
        .run_within(ms(50), async {
            c.execute(&mut p, &s, loc::Register, subscription(), &mut ignore)
                .await
                .map_err(kind)?;
            c.execute(
                &mut p,
                &s,
                loc::SetMode,
                loc::Mode {
                    mode: 4,
                    interval: None,
                },
                &mut ignore,
            )
            .await
            .map_err(kind)?;
            c.execute(&mut p, &s, loc::Start, session(), &mut ignore)
                .await
                .map_err(kind)?;
            p.position(fix::Report::default()).unwrap();
            c.step(&mut p, &s, &mut ignore).map_err(kind)?;
            c.execute(
                &mut p,
                &s,
                loc::Stop,
                fix::Session { session: 19 },
                &mut ignore,
            )
            .await
            .map_err(kind)?;
            c.stop(&s).map_err(kind)
        })
        .unwrap();
    if result.is_err() {
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.device().session(), None);
        assert_eq!(c.device().mode(), None);
    }
    (p.peer.accesses, result)
}
#[test]
fn every_packet_access() {
    let (count, ok) = direct(None);
    ok.unwrap();
    assert_eq!(count, 12);
    for index in 1..=count {
        assert_eq!(direct(Some(index)), (index, Err(Kind::Gone)));
    }
}
#[test]
fn discovery_deferred_command_and_fix_over_glink() {
    let total = sweep(&async |s, plan| {
        let mut peer = Box::<Model>::default();
        fixture::exercise(
            s,
            plan,
            qcom_loc::address(3).unwrap(),
            move |raw| {
                peer.process(raw).unwrap();
                let answer = peer.peer.incoming.pop_front();
                // The single-intent edge receives deferred indications separately.
                peer.peer.incoming.clear();
                answer
            },
            async |port| {
                let mut c = Controller::new([0; 120], [0; 180], [0; 180], LIMITS).map_err(kind)?;
                c.execute(port, s, loc::Register, subscription(), &mut ignore)
                    .await
                    .map_err(kind)?;
                c.begin(s, loc::GetMode, Empty).map_err(kind)?;
                assert_eq!(
                    c.wait(port, s, LIMITS.exchange, &mut ignore)
                        .await
                        .map_err(kind)?,
                    Step::Sent
                );
                assert_eq!(
                    c.wait(port, s, LIMITS.exchange, &mut ignore)
                        .await
                        .map_err(kind)?,
                    Step::Accepted
                );
                let mut bytes = [0; 100];
                let len = loc::Done(loc::GetMode)
                    .write(
                        &mut bytes,
                        0,
                        loc::Value {
                            status: 0,
                            value: Some(4),
                        },
                    )
                    .unwrap();
                fixture::post(s, &bytes[..len]);
                let mode = c
                    .finish(port, s, loc::GetMode, &mut ignore)
                    .await
                    .map_err(kind)?;
                assert_eq!(mode.value, Some(4));
                c.execute(port, s, loc::Start, session(), &mut ignore)
                    .await
                    .map_err(kind)?;
                let len = loc::Position
                    .write(
                        &mut bytes,
                        4,
                        fix::Report {
                            session: 19,
                            utc: Some(333),
                            ..Default::default()
                        },
                    )
                    .unwrap();
                fixture::post(s, &bytes[..len]);
                let mut timestamp = None;
                c.wait(port, s, LIMITS.exchange, &mut |event| {
                    if let Event::Position(row) = event {
                        timestamp = row.utc;
                    }
                })
                .await
                .map_err(kind)?;
                assert_eq!(timestamp, Some(333));
                c.execute(
                    port,
                    s,
                    loc::Stop,
                    fix::Session { session: 19 },
                    &mut ignore,
                )
                .await
                .map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("LOC QRTR {total}");
}

#[test]
fn node_departure_revokes_sessions_and_pending_indications() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Peer, false);
}
#[test]
fn glink_reboot_with_identical_router_addresses() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Transport, false);
}
#[test]
fn glink_reboot_between_deferred_reply_and_local_completion() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Transport, true);
}
fn run_recovery(mode: qcom_qrtr_model::fixture::Restart, saved: bool) {
    use fixture::Phase;
    use ipc::qmi::radio::Interrupted;
    use qcom_loc::{Error, State};
    use qcom_loc_model::Order;
    let n = sweep(&async |s, plan| {
        let mut c = Controller::new([0; 120], [0; 180], [0; 180], LIMITS).map_err(kind)?;
        let mut first = None;
        fixture::restart(
            s,
            plan,
            qcom_loc::address(3).unwrap(),
            mode,
            |fresh| {
                let mut peer = Box::<Model>::default();
                if !fresh && !saved {
                    peer.order = Order::Drop;
                }
                move |raw| {
                    peer.process(raw).unwrap();
                    peer.peer.incoming.drain(..).collect()
                }
            },
            async |phase, p| {
                if phase.interrupted() {
                    assert!(matches!(
                        c.finish(p, s, loc::GetMode, &mut ignore).await,
                        Err(Error::Gone)
                    ));
                    assert_eq!(c.state(), State::Failed);
                    assert_eq!(c.pending(), None);
                    assert_eq!(c.interruption(), first.map(Interrupted::Replied));
                    assert_eq!(c.device().session(), None);
                    assert_eq!(c.device().mode(), None);
                    assert_eq!(c.device().events(), 0);
                    c.lost(s);
                    assert_eq!(c.interruption(), first.map(Interrupted::Replied));
                    return Ok(());
                }
                if phase == Phase::After {
                    c.rebind(s).map_err(kind)?;
                    assert!(c.interruption().is_none());
                    assert_eq!(c.device().events(), 0);
                }
                c.execute(p, s, loc::Register, subscription(), &mut ignore)
                    .await
                    .map_err(kind)?;
                assert_ne!(c.device().events(), 0);
                c.execute(p, s, loc::Start, session(), &mut ignore)
                    .await
                    .map_err(kind)?;
                assert!(c.device().session().is_some());
                let req = c.begin(s, loc::GetMode, Empty).map_err(kind)?;
                if phase == Phase::Before {
                    first = Some(req);
                    assert_eq!(
                        c.wait(p, s, LIMITS.exchange, &mut ignore)
                            .await
                            .map_err(kind)?,
                        Step::Sent
                    );
                    assert_eq!(
                        c.wait(p, s, LIMITS.exchange, &mut ignore)
                            .await
                            .map_err(kind)?,
                        Step::Accepted
                    );
                    if saved {
                        assert_eq!(
                            c.wait(p, s, LIMITS.exchange, &mut ignore)
                                .await
                                .map_err(kind)?,
                            Step::Reply
                        );
                    }
                    return Ok(());
                }
                assert_ne!(first, Some(req));
                let mode = c
                    .finish(p, s, loc::GetMode, &mut ignore)
                    .await
                    .map_err(kind)?
                    .value;
                assert!(mode.is_some());
                assert_eq!(c.device().mode(), mode);
                c.execute(p, s, loc::Stop, fix::Session { session: 19 }, &mut ignore)
                    .await
                    .map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("{mode:?} LOC rediscovery saved={saved} {n}");
    assert!(n > 80);
}
