//! Service ownership across physical link and modem restarts.
mod common;
use common::{Banks, KEY, MARK, MUX, client, config, format, grant, world};
use hw::{Clock, Diag, Kind};
use ipc::qmi::Interrupted;
use qcom_qrtr_model::fixture::{self, Phase, Restart, kind};
use qmap::Mode;
use qmi::{dfc, dpm, wda};
use rmnet::{Completion, Control, Controller, Error, Invalid, Request, Service, State, Step};
use rmnet_model::{Grant, Model};

fn start(c: &mut Controller<'_>, s: &(impl Clock + Diag)) {
    c.stop(s).unwrap();
    c.start(s, format(Mode::V5)).unwrap();
    c.bind(MUX, 1500, Some(2)).unwrap();
    c.activate(KEY).unwrap();
    c.map(MARK, KEY.bearer).unwrap();
}
const QUERY: Request<'static> = Request::Flow(dfc::Request::Query(None));
fn grants(bytes: u32) -> Model {
    let mut modem = Model::service(Service::Flow);
    modem.grants.push(Grant {
        key: KEY,
        subscription: 2,
        sequence: 71,
        value: grant(bytes),
    });
    modem
}
#[test]
fn stale_grant_and_sleep_reply_cannot_change_recreated_mux() {
    let s = world();
    let mut b = Banks::default();
    let mut c = b.bearer(&s, config(Control::Qmi));
    for (service, request) in [
        (Service::Flow, QUERY),
        (Service::Admin, Request::Admin(wda::Request::Enable(true))),
    ] {
        let mut df = client(service);
        let mut p = if service == Service::Flow {
            grants(400)
        } else {
            Model::service(service)
        };
        let key = df.begin(&s, &c, request).unwrap();
        assert_eq!(df.step(&mut p, &s, &mut c), Ok(Step::Sent));
        assert_eq!(p.queue.len(), 1);
        start(&mut c, &s);
        let credit = c.credit(KEY);
        assert_eq!(df.step(&mut p, &s, &mut c), Err(Invalid::State.into()));
        assert_eq!(p.queue.len(), 1);
        assert_eq!(c.state(), State::Running);
        assert_eq!(c.credit(KEY), credit);
        assert_eq!(df.interruption(), Some(Interrupted::Waiting(key)));
        df.disconnect(&s);
        assert_eq!(df.interruption(), Some(Interrupted::Waiting(key)));
        df.reset(&s);
        assert_eq!(df.interruption(), None);
        let (tx, rx) = df.into_buffers();
        assert_eq!(tx, [0; 256]);
        assert_eq!(rx, [0; 1024]);
    }
}
#[test]
fn old_ports_and_queued_queries_are_revoked_on_endpoint_loss() {
    let s = world();
    let mut b = Banks::default();
    let mut c = b.bearer(&s, config(Control::Qmi));
    let mut df = client(Service::Flow);
    let mut admin = client(Service::Admin);
    let mut ports = client(Service::Ports);
    let mut port_peer = Model::service(Service::Ports);
    let mut admin_peer = Model::service(Service::Admin);
    assert_eq!(ports.step(&mut port_peer, &s, &mut c), Ok(Step::Idle));
    assert_eq!(admin.step(&mut admin_peer, &s, &mut c), Ok(Step::Idle));
    let key = df.begin(&s, &c, QUERY).unwrap();
    c.lost(&s);
    start(&mut c, &s);
    assert!(
        ports
            .begin(&s, &c, Request::Ports(dpm::Request::Close))
            .is_err()
    );
    assert!(
        admin
            .begin(&s, &c, Request::Admin(wda::Request::Get(None)))
            .is_err()
    );
    let mut active = grants(500);
    assert_eq!(df.step(&mut active, &s, &mut c), Err(Invalid::State.into()));
    assert_eq!(active.history.len(), 0);
    assert_eq!(df.interruption(), Some(Interrupted::Queued(key)));
    df.reset(&s);
    let request = df.begin(&s, &c, QUERY).unwrap();
    assert_ne!(request, key);
    assert_eq!(
        s.run(df.finish(&mut active, &s, &mut c)),
        Ok(Completion::Queried(1))
    );
    assert_eq!(c.credit(KEY).unwrap().remaining, 500);
}
#[test]
fn dfc_server_and_node_replacement_require_new_grant() {
    for mode in [Restart::Service, Restart::Peer, Restart::Transport] {
        let n = fixture::sweep(&async |s, plan| {
            let mut b = Banks::default();
            let mut c = b.bearer(s, config(Control::Qmi));
            let mut df = client(Service::Flow);
            let mut interrupted = None;
            fixture::restart(
                s,
                plan,
                Service::Flow.address(1).unwrap(),
                mode,
                |fresh| {
                    let mut peer = grants(if fresh { 2300 } else { 700 });
                    move |request| {
                        peer.process(request).unwrap();
                        if !fresh && peer.history.len() == 2 {
                            return Vec::new();
                        }
                        peer.queue.drain(..).collect()
                    }
                },
                async |phase, port| {
                    if phase.interrupted() {
                        assert_eq!(df.finish(port, s, &mut c).await, Err(Error::Gone));
                        c.lost(s);
                        assert_eq!(c.credit(KEY), None);
                        assert_eq!(df.interruption(), interrupted.map(Interrupted::Waiting));
                        return Ok(());
                    }
                    if phase == Phase::After {
                        df.reset(s);
                        start(&mut c, s);
                    }
                    let ready = df.execute(port, s, &mut c, QUERY).await.map_err(kind)?;
                    assert_eq!(ready, Completion::Queried(1));
                    let bytes = c.credit(KEY).unwrap().remaining;
                    if phase == Phase::After {
                        assert_eq!(bytes, 2300);
                        c.stop(s).map_err(kind)
                    } else {
                        assert_eq!(bytes, 700);
                        interrupted = Some(df.begin(s, &c, QUERY).map_err(kind)?);
                        if df.step(port, s, &mut c).map_err(kind)? != Step::Sent {
                            return Err(Kind::Device);
                        }
                        Ok(())
                    }
                },
            )
            .await
        });
        println!("DFC restart {mode:?} {n}");
        assert!(n > 69);
    }
}
