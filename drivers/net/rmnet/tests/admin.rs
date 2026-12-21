//! QMI clients, restart and concurrent notifications.
mod common;
use common::{Banks, EP, KEY, MUX, client, config, grant, world};
use hw::{NopHal, time::ms};
use ipc_model::Queue;
use qmi::{
    Message, Status, dfc, dpm,
    packed::{Array, Sequence},
    wda,
};
use rmnet::{
    Client, Completion, Control, Controller, Error, Fault, Format, Invalid, Request, Service,
    State, Step, Wait,
};
use rmnet_model::{Fault as Inject, Grant, Model};

#[test]
fn open_negotiate_and_sleep_sequence() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = Controller::new(banks.tables(), config(Control::Qmi)).unwrap();
    let mut ports = client(Service::Ports);
    let mut dpm_port = Model::service(Service::Ports);
    let hardware = [dpm::Hardware {
        endpoint: EP,
        rx: 8,
        tx: 16,
    }];
    let spec = dpm::Ports {
        hardware: Some(Array::new(&hardware)),
        ..dpm::Ports::default()
    };
    let open = Request::Ports(dpm::Request::Open(spec));
    let mut admin = client(Service::Admin);
    let mut peer = Model::service(Service::Admin);
    assert_ne!(Service::Ports.address(3), Service::Admin.address(3));
    assert!(Service::Flow.address(u32::MAX).is_none());
    assert_eq!(
        s.run(ports.execute(&mut dpm_port, &s, &mut c, open)),
        Ok(Completion::Ports(true))
    );
    assert!(dpm_port.opened);
    let set = Request::Admin(wda::Request::Set(peer.current.format, Some(EP)));
    let Completion::Admin(wda::Reply::Format(current)) =
        s.run(admin.execute(&mut peer, &s, &mut c, set)).unwrap()
    else {
        panic!()
    };
    assert_eq!(peer.bound, Some(EP));
    let link = Format::negotiated(current, 4).unwrap();
    assert_eq!(link, peer.config().format);
    c.start(&s, link).unwrap();
    c.bind(MUX, 1400, None).unwrap();
    let power = Request::Admin(wda::Request::Power(EP, Some(wda::ALL)));
    let result = s.run(admin.execute(&mut peer, &s, &mut c, power)).unwrap();
    assert_eq!(
        result,
        Completion::Admin(wda::Reply::Power(Some(wda::FLOW | wda::MARKERS)))
    );
    for on in [true, false] {
        let req = Request::Admin(wda::Request::Enable(on));
        assert_eq!(
            s.run(admin.execute(&mut peer, &s, &mut c, req)),
            Ok(Completion::Power(on))
        );
        assert_eq!(peer.sleeping, on);
        assert_eq!(c.state() == State::Sleeping, on);
    }
    c.stop(&s).unwrap();
    let close = Request::Ports(dpm::Request::Close);
    assert_eq!(
        s.run(ports.execute(&mut dpm_port, &s, &mut c, close)),
        Ok(Completion::Ports(false))
    );
    assert!(!dpm_port.opened);
    assert_eq!(ports.service(), Service::Ports);
}
#[test]
fn flow_registration_query_and_link() {
    let s = world();
    let mut b = Banks::default();
    let mut c = b.bearer(&s, config(Control::Qmi));
    let mut df = client(Service::Flow);
    let mut modem = Model::service(Service::Flow);
    let sub = dfc::Registration {
        flow: Some(true),
        link: Some(true),
    };
    for (op, expect) in [
        (dfc::Request::Bind(Some(EP)), Completion::Bound),
        (dfc::Request::Register(sub), Completion::Registered),
    ] {
        let req = Request::Flow(op);
        assert_eq!(s.run(df.execute(&mut modem, &s, &mut c, req)), Ok(expect));
    }
    assert_eq!(modem.bound, Some(EP));
    assert_eq!(modem.registration, sub);
    modem.grants.push(Grant {
        key: KEY,
        subscription: 2,
        sequence: 6,
        value: grant(921),
    });
    let query = Request::Flow(dfc::Request::Query(None));
    assert_eq!(
        s.run(df.execute(&mut modem, &s, &mut c, query)),
        Ok(Completion::Queried(1))
    );
    assert_eq!(c.credit(KEY).unwrap().remaining, 921);
    for up in [false, true] {
        let entries = [dfc::Family {
            bearer: dfc::Bearer {
                subscription: 2,
                mux: MUX,
                id: KEY.bearer,
            },
            family: 4,
        }];
        let status = dfc::Link {
            up,
            bearers: Some(Array::new(&entries)),
        };
        modem.indicate(dfc::Indication::Link(status), 1).unwrap();
        assert_eq!(df.step(&mut modem, &s, &mut c), Ok(Step::Flow));
        assert_eq!(c.credit(KEY).unwrap().link, up);
    }
    assert_eq!(c.credit(KEY).unwrap().remaining, 1);
}
#[test]
fn indication_during_request_retains_transaction() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = banks.bearer(&s, config(Control::Qmi));
    let mut client = client(Service::Flow);
    let mut peer = Model::service(Service::Flow);
    let query = Request::Flow(dfc::Request::Query(None));
    let rows = [dfc::Grant {
        bearer: dfc::Bearer {
            subscription: 2,
            mux: MUX,
            id: KEY.bearer,
        },
        bytes: 0,
        sequence: 9,
        qos: Sequence::new(&[]),
    }];
    let f = dfc::Flow {
        grants: Some(Sequence::new(&rows)),
        ack: Some(true),
        ancillary: None,
    };
    peer.indicate(dfc::Indication::Flow(f), 1).unwrap();
    assert_eq!(
        s.run(client.execute(&mut peer, &s, &mut c, query)),
        Err(Invalid::Pending.into())
    );
    assert_eq!(client.pending().unwrap().id, dfc::QUERY);
    assert_eq!(c.credit(KEY).unwrap().remaining, 0);
    assert_eq!(peer.history.len(), 1);
    c.feedback().unwrap().unwrap().sent(s.now());
    assert_eq!(
        s.run(client.finish(&mut peer, &s, &mut c)),
        Ok(Completion::Queried(0))
    );
    assert!(client.pending().is_none());
    assert_eq!(peer.history.len(), 1);
}
#[test]
fn transaction_cancellation_before_and_after_publication() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = Controller::new(banks.tables(), config(Control::Legacy)).unwrap();
    let mut client = client(Service::Admin);
    let mut q = Queue::new(0, 256);
    let req = Request::Admin(wda::Request::Get(None));
    let first = client.begin(&s, &c, req).unwrap();
    assert_eq!(client.step(&mut q, &s, &mut c), Ok(Step::Idle));
    client.cancel(&s).unwrap();
    q.depth = 1;
    {
        let mut f = core::pin::pin!(client.execute(&mut q, &s, &mut c, req));
        let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
        assert!(f.as_mut().poll(&mut cx).is_pending());
    }
    let pending = client.pending().unwrap();
    assert_ne!(first.transaction, pending.transaction);
    assert!(client.cancel(&s).is_err());
    let bytes = q.outgoing.front().unwrap();
    let msg = Message::parse(bytes).unwrap();
    assert_eq!(msg.header, pending);
    let current = Model::default().current;
    let mut out = [0; 128];
    let n = wda::Reply::Format(current)
        .write(&mut out, pending, Status::OK)
        .unwrap();
    q.incoming.push_back(out[..n].to_vec());
    assert_eq!(
        s.run(client.finish(&mut q, &s, &mut c)),
        Ok(Completion::Admin(wda::Reply::Format(current)))
    );
    assert_eq!(q.outgoing.len(), 1);
}
#[test]
fn malformed_stale_timeout_and_rejection() {
    let s = world();
    let mut banks = Banks::default();
    let mut c = Controller::new(banks.tables(), config(Control::Legacy)).unwrap();
    let mut client = client(Service::Admin);
    let mut peer = Model::service(Service::Admin);
    let req = Request::Admin(wda::Request::Get(None));
    peer.inject(Inject::Reject(91));
    assert_eq!(
        s.run(client.execute(&mut peer, &s, &mut c, req)),
        Err(Fault::Status(Status::failure(91)).into())
    );
    assert!(client.pending().is_none());
    peer.inject(Inject::Stale);
    peer.busy = 2;
    let outcome = s.run(client.execute(&mut peer, &s, &mut c, req)).unwrap();
    assert_eq!(outcome, Completion::Admin(wda::Reply::Format(peer.current)));
    peer.inject(Inject::Short);
    assert!(matches!(
        s.run(client.execute(&mut peer, &s, &mut c, req)),
        Err(Error::Device(Fault::Frame(_)))
    ));
    assert!(client.pending().is_some());
    client.reset(&s);
    peer.inject(Inject::Missing);
    let fail = s
        .run_within(ms(8), client.execute(&mut peer, &s, &mut c, req))
        .unwrap();
    assert!(matches!(
        fail,
        Err(Error::Timeout {
            waiting_for: Wait::Exchange,
            ..
        })
    ));
    let sent = client.pending().unwrap();
    let reply = wda::Reply::Format(peer.current);
    let mut out = vec![0; 256];
    let n = reply.write(&mut out, sent, Status::OK).unwrap();
    out.truncate(n);
    peer.queue.push_back(out);
    assert_eq!(
        s.run(client.finish(&mut peer, &s, &mut c)),
        Ok(Completion::Admin(reply))
    );
}
#[test]
fn client_storage_and_unrelated_indications() {
    let s = world();
    let mut b = Banks::default();
    let mut c = Controller::new(b.tables(), config(Control::Legacy)).unwrap();
    let mut admin = client(Service::Admin);
    let mut peer = Model::service(Service::Admin);
    let event = wda::Loopback {
        enabled: false,
        replication: None,
    };
    let mut raw = vec![0; 64];
    let n = event.indicate(&mut raw, 15).unwrap();
    raw.truncate(n);
    peer.queue.push_back(raw);
    assert_eq!(admin.step(&mut peer, &s, &mut c), Ok(Step::Loopback(event)));
    assert!(
        admin
            .begin(&s, &c, Request::Ports(dpm::Request::Close))
            .is_err()
    );
    assert!(matches!(
        Client::new(Service::Flow, [0; 5], [0; 1024]),
        Err(Error::Invalid(Invalid::Storage))
    ));
    let mut tiny = Client::new(Service::Admin, [0; 7], [0; 128]).unwrap();
    let req = Request::Admin(wda::Request::Get(Some(EP)));
    assert_eq!(tiny.begin(&s, &c, req), Err(Invalid::Storage.into()));
    assert!(tiny.pending().is_none());
}
#[test]
fn send_and_future_sizes() {
    let h = NopHal::new();
    let mut banks = Banks::default();
    let mut c = Controller::new(banks.tables(), config(Control::Legacy)).unwrap();
    let mut service = client(Service::Admin);
    let mut endpoint = Queue::new(1, 512);
    let req = Request::Admin(wda::Request::Get(None));
    {
        let future = service.execute(&mut endpoint, &h, &mut c, req);
        hw::testing::assert_send(&future);
        println!("WDA execute {}", size_of_val(&future));
    }
    {
        let future = service.finish(&mut endpoint, &h, &mut c);
        hw::testing::assert_send(&future);
        println!("WDA finish {}", size_of_val(&future));
    }
}
