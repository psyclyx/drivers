//! Production QRTR, GLINK, SMEM and IPCC transports and removal at every MMIO access.
use hw::{Bound, time::us};
use qcom_ipa::modem::{HOST, MODEM, Reply, Request, ServerStep, State};
use qcom_ipa_model::modem::{Peer, connect, loaded, registration};
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qmi::{
    Message,
    ipa::{self as wire, Init, Ready, init},
};
const B: Bound = Bound::new(us(2000), us(10));
#[test]
fn qrtr_client_handshake() {
    let total = sweep(&async |s, plan| {
        let mut peer = Peer {
            ready: Some(Ready {
                pending: Some(true),
                ..Ready::OK
            }),
            ..Peer::default()
        };
        fixture::exercise(
            s,
            plan,
            MODEM,
            move |bytes| Some(peer.answer(bytes).unwrap()),
            async |port| {
                let mut link = connect(fixture::PEER.node);
                let init = Init {
                    platform: Some(3),
                    skip: Some(false),
                    ..Init::default()
                };
                let reply = link
                    .call(port, s, B, Request::Initialize(&init), |_| {})
                    .await
                    .map_err(kind)?;
                assert!(matches!(
                    reply,
                    Reply::Initialized(Ready {
                        pending: Some(true),
                        ..
                    })
                ));
                assert_eq!(link.state(), State::Starting);
                Ok(())
            },
        )
        .await
    });
    println!("IPA QRTR client {total}");
    assert!(total > 50);
}
#[test]
fn qrtr_server_registration_load_and_indication() {
    let total = sweep(&async |s, plan| {
        fixture::server(s, plan, HOST, async |socket| {
            let mut link = connect(fixture::PEER.node);
            let mut peer = ipc_model::Boot::new(Peer::default(), socket.generation().unwrap());
            link.call(
                &mut peer,
                s,
                B,
                Request::Initialize(&Init::default()),
                |_| {},
            )
            .await
            .map_err(kind)?;
            fixture::post(s, &registration(1));
            link.wait(s, B, |link| {
                if let ServerStep::Sent(header) = link.server(socket, s)? {
                    if !plan.is_gone() {
                        let bytes = fixture::latest(s);
                        let msg = Message::parse(&bytes).unwrap();
                        assert_eq!(msg.header, header);
                        assert!(msg.status().unwrap().is_ok());
                        if header.id == wire::COMPLETE {
                            assert!(init::completion(msg).unwrap().is_ok());
                        }
                    }
                    if header.id == wire::REGISTER {
                        fixture::post(s, &loaded(2, true));
                    }
                }
                Ok(())
            })
            .await
            .map_err(kind)?;
            assert_eq!(link.state(), State::Ready);
            Ok(())
        })
        .await
    });
    println!("IPA QRTR server {total}");
    assert!(total > 50);
}
#[test]
fn modem_departure_with_forced_clear_pending_retires_both_endpoints() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Peer);
}
#[test]
fn glink_reboot_with_identical_router_addresses() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Transport);
}
fn run_recovery(mode: qcom_qrtr_model::fixture::Restart) {
    use fixture::Phase;
    use ipc::qmi::{Interrupted, Step};
    use qcom_ipa::{
        Error,
        modem::{Buffers, Link},
    };
    use qmi::ipa::control::Clear;
    let n = sweep(&async |s, plan| {
        let buffers = Buffers {
            tx: [0; 256],
            rx: [0; 256],
            inbox: [0; 96],
            outbox: [0; 128],
        };
        let mut link = Link::new(fixture::PEER.node, buffers).map_err(kind)?;
        let mut old = None;
        fixture::restart(
            s,
            plan,
            MODEM,
            mode,
            |fresh| {
                let mut peer = Peer::default();
                move |raw| {
                    let reply = peer.answer(raw).unwrap();
                    if !fresh && Message::parse(raw).unwrap().header.id == wire::CLEAR {
                        Vec::new()
                    } else {
                        vec![reply]
                    }
                }
            },
            async |phase, p| {
                if phase.interrupted() {
                    assert!(matches!(
                        link.finish(p, s, B, |_| {}).await,
                        Err(Error::Gone)
                    ));
                    assert_eq!(link.state(), State::Failed);
                    assert_eq!(
                        link.interruption().unwrap().client,
                        old.map(Interrupted::Waiting)
                    );
                    assert_eq!(link.subscription(), None);
                    assert_eq!(link.remote(), None);
                    return Ok(());
                }
                let fresh = phase == Phase::After;
                if fresh {
                    link.reset(s, fixture::PEER.node, true).map_err(kind)?;
                    assert!(link.loaded());
                    assert_eq!(link.interruption(), None);
                }
                let init = Init {
                    platform: Some(3),
                    skip: Some(true),
                    ..Init::default()
                };
                link.call(p, s, B, Request::Initialize(&init), |_| {})
                    .await
                    .map_err(kind)?;
                assert_eq!(
                    link.state(),
                    if fresh { State::Ready } else { State::Offering }
                );
                let mut socket =
                    ipc_model::Boot::new(ipc_model::Socket::new(4, 128), p.generation().unwrap());
                socket.port.post(fixture::PEER, &registration(8))?;
                for _ in 0..4 {
                    link.server(&mut socket, s).map_err(kind)?;
                }
                assert_eq!(link.state(), State::Ready);
                assert_eq!(socket.port.outgoing.len(), 2);
                let req = Request::Clear(Clear::Enable {
                    id: 3,
                    sources: 2,
                    throttle: None,
                });
                if fresh {
                    link.call(p, s, B, req, |_| {}).await.map_err(kind)?;
                    link.call(p, s, B, Request::Clear(Clear::Release(3)), |_| {})
                        .await
                        .map_err(kind)?;
                } else {
                    old = Some(link.begin(s, req).map_err(kind)?);
                    if link.client(p, s, |_| {}).map_err(kind)? != Step::Sent {
                        return Err(hw::Kind::Device);
                    }
                }
                Ok(())
            },
        )
        .await
    });
    println!("{mode:?} IPA QRTR restart {n}");
    assert!(n > 68);
}
