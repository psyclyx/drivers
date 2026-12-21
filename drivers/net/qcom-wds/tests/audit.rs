//! Direct packet fault injection and QRTR/GLINK/SMEM/IPCC sweeps.
mod common;
use common::{CFG, DataClient, MAP, TIMEOUTS, ignore, pair, world};
use hw::{Kind, time::ms};
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qcom_wds::{Availability, Controller, Data, Flow, Quality, State};
use qcom_wds_model::{Modem, Peer, Qos, Systems};
use qmi::{dsd, qos, radio::Empty, wds};

fn direct(index: Option<u64>) -> (u64, Result<(), Kind>) {
    let s = world();
    let (mut c, mut port) = pair();
    port.vanish_at = index;
    port.busy = 1;
    let result = s
        .run_within(ms(50), async {
            c.configure(&mut port, &s, &mut ignore)
                .await
                .map_err(kind)?;
            c.activate(&mut port, &s, wds::StartSettings::default(), &mut ignore)
                .await
                .map_err(kind)?;
            c.refresh(&mut port, &s, &mut ignore).await.map_err(kind)?;
            c.deactivate(&mut port, &s, None, &mut ignore)
                .await
                .map_err(kind)?;
            c.stop(&s).map_err(kind)
        })
        .unwrap();
    if result.is_err() {
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.device().handle(), None);
        assert_eq!(c.device().network(), None);
    }
    (port.accesses, result)
}
#[test]
fn packet_access_removal() {
    let (count, ok) = direct(None);
    ok.unwrap();
    assert_eq!(count, 14);
    for index in 1..=count {
        assert_eq!(direct(Some(index)), (index, Err(Kind::Gone)));
    }
}
#[test]
fn wds_over_qrtr() {
    let total = sweep(&async |s, plan| {
        let mut peer = Peer::new(Modem::default(), 1024);
        fixture::exercise(
            s,
            plan,
            DataClient::address(1, 0).unwrap(),
            move |raw| {
                peer.process(raw).unwrap();
                peer.incoming.pop_front()
            },
            async |port| {
                let mut c =
                    Controller::new(Data::new(CFG).map_err(kind)?, [0; 96], [0; 160], TIMEOUTS)
                        .map_err(kind)?;
                c.configure(port, s, &mut ignore).await.map_err(kind)?;
                c.activate(port, s, wds::StartSettings::default(), &mut ignore)
                    .await
                    .map_err(kind)?;
                let net = c
                    .refresh(port, s, &mut ignore)
                    .await
                    .map_err(kind)?
                    .unwrap();
                assert_eq!(net.mtu(), Some(1500));
                c.deactivate(port, s, None, &mut ignore)
                    .await
                    .map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("WDS QRTR {total}");
    assert!(total > 60);
}
#[test]
fn qos_over_qrtr() {
    type Client<'a> = Controller<Quality<'a>, [u8; 64], [u8; 64]>;
    let total = sweep(&async |s, plan| {
        let mut peer = Peer::new(
            Qos {
                supported: true,
                flows: vec![(4, 1)],
                ..Default::default()
            },
            64,
        );
        fixture::exercise(
            s,
            plan,
            Client::address(1, 0).unwrap(),
            move |raw| {
                peer.process(raw).unwrap();
                peer.incoming.pop_front()
            },
            async |port| {
                let mut slots = [Flow::new(4)];
                let d = Quality::new(MAP, None, &mut slots).map_err(kind)?;
                let mut c = Client::new(d, [0; 64], [0; 64], TIMEOUTS).map_err(kind)?;
                let input = qos::Mux {
                    endpoint: Some(MAP.endpoint),
                    mux: Some(MAP.mux),
                    direction: None,
                };
                c.execute(port, s, qos::BindMux, input, &mut ignore)
                    .await
                    .map_err(kind)?;
                c.execute(port, s, qos::GetFlow, qos::Flow { id: 4 }, &mut ignore)
                    .await
                    .map_err(kind)?;
                assert!(c.device().flow(4).unwrap().active());
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("QoS QRTR {total}");
    assert!(total > 40);
}
#[test]
fn dsd_over_qrtr() {
    type Client<'a> = Controller<Availability<'a>, [u8; 64], [u8; 64]>;
    let total = sweep(&async |s, plan| {
        let mut peer = Peer::new(Systems::default(), 64);
        fixture::exercise(
            s,
            plan,
            Client::address(1, 0).unwrap(),
            move |raw| {
                peer.process(raw).unwrap();
                peer.incoming.pop_front()
            },
            async |port| {
                let mut c = Client::new(Availability::new(&mut []), [0; 64], [0; 64], TIMEOUTS)
                    .map_err(kind)?;
                c.execute(port, s, dsd::GetSystems, Empty, &mut ignore)
                    .await
                    .map_err(kind)?;
                assert_eq!(c.device().reported(), Some(0));
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("DSD QRTR {total}");
    assert!(total > 40);
}

#[test]
fn service_loss_reuses_endpoint_without_inheriting_packet_handle() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Service);
}
#[test]
fn glink_reboot_with_identical_router_addresses() {
    run_recovery(qcom_qrtr_model::fixture::Restart::Transport);
}
fn run_recovery(mode: qcom_qrtr_model::fixture::Restart) {
    use fixture::Phase;
    use ipc::qmi::radio::Interrupted;
    use qmi::radio::Method;
    let n = sweep(&async |s, plan| {
        let mut c = Controller::new(Data::new(CFG).map_err(kind)?, [0; 96], [0; 160], TIMEOUTS)
            .map_err(kind)?;
        let mut old = None;
        let mut stop = None;
        fixture::restart(
            s,
            plan,
            DataClient::address(1, 0).unwrap(),
            mode,
            |fresh| {
                let mut peer = Peer::new(Modem::default(), 1024);
                peer.service.mtu = Some(if fresh { 1280 } else { 1500 });
                move |raw| {
                    let request = qmi::Message::parse(raw).unwrap().header;
                    peer.process(raw).unwrap();
                    if !fresh && request.id == wds::Stop::ID {
                        return Vec::new();
                    }
                    peer.incoming.drain(..).collect()
                }
            },
            async |phase, p| {
                if phase.interrupted() {
                    assert!(matches!(
                        c.finish(p, s, wds::Stop, &mut ignore).await,
                        Err(qcom_wds::Error::Gone)
                    ));
                    assert_eq!(c.state(), State::Failed);
                    assert_eq!(c.device().network(), None);
                    assert_eq!(c.device().handle(), None);
                    assert_eq!(c.interruption().primary, stop.map(Interrupted::Waiting));
                    assert_eq!(c.device().config(), CFG);
                    return Ok(());
                }
                let fresh = phase == Phase::After;
                if fresh {
                    c.rebind(s).map_err(kind)?;
                    assert_eq!(c.interruption(), ipc::qmi::radio::Interruption::default());
                    assert_eq!(c.state(), State::Attached);
                    assert!(c.device().network().is_none());
                }
                c.configure(p, s, &mut ignore).await.map_err(kind)?;
                let handle = c
                    .activate(p, s, wds::StartSettings::default(), &mut ignore)
                    .await
                    .map_err(kind)?;
                let mtu = c
                    .refresh(p, s, &mut ignore)
                    .await
                    .map_err(kind)?
                    .unwrap()
                    .mtu();
                assert_eq!(mtu, Some(if fresh { 1280 } else { 1500 }));
                if fresh {
                    assert_eq!(old, Some(handle));
                    c.deactivate(p, s, None, &mut ignore).await.map_err(kind)?;
                    c.stop(s).map_err(kind)
                } else {
                    old = Some(handle);
                    stop = Some(
                        c.begin(
                            s,
                            wds::Stop,
                            wds::StopSettings {
                                handle,
                                disable_autoconnect: None,
                            },
                        )
                        .map_err(kind)?,
                    );
                    assert_eq!(
                        c.step(p, s, &mut ignore).map_err(kind)?,
                        qcom_wds::Step::Sent
                    );
                    Ok(())
                }
            },
        )
        .await
    });
    println!("{mode:?} WDS rediscovery {n}");
    assert!(n > 100);
}
