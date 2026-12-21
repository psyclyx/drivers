//! Removal at every packet access and at every MMIO point of the real
//! QRTR, GLINK, SMEM and IPCC stack. The shared fixture audits fences and
//! synchronization over each successful trace.
mod common;
use common::{client, pair};
use hw::{Kind, time::ms};
use qcom_modem::{Command, Device, Endpoint, State, accepted, address};
use qcom_modem_model::{
    Calls, Cards, Configs, Contexts, Engine, Ims, Management, Messages, Model, Network, Phonebook,
    Presence, Registration,
};
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qmi::{
    dms::modem as dms,
    ims, imsa, imsdcm as dcm, imsp, nas, pbm, pdc,
    radio::{Bind, Empty, Notice, Octets},
    uim::{self, channel},
    voice, wms,
};

fn direct(index: Option<u64>) -> (u64, Result<(), Kind>) {
    let (s, mut c, mut p) = pair::<Cards>();
    p.peer.vanish_at = index;
    p.peer.busy = 1;
    p.state_mut().response = vec![1, 2, 3, 0x90, 0];
    let open = channel::Open {
        slot: 1,
        aid: Some(Octets(&[4, 5])),
        fci: None,
    };
    let result = s
        .run_within(ms(50), async {
            c.execute(&mut p, &s, uim::GetCards, Empty, &mut |_| {})
                .await
                .map_err(kind)?;
            let id = accepted(
                c.execute(&mut p, &s, uim::OpenChannel, open, &mut |_| {})
                    .await
                    .map_err(kind)?,
            )
            .map_err(kind)?
            .channel
            .unwrap();
            let link = qcom_modem::cards::Apdu {
                slot: 1,
                channel: Some(id),
                procedure: None,
            };
            c.begin_apdu(
                &s,
                link,
                iso7816::Command::parse(&[0, 1, 2, 3]).unwrap(),
                &mut [0; 4],
            )
            .map_err(kind)?;
            let response = c.finish_apdu(&mut p, &s, &mut |_| {}).await.map_err(kind)?;
            let qcom_modem::cards::Delivery::Direct { status, response } = response else {
                panic!()
            };
            assert!(status.is_ok() && response.status.success());
            assert_eq!(response.data, [1, 2, 3]);
            let close = channel::Change {
                slot: 1,
                aid: None,
                channel: Some(id),
                fci: None,
                terminate: None,
            };
            c.execute(&mut p, &s, uim::LogicalChannel, close, &mut |_| {})
                .await
                .map_err(kind)?;
            c.stop(&s).map_err(kind)
        })
        .unwrap();
    if result.is_err() {
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.device().selected(0), None);
        assert!(!c.device().opened(1, 1));
    }
    let (tx, rx) = c.into_buffers();
    assert_eq!(tx, [0; 512]);
    assert_eq!(rx, [0; 2048]);
    (p.peer.accesses, result)
}

#[test]
fn packet_removal_drops_channel_ownership_and_clears_buffers() {
    let (count, ok) = direct(None);
    ok.unwrap();
    assert_eq!(count, 10);
    for i in 1..=count {
        assert_eq!(direct(Some(i)), (i, Err(Kind::Gone)));
    }
}

fn service<S, M>(method: M, input: M::Input<'static>, check: impl Fn(&S::Client))
where
    S: Engine + Default + Send + 'static,
    S::Client: Default + Device,
    M: Command<S::Client>,
{
    let total = sweep(&async |s, plan| {
        let mut peer = Model::<S>::default();
        fixture::exercise(
            s,
            plan,
            address::<S::Client>(1, 0).unwrap(),
            move |raw| {
                peer.process(raw).unwrap();
                peer.peer.incoming.pop_front()
            },
            async |port| {
                let mut c = client(S::Client::default());
                let reply = c
                    .execute(port, s, method, input, &mut |_| {})
                    .await
                    .map_err(kind)?;
                accepted(reply).map_err(kind)?;
                check(c.device());
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("service {} QRTR {total}", S::Client::SERVICE);
    assert!(total > 40);
}
#[test]
fn radio_and_card_services_over_qrtr() {
    service::<Management, _>(dms::GetCapabilities, Empty, |d| {
        assert_eq!(d.supports(8), Some(true));
    });
    service::<Network, _>(nas::GetServing, Empty, |d| {
        assert!(!d.serving().unwrap().registered());
    });
    service::<Cards, _>(uim::GetCards, Empty, |d| {
        assert!(d.selected(0).unwrap().ready());
    });
    service::<Configs, _>(
        pdc::Register,
        pdc::Indications {
            reports: Some(true),
            refresh: Some(false),
        },
        |d| assert_eq!(d.subscriptions().reports, Some(true)),
    );
    service::<Phonebook, _>(pbm::Register, pbm::Registration { mask: 7 }, |d| {
        assert_eq!(d.subscriptions(), 7);
    });
}

#[test]
fn telephony_and_multimedia_services_over_qrtr() {
    service::<Calls, _>(voice::GetCalls, Empty, |d| assert!(d.synchronized()));
    service::<Messages, _>(
        wms::Configure,
        wms::Reports {
            enabled: Some(true),
            ..Default::default()
        },
        |d| assert_eq!(d.reports().enabled, Some(true)),
    );
    service::<Ims, _>(ims::BindSubscription, Bind { subscription: 1 }, |d| {
        assert_eq!(d.binding(), Some(1));
    });
    service::<Registration, _>(
        imsa::Register,
        imsa::Indications {
            registration: Some(true),
            services: Some(true),
        },
        |d| assert_eq!(d.subscriptions().services, Some(true)),
    );
    service::<Presence, _>(imsp::GetPresence, Empty, |d| assert_eq!(d.status(), None));
}
#[test]
fn ims_data_context_activation_indication_and_release_over_qrtr() {
    let total = sweep(&async |s, plan| {
        let mut peer = Model::<Contexts>::default();
        fixture::exercise(
            s,
            plan,
            address::<qcom_modem::Contexts>(1, 0).unwrap(),
            move |raw| {
                peer.process(raw).unwrap();
                let answer = peer.peer.incoming.pop_front();
                // Single-intent edge, deliver the deferred indication below.
                peer.peer.incoming.clear();
                answer
            },
            async |port| {
                let mut c = qcom_modem::Controller::new(
                    qcom_modem::Contexts::<2>::default(),
                    [0; 72],
                    [0; 96],
                    common::LIMITS,
                )
                .map_err(kind)?;
                let request = dcm::Request {
                    connection: dcm::Connection {
                        apn: Octets(b"sample"),
                        kind: 0,
                        radio: 1,
                        family: dcm::IPV6,
                        profile: 1,
                    },
                    sequence: Some(19),
                    subscription: Some(1),
                    slot: None,
                    instance: Some(1),
                };
                let reply = accepted(
                    c.execute(port, s, dcm::Activate, request, &mut |_| {})
                        .await
                        .map_err(kind)?,
                )
                .map_err(kind)?;
                let ready = dcm::Context {
                    id: reply.id.unwrap(),
                    sequence: reply.sequence,
                    instance: reply.instance,
                    address: None,
                };
                let mut bytes = [0; 64];
                let n = dcm::Activated.write(&mut bytes, 1, ready).unwrap();
                fixture::post(s, &bytes[..n]);
                c.drain(port, s, &mut |_| {}).await.map_err(kind)?;
                let key = c.device().active().next().unwrap().close();
                let reply = c
                    .execute(port, s, dcm::Deactivate, key, &mut |_| {})
                    .await
                    .map_err(kind)?;
                accepted(reply).map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    });
    println!("IMS DCM QRTR {total}");
    assert!(total > 60);
}
