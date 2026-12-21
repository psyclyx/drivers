//! Replace GLINK in the middle of a mapped TX. The same QRTR
//! service address and CE descriptor pages survive the replacement.
use super::*;
use ipc::Datagram;
use probe::Removal;
use qcom_glink_model::{Model as Edge, ModelConfig as Link};
use qcom_icnss::WLFW;
use qcom_qrtr_model::fixture::{PEER, Socket, reboot};
use qrtr::Server;

#[test]
fn edge_lost_with_mapped_tx_in_flight() {
    let s = Sim::new(Model::new(ModelConfig::firmware()), BusAddr(0x2_4400_0000));
    let h = Sim::new(
        Edge::new(Link {
            echo: false,
            ..Link::default()
        }),
        sim::DMA_BASE,
    );
    let mut power = Platform::default();
    let mut tx = [0; MAX_MESSAGE];
    let mut rx = [0; MAX_MESSAGE];
    let mut service = service(&mut tx, &mut rx);
    let mut tables = Memory::new();
    let (buffers, plan) = layout(&s, ath10k::Profile::Ath10k);
    let mut lease = Lease::new(&tables.domain, &plan).unwrap();
    tables.install(&s, &mut lease);
    let mut client = Client::new(&s, buffers, &tables.domain, &lease, ath10k::Profile::Ath10k);
    let mut lost = None;
    let link = Removal::after(u64::MAX);
    h.run(reboot(
        &h,
        &link,
        WLFW,
        |_| Remote::default().responder(WLAN.address),
        async |fresh, p| {
            let mut port = Socket(p);
            if fresh {
                assert_eq!(service.generation(), Some(1));
                assert_eq!(port.generation(), Some(2));
                assert_eq!(
                    service.check_transport(&port, &h),
                    Err(qcom_icnss::Error::Gone)
                );
                assert_eq!(client.data.pending(), 1);
                assert!(service.powered());
                assert_eq!(service.assignments(), 2);
                // Isolation completes without asking an untrusted
                // replacement target to release the old descriptors.
                let (owner, tag) = lost.take().unwrap();
                client.reset(&s, owner, Some(tag));
                tables.revoke(&s, &mut lease);
                service
                    .after_reset(&h, &mut async |r, on| power.change(r, on))
                    .await
                    .unwrap();
                assert_eq!(power.held, []);
                tables.install(&s, &mut lease);
            }
            let server = Server {
                service: WLFW,
                address: PEER,
            };
            let mut action = async |r, on| power.change(r, on);
            service
                .start(&mut port, &h, server, &mut action)
                .await
                .unwrap();
            assert_eq!(
                service
                    .wait_ready(&mut port, &h, &mut action)
                    .await
                    .unwrap(),
                Boot::Ready
            );
            service
                .enable(
                    &mut port,
                    &h,
                    &mut action,
                    &target::configuration(),
                    Mode::Mission,
                )
                .await
                .unwrap();
            let owner = client.start(&s);
            client.traffic(&s, if fresh { 40 } else { 3 });
            if fresh {
                client.c.quiesce(&s).unwrap();
                service.stop(&mut port, &h, &mut action).await.unwrap();
                client.reset(&s, owner, None);
                tables.revoke(&s, &mut lease);
                service.after_reset(&h, &mut action).await.unwrap();
            } else {
                s.with_device(|m, _| m.inject(Fault::Pause));
                let tag = client.transmit(&s, 31);
                lost = Some((owner, tag));
            }
            Ok(())
        },
    ))
    .unwrap();
    assert!(lost.is_none());
    tables.stop();
    assert_eq!(power.held, []);
    assert!(link.accesses() > 0);
    let trace = s.records();
    assert_eq!(audit::fences(&trace, regs::CE).next(), None);
    assert_eq!(audit::sync(&trace, regs::CE).next(), None);
}
