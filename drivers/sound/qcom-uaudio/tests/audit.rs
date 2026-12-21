//! Real QRTR service, GLINK, SMEM and IPCC with removal at every MMIO
//! boundary. Reuse all addresses, stream tokens and transaction IDs.
mod common;
use common::{Memory, Service, config, stop};
use hw::{Kind, wait::Paced};
use ipc::Datagram;
use probe::Removal;
use qcom_qrtr_model::fixture::{self as f, kind};
use qcom_uaudio::{Error, Outcome, SERVICE, Slot, State, Wait, wire};
use qcom_uaudio_model::{Host, PLAY};
use qrtr::Address;

async fn exchange(
    s: &f::Host,
    plan: &Removal,
    socket: &mut (impl Datagram<Address = Address> + ?Sized),
    c: &mut Service<'_>,
    host: &mut Host,
    enable: bool,
) -> Result<(), Kind> {
    let (id, req, expected) = if enable {
        (2, PLAY, Outcome::Enabled(PLAY.token))
    } else {
        (3, stop(PLAY), Outcome::Disabled(PLAY.token))
    };
    let mut raw = [0; wire::REQUEST];
    let used = req.encode(&mut raw, id).unwrap();
    f::post(s, &raw[..used]);
    let mut wait = Paced::start(s, Wait::Reply, config().timeouts.reply);
    loop {
        if let Some(outcome) = c.service(host, socket, s, &mut raw).await.map_err(kind)? {
            assert_eq!(outcome, expected);
            wait.ready(());
            break;
        }
        wait.not_yet_unread().await.map_err(|_| Kind::Timeout)?;
    }
    // The posted doorbell can disappear before a presence read.
    if !plan.is_gone() {
        let bytes = f::latest(s);
        let reply = qmi::Message::parse(&bytes).unwrap();
        assert!(reply.header.matches(qmi::Header::request(id, 1)));
        assert_eq!(reply.u32(0x10), Ok(0));
    }
    Ok(())
}

#[test]
fn audit_and_removal() {
    let n = f::sweep(&async |s, plan| {
        f::server(s, plan, SERVICE, async |socket| {
            let mut mem = Memory::default();
            let mut slots = [Slot::EMPTY];
            let mut c = mem.controller(&mut slots);
            let mut host = Host::default();
            c.rebind(f::PEER).unwrap();
            c.start(s).unwrap();
            for enable in [true, false] {
                exchange(s, plan, socket, &mut c, &mut host, enable).await?;
            }
            c.shutdown(&mut host, s).await.map_err(kind)
        })
        .await
    });
    println!("UAUDIO {n} accesses");
    assert!(n > 50);
}

#[test]
fn glink_reboot_with_live_dma_lease_requires_isolation_before_rebind() {
    let n = f::sweep(&async |s, plan| {
        let mut mem = Memory::default();
        let mut slots = [Slot::EMPTY];
        let mut c = mem.controller(&mut slots);
        let mut host = Host::default();
        f::server_restart(s, plan, SERVICE, async |fresh, socket| {
            if fresh {
                assert_eq!(
                    c.indicate(socket, s, PLAY.token.card, wire::Event::Disconnect)
                        .await,
                    Err(Error::Gone)
                );
                assert_eq!(c.state(), State::Failed);
                assert!(c.rebind(f::PEER).is_err());
                assert_eq!(c.leases(), 1);
                assert_eq!(host.log.len(), 1);
                // GLINK and the old DSP have stopped. The host may now
                // stop old streams and revoke DMA mappings.
                c.shutdown(&mut host, s).await.map_err(kind)?;
                assert_eq!(c.leases(), 0);
                assert_eq!(host.log.len(), 3);
            }
            c.rebind(f::PEER).unwrap();
            c.start(s).unwrap();
            exchange(s, plan, socket, &mut c, &mut host, true).await?;
            assert_eq!(c.leases(), 1);
            if fresh {
                exchange(s, plan, socket, &mut c, &mut host, false).await?;
                c.shutdown(&mut host, s).await.map_err(kind)?;
                assert_eq!(host.log.len(), 6);
            }
            Ok(())
        })
        .await
    });
    println!("UAUDIO reboot {n} accesses");
    assert!(n > 70);
}
