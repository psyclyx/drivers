//! Cold WLFW boot on a live QRTR service. Drop and replace the remote
//! without resetting GLINK. The same QRTR address can refer to different
//! firmware after rediscovery.
mod common;
use common::{CONFIG, Work, config};
use hw::Kind;
use ipc::Datagram;
use qcom_icnss::{Boot, Error, State, WLFW};
use qcom_icnss_model::{Model, ModelConfig, Platform, WLAN};
use qcom_qrtr_model::fixture::{PEER, Phase, Restart, Socket, kind, restart, sweep};
use qmi::{
    Transactions,
    wlfw::{Mode, Reply, Response, id, status},
};
use qrtr::Server;

fn serve(fresh: bool) -> impl FnMut(&[u8]) -> Vec<Vec<u8>> + Send + 'static {
    let mut firmware = Model::new(ModelConfig {
        chains: Some(if fresh { 1 } else { 2 }),
        ..ModelConfig::default()
    });
    if fresh {
        // Deliver a delayed, now-incorrect reply to the old startup
        // before the live firmware returns its registration state.
        let stale = Transactions::new().request(id::IND_REGISTER);
        let mut payload = [0; 64];
        let n = Response::ok(Reply::Registered(Some(status::FW_READY)))
            .write(&mut payload, stale.transaction)
            .unwrap();
        firmware.post(WLAN.address, &payload[..n]);
    }
    firmware.responder(WLAN.address)
}

fn exercise(mode: Restart) {
    let n = sweep(&async |s, plan| {
        let mut platform = Platform::default();
        let mut work = Work::new();
        let mut c = work.controller(&config());
        let result = restart(s, plan, WLFW, mode, serve, async |phase, p| {
            let mut port = Socket(p);
            if phase == Phase::Removed {
                assert_eq!(c.pump(&mut port, s), Err(Error::Gone));
                assert_eq!(c.state(), State::Removed);
                assert_eq!(c.assignments(), 2);
                assert_eq!(c.wake_count(), 1);
                assert_ne!(platform.held, []);
                c.after_reset(s, &mut async |r, on| platform.change(r, on))
                    .await
                    .map_err(kind)?;
                assert_eq!(c.assignments(), 0);
                assert_eq!(platform.held, []);
                assert!(c.identity().is_none());
                assert_eq!(c.wake_count(), 0);
                return Ok(());
            }
            let mut action = async |r, on| platform.change(r, on);
            let server = Server {
                service: WLFW,
                address: PEER,
            };
            c.start(&mut port, s, server, &mut action)
                .await
                .map_err(kind)?;
            assert_eq!(
                c.wait_ready(&mut port, s, &mut action)
                    .await
                    .map_err(kind)?,
                Boot::Ready
            );
            assert_eq!(
                c.identity().unwrap().chains,
                Some(if phase == Phase::After { 1 } else { 2 })
            );
            c.enable(&mut port, s, &mut action, &CONFIG, Mode::Mission)
                .await
                .map_err(kind)?;
            assert_eq!(c.state(), State::Running);
            c.logging(&mut port, s, true).await.map_err(kind)?;
            c.suspend(&mut port, s).await.map_err(kind)?;
            c.resume(&mut port, s).await.map_err(kind)?;
            c.wake(&mut port, s, true).await.map_err(kind)?;
            if phase == Phase::After {
                c.stop(&mut port, s, &mut action).await.map_err(kind)?;
                c.after_reset(s, &mut action).await.map_err(kind)?;
            }
            Ok(())
        })
        .await;
        if result == Err(Kind::Gone) {
            c.after_reset(s, &mut async |r, on| platform.change(r, on))
                .await
                .map_err(kind)?;
        }
        assert_eq!(platform.held, []);
        assert_eq!(c.state(), State::Stopped);
        result
    });
    println!("{mode:?} {n} accesses");
    assert!(n > 90);
}
#[test]
fn service_restart() {
    exercise(Restart::Service);
}
#[test]
fn router_restart() {
    exercise(Restart::Peer);
}

#[test]
fn glink_restart_without_departure_or_address_change() {
    let n = sweep(&async |s, plan| {
        let mut platform = Platform::default();
        let mut work = Work::new();
        let mut c = work.controller(&config());
        let mut action = async |r, on| platform.change(r, on);
        let result = qcom_qrtr_model::fixture::reboot(s, plan, WLFW, serve, async |fresh, p| {
            let mut port = Socket(p);
            if fresh {
                // QRTR has rediscovered exactly the same address. No
                // DEL_SERVER or fatal indication reached this client.
                assert_eq!(c.generation(), Some(1));
                assert_eq!(port.generation(), Some(2));
                assert_eq!(c.wake(&mut port, s, true).await, Err(Error::Gone));
                assert_eq!(c.state(), State::Removed);
                assert_eq!(c.wake_count(), 1);
                assert_eq!(c.assignments(), 2);
                assert!(c.powered());
                c.after_reset(s, &mut action).await.map_err(kind)?;
                assert_eq!(c.generation(), None);
            }
            let server = Server {
                service: WLFW,
                address: PEER,
            };
            c.start(&mut port, s, server, &mut action)
                .await
                .map_err(kind)?;
            assert_eq!(c.generation(), port.generation());
            assert_eq!(
                c.wait_ready(&mut port, s, &mut action)
                    .await
                    .map_err(kind)?,
                Boot::Ready
            );
            assert_eq!(
                c.identity().unwrap().chains,
                Some(if fresh { 1 } else { 2 })
            );
            c.enable(&mut port, s, &mut action, &CONFIG, Mode::Mission)
                .await
                .map_err(kind)?;
            c.wake(&mut port, s, true).await.map_err(kind)?;
            if fresh {
                c.stop(&mut port, s, &mut action).await.map_err(kind)?;
            }
            Ok(())
        })
        .await;
        c.after_reset(s, &mut action).await.map_err(kind)?;
        assert_eq!(platform.held, []);
        assert_eq!(c.state(), State::Stopped);
        result
    });
    println!("GLINK reboot {n} accesses");
    assert!(n > 80);
}
