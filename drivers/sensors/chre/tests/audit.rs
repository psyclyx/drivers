//! Host messages through numbered AoC queues and a real mailbox adapter.
mod common;
use aoc_channel::{Endpoint, Lane, Service};
use aoc_channel_model::fixture::{exercise, kind, sweep};
use chre::{Message, wire::Nanoapp};
use chre_model::Model as Hub;
use common::{Memory, reject};

#[test]
fn audit_and_removal() {
    let n = sweep(&async |s, plan| {
        let mut peer = Hub::default();
        let mut memory = Memory::new();
        let mut ctrl = memory.attach();
        let endpoint = Endpoint {
            service: Service::Chre,
            lane: Lane::Wake,
        };
        exercise(s, plan, endpoint, &mut peer, async |port| {
            ctrl.start(s).map_err(kind)?;
            let info = ctrl
                .execute(port, s, Message::QueryHub, &mut reject)
                .await
                .map_err(kind)?;
            assert!(matches!(info,Message::Hub(h) if h.reliable));
            let request = Message::Nanoapp(Nanoapp {
                reliable: true,
                sequence: 9,
                ..Nanoapp::new(77, 2, 43, b"hello")
            });
            let result = ctrl
                .execute(port, s, request, &mut reject)
                .await
                .map_err(kind)?;
            assert!(matches!(result,Message::Delivery(status) if status.sequence==9));
            ctrl.stop(s).map_err(kind)
        })
        .await
    });
    println!("{n} accesses");
    assert!(n > 12);
}
#[test]
fn interrupting_a_fragment_during_watchdog_requires_a_fresh_loader() {
    use aoc_channel_model::fixture::restart;
    use chre::{
        Error, Invalid, Key,
        image::{Header, Image, Loader},
    };
    let n = sweep(&async |s, plan| {
        let endpoint = Endpoint {
            service: Service::Chre,
            lane: Lane::Wake,
        };
        let mut peers = [Hub::default(), Hub::default()];
        peers[0].silent = true;
        let mut memory = Memory::new();
        let mut c = memory.attach();
        let app = Image {
            header: Header {
                app: 41,
                version: 8,
                flags: 4,
                hardware: 17,
                target_api: 0x0107_0000,
            },
            bytes: &[5; 86],
        };
        let mut loader = Loader::new(app, 17, 32, false).unwrap();
        restart(s, plan, endpoint, &mut peers, async |fresh, p| {
            if !fresh {
                c.start(s).map_err(kind)?;
                match c.load(p, s, &mut loader, &mut reject).await {
                    Err(Error::Timeout { .. }) => (),
                    Err(e) => return Err(kind(e)),
                    Ok(()) => panic!(),
                }
                assert_eq!(c.pending(), Some(Key::Load(17, 1)));
                return Ok(());
            }
            assert!(matches!(c.advance(p, s, &mut reject), Err(Error::Gone)));
            assert_eq!(c.binding(), None);
            c.after_reset(s);
            c.start(s).map_err(kind)?;
            assert_eq!(
                c.load(p, s, &mut loader, &mut reject).await,
                Err(Error::Invalid(Invalid::Fragment))
            );
            let mut replacement = Loader::new(app, 19, 32, false).unwrap();
            c.load(p, s, &mut replacement, &mut reject)
                .await
                .map_err(kind)?;
            assert!(replacement.complete());
            c.stop(s).map_err(kind)
        })
        .await?;
        assert_eq!(peers[0].sent.len(), 1);
        assert_eq!(peers[1].sent.len(), 3);
        assert_eq!(peers[1].apps[&41].binary, app.bytes);
        Ok(())
    });
    println!("CHRE watchdog {n} accesses");
    assert!(n > 22);
}
