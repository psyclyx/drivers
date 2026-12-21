//! Full packet path across numbered channels, AoC queues and mailbox.
mod common;
use aoc_channel::Endpoint;
use aoc_channel_model::fixture::{exercise, kind, sweep};
use common::Memory;
use google_usf::{Answer, Command, Config, Mode, Sampling, Sensor, kind::PRESSURE, uuid};
use google_usf_model::{Descriptor, Model as Hub};

#[test]
fn audit_and_removal() {
    let n = sweep(&async |s, plan| {
        let mut peer = Hub::default();
        peer.add(Descriptor::new(19, PRESSURE, c"Barometer"));
        let mut mem = Memory::new();
        let mut c = mem.attach(Config::LINUX);
        exercise(s, plan, Endpoint::USF, &mut peer, async |port| {
            c.start(s).map_err(kind)?;
            let mut notify = |_: google_usf::Notice<'_>| {};
            let Answer::Server(directory) = c
                .execute(port, s, Command::Lookup(uuid::SENSORS), &mut notify)
                .await
                .map_err(kind)?
            else {
                panic!()
            };
            let Answer::List(list) = c
                .execute(port, s, Command::List(directory), &mut notify)
                .await
                .map_err(kind)?
            else {
                panic!()
            };
            let sensor = Sensor {
                handle: list.get(0).map_err(kind)?,
                kind: PRESSURE,
            };
            let cmd = Command::Start(sensor, Sampling::new(Mode::Continuous, 42, 11_000_000));
            let Answer::Sampling(token) =
                c.execute(port, s, cmd, &mut notify).await.map_err(kind)?
            else {
                panic!()
            };
            c.execute(port, s, Command::Stop(token), &mut notify)
                .await
                .map_err(kind)?;
            c.stop(s).map_err(kind)?;
            Ok(())
        })
        .await
    });
    println!("{n} accesses");
    assert!(n > 16);
}
#[test]
fn watchdog_mid_fragment_retires_reporters_and_publication() {
    use aoc_channel_model::fixture::restart;
    use google_usf::{Error, Invalid, Lane, State, Step};
    let n = sweep(&async |s, plan| {
        let mut peers = [Hub::default(), Hub::default()];
        for peer in &mut peers {
            peer.add(Descriptor::new(19, PRESSURE, c"Pressure"));
        }
        let mut memory = Box::new(Memory::new());
        let mut c = memory.attach(Config::LINUX);
        let mut old = None;
        let mut partial = None;
        restart(s, plan, Endpoint::USF, &mut peers, async |fresh, p| {
            if fresh {
                assert!(matches!(c.advance(p, s, &mut |_| {}), Err(Error::Gone)));
                assert_eq!(c.state(), State::Failed);
                assert_eq!(c.subscriptions().count(), 0);
                assert_eq!(c.quarantined().collect::<Vec<_>>(), [old.unwrap()]);
                assert_eq!(c.publication(), partial);
                assert!(c.start(s).is_err());
                c.after_reset(s);
                assert_eq!(c.publication(), None);
                assert_eq!(c.quarantined().count(), 0);
            }
            c.start(s).map_err(kind)?;
            let Answer::Server(server) = c
                .execute(p, s, Command::Lookup(uuid::SENSORS), &mut |_| {})
                .await
                .map_err(kind)?
            else {
                panic!()
            };
            let Answer::List(list) = c
                .execute(p, s, Command::List(server), &mut |_| {})
                .await
                .map_err(kind)?
            else {
                panic!()
            };
            let sensor = Sensor {
                handle: list.get(0).map_err(kind)?,
                kind: PRESSURE,
            };
            let cmd = Command::Start(sensor, Sampling::new(Mode::Continuous, 4, 1_000_000));
            let Answer::Sampling(token) = c.execute(p, s, cmd, &mut |_| {}).await.map_err(kind)?
            else {
                panic!()
            };
            if !fresh {
                old = Some(token);
                let key = c
                    .begin(s, Command::Echo(server, &[7; 2200]))
                    .map_err(kind)?;
                assert_eq!(c.advance(p, s, &mut |_| {}).map_err(kind)?, Step::Sent);
                let info = c.publication().unwrap();
                assert_eq!(info.key, key);
                assert_eq!(info.lane, Lane::Wake);
                assert!(info.sent > 0 && info.sent < info.total);
                partial = Some(info);
                return Ok(());
            }
            let prior = old.unwrap();
            assert_eq!(prior.id(), token.id());
            assert_ne!(prior, token);
            assert_eq!(
                c.begin(s, Command::Stop(prior)),
                Err(Error::Invalid(Invalid::Lease))
            );
            c.execute(p, s, Command::Stop(token), &mut |_| {})
                .await
                .map_err(kind)?;
            c.stop(s).map_err(kind)
        })
        .await?;
        assert_eq!(peers[0].requests.len(), 3);
        assert_eq!(peers[1].requests.len(), 4);
        Ok(())
    });
    println!("USF watchdog {n} accesses");
    assert!(n > 30);
}
