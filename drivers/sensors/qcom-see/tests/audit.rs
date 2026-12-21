//! QMI sensor service across the real QRTR, GLINK, SMEM and IPCC drivers.
mod common;
use common::{Memory, SENSOR, ignore};
use hw::Kind;
use qcom_qrtr_model::fixture::{exercise, kind, post, sweep};
use qcom_see::{
    Command as SensorCommand, Data, Notice, Request, Step, event::Schema, wire::service,
};
use qcom_see_model::{Model as Hub, ModelConfig as SensorConfig, Sensor};
#[test]
fn audit_and_removal() {
    let total = sweep(&async |s, plan| {
        let mut hub = Hub::new(SensorConfig::default());
        hub.register(Sensor::new(SENSOR, "gyro")).unwrap();
        exercise(
            s,
            plan,
            service(5).unwrap(),
            move |raw| {
                hub.process(raw).unwrap();
                hub.queue.pop_front()
            },
            async |port| {
                let mut mem = Box::new(Memory::new());
                let mut client = mem.attach(SensorConfig::default().protocol);
                client.start(port, s, &mut ignore).await.map_err(kind)?;
                client
                    .execute(
                        port,
                        s,
                        Request::new(SENSOR, SensorCommand::OnChange),
                        &mut ignore,
                    )
                    .await
                    .map_err(kind)?;
                let mut source = Hub::new(SensorConfig::default());
                source
                    .events(SENSOR, &[(1025, 369, &[13, 0, 0, 128, 63, 16, 3])])
                    .unwrap();
                post(s, &source.queue.pop_front().unwrap());
                let mut seen = false;
                let mut wait = hw::wait::Paced::start(
                    s,
                    qcom_see::Wait::Exchange,
                    qcom_see::Timeouts::LINUX.response,
                );
                loop {
                    let step = client
                        .advance(port, s, &mut |notice| {
                            let Notice::Event(e) = notice else { panic!() };
                            assert_eq!(e.suid, SENSOR);
                            let Data::Sample(sample) = e.decode(Schema::Standard).unwrap() else {
                                panic!()
                            };
                            assert_eq!(sample.data.scaled::<1>(1000), Ok([1000]));
                            seen = true;
                        })
                        .map_err(kind)?;
                    if step == Step::Received {
                        wait.ready(());
                        break;
                    }
                    wait.not_yet_unread().await.map_err(|_| Kind::Timeout)?;
                }
                assert!(seen);
                client.shutdown(port, s, &mut ignore).await.map_err(kind)?;

                Ok(())
            },
        )
        .await
    });
    assert!(total > 40);
    println!("{total} accesses");
}

#[test]
fn remote_replacement_discards_inflight_flush_and_all_old_sensor_ids() {
    use qcom_qrtr_model::fixture::{Phase, Restart, restart};
    use qcom_see::{
        Error, Operation, State, Suid,
        directory::{Directory, Entry, Until},
        request::Lookup,
    };
    const NEW: Suid = Suid { low: 43, high: 121 };
    for mode in [Restart::Service, Restart::Peer, Restart::Transport] {
        let n = sweep(&async |s, plan| {
            let mut memory = Box::new(Memory::new());
            let mut c = memory.attach(SensorConfig::default().protocol);
            let mut ids = [Suid::DIRECTORY];
            let mut rows = [Entry::new(
                Lookup {
                    data_type: "gyro",
                    updates: true,
                    default_only: true,
                },
                &mut ids,
            )];
            let mut d = Directory::new(&mut rows).unwrap();
            let mut pending = None;
            restart(
                s,
                plan,
                service(5).unwrap(),
                mode,
                |fresh| {
                    let mut peer = Hub::new(SensorConfig {
                        early: fresh,
                        client: if fresh { 11 } else { 9 },
                        ..Default::default()
                    });
                    peer.register(Sensor::new(if fresh { NEW } else { SENSOR }, "gyro"))
                        .unwrap();
                    move |raw| {
                        if !fresh && peer.sent.len() == 2 {
                            peer.inject(qcom_see_model::Fault::Silent);
                        }
                        peer.process(raw).unwrap();
                        peer.queue.drain(..).collect()
                    }
                },
                async |phase, p| {
                    if phase.interrupted() {
                        assert_eq!(c.finish(p, s, &mut ignore).await, Err(Error::Gone));
                        assert_eq!(c.state(), State::Failed);
                        assert_eq!(d.get(&c, "gyro"), None);
                        assert_eq!(c.discovery_time(), None);
                        assert_eq!(c.client(), None);
                        assert_eq!(c.subscriptions().count(), 0);
                        assert_eq!(c.interrupted(), pending.map(Operation::Request));
                        return Ok(());
                    }
                    if phase == Phase::After {
                        c.after_reset(s);
                    }
                    c.start(p, s, &mut ignore).await.map_err(kind)?;
                    assert_eq!(c.interrupted(), None);
                    assert_eq!(d.get(&c, "gyro"), None);
                    d.register(&mut c, p, s, &mut ignore).await.map_err(kind)?;
                    d.wait(
                        &mut c,
                        p,
                        s,
                        Until::Discovered,
                        qcom_see::Timeouts::LINUX.response,
                        &mut ignore,
                    )
                    .await
                    .map_err(kind)?;
                    let id = d.get(&c, "gyro").unwrap().ids[0];
                    assert_eq!(id, if phase == Phase::After { NEW } else { SENSOR });
                    assert_eq!(c.client(), Some(if phase == Phase::After { 11 } else { 9 }));
                    c.execute(p, s, Request::new(id, SensorCommand::OnChange), &mut ignore)
                        .await
                        .map_err(kind)?;
                    if phase == Phase::Before {
                        pending = Some(
                            c.begin(s, Request::new(id, SensorCommand::Flush))
                                .map_err(kind)?,
                        );
                        assert_eq!(c.advance(p, s, &mut ignore).map_err(kind)?, Step::Sent);
                        assert!(c.subscription(id).unwrap().flushing());
                        return Ok(());
                    }
                    assert!(c.subscription(SENSOR).is_none());
                    c.flush(p, s, id, &mut ignore).await.map_err(kind)?;
                    c.shutdown(p, s, &mut ignore).await.map_err(kind)
                },
            )
            .await
        });
        println!("Sensor {mode:?} restart {n}");
        assert!(n > 90);
    }
}
