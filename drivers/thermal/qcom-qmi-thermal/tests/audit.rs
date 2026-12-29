//! Surprise removal at every packet operation and QRTR MMIO access.
mod common;
use common::{TRIPS, client, cooling, ignore, sensors, world};
use hw::time::ms;
use qcom_qmi_thermal::{Action, Cause, Command, Device, Error, Notice, Service, Trip, VERSION};
use qcom_qmi_thermal_model::sample;
use qcom_qrtr_model::fixture::{self, kind, sweep};
fn peer(service: Service) -> qcom_qmi_thermal_model::Model {
    match service {
        Service::Sensor => sensors(),
        Service::SensorV2 => common::millidegrees(),
        Service::Cooling => cooling(),
    }
}
fn direct(service: Service, k: usize) -> (usize, Result<(), Error>) {
    let s = world();
    let mut m = peer(service);
    m.vanish_at(k);
    let result = s
        .run_within(ms(10), async {
            let mut devices = [Device::EMPTY; 2];
            let mut c = client(&mut devices, service);
            c.start(&mut m, &s).await?;
            let commands = match service {
                Service::Sensor | Service::SensorV2 => [Command::Trip(1, TRIPS), Command::Read(1)],
                Service::Cooling => [
                    Command::Cool(1, Action::Subscribe(true)),
                    Command::Cool(1, Action::Set(3)),
                ],
            };
            for command in commands {
                c.execute(&mut m, &s, command, &mut ignore).await?;
            }
            c.release(&mut m, &s, &mut ignore).await?;
            c.stop(&s)
        })
        .expect("endpoint hung");
    (m.accesses, result)
}
#[test]
fn packet_removal() {
    for service in [Service::Sensor, Service::SensorV2, Service::Cooling] {
        let (n, result) = direct(service, usize::MAX);
        result.unwrap();
        println!("{service:?} packets {n}");
        for k in 1..=n {
            assert_eq!(direct(service, k).1, Err(Error::Gone), "{service:?} {k}");
        }
    }
}
fn remote(service: Service) -> u64 {
    sweep(&async |s, plan| {
        let mut server = peer(service);
        let target = qrtr::Service::qmi(service.id(), VERSION, 1).unwrap();
        let mut rx = [0; qmi::thermal::sensor::MAX_RECEIVE];
        fixture::exercise(
            s,
            plan,
            target,
            move |bytes| {
                server.process(bytes).unwrap();
                server.queue.pop_front()
            },
            async |port| {
                let mut devices = [Device::EMPTY; 2];
                let mut c = qcom_qmi_thermal::Controller::new(
                    service,
                    &mut rx[..],
                    &mut devices,
                    common::CONFIG,
                )
                .unwrap();
                c.start(port, s).await.map_err(kind)?;
                match service {
                    Service::Sensor | Service::SensorV2 => {
                        c.execute(port, s, Command::Trip(0, TRIPS), &mut ignore)
                            .await
                            .map_err(kind)?;
                        fixture::post(s, &sample(b"aa", Cause::High, Some(0x4240_0000), None));
                        let mut trip = None;
                        c.step(port, s, &mut |n| {
                            if let Notice::Temperature(0, _, v) = n {
                                trip = v;
                            }
                        })
                        .map_err(kind)?;
                        assert_eq!(trip, Some(Trip::High));
                    }
                    Service::Cooling => {
                        c.execute(port, s, Command::Cool(0, Action::Set(6)), &mut ignore)
                            .await
                            .map_err(kind)?;
                        c.execute(port, s, Command::Cool(0, Action::Get), &mut ignore)
                            .await
                            .map_err(kind)?;
                        assert_eq!(c.devices()[0].cooling.unwrap().current, Some(6));
                    }
                }
                c.release(port, s, &mut ignore).await.map_err(kind)?;
                c.stop(s).map_err(kind)
            },
        )
        .await
    })
}
#[test]
fn thermal_qrtr() {
    let n = remote(Service::Sensor);
    println!("thermal QRTR {n}");
    assert!(n > 40);
}
#[test]
fn mitigation_qrtr() {
    let n = remote(Service::Cooling);
    println!("mitigation QRTR {n}");
    assert!(n > 40);
}

fn recover(service: Service, mode: fixture::Restart) -> u64 {
    use fixture::Phase;
    use qcom_qmi_thermal::{Controller, Event, Limits, State};
    sweep(&async |s, plan| {
        let mut rx = [0; qmi::thermal::sensor::MAX_RECEIVE];
        let mut devices = [Device::EMPTY; 2];
        let mut c = Controller::new(service, &mut rx[..], &mut devices, common::CONFIG).unwrap();
        let target = qrtr::Service::qmi(service.id(), VERSION, 1).unwrap();
        let mut saved = None;
        let interrupted = match service {
            Service::Sensor | Service::SensorV2 => Command::Trip(0, Limits::OFF),
            Service::Cooling => Command::Cool(0, Action::Set(8)),
        };
        fixture::restart(
            s,
            plan,
            target,
            mode,
            |fresh| {
                let mut server = peer(service);
                if fresh {
                    server.devices.reverse();
                }
                move |bytes| {
                    server.process(bytes).unwrap();
                    // The old service receives the change but cannot reply.
                    let last = if service == Service::Sensor { 3 } else { 4 };
                    if !fresh && server.history.len() == last {
                        return Vec::new();
                    }
                    server.queue.drain(..).collect()
                }
            },
            async |phase, p| {
                if phase.interrupted() {
                    assert_eq!(c.finish(p, s, &mut ignore).await, Err(Error::Gone));
                    assert_eq!(c.state(), State::Failed);
                    assert_eq!(c.pending(), Some(interrupted));
                    assert!(matches!(
                        c.interruption(),
                        Some(ipc::qmi::Interrupted::Waiting(_))
                    ));
                    assert_eq!(c.devices()[0].profile(), saved);
                    c.disconnect(s);
                    return Ok(());
                }
                c.start(p, s).await.map_err(kind)?;
                if phase == Phase::After {
                    let profile = saved.unwrap();
                    assert_ne!(c.devices()[1].profile(), saved);
                    for command in profile.resolve(c.devices()).unwrap().into_iter().flatten() {
                        c.execute(p, s, command, &mut ignore).await.map_err(kind)?;
                    }
                    assert_eq!(c.checked(p, s).map_err(kind)?[1].profile(), saved);
                    match service {
                        Service::Sensor | Service::SensorV2 => {
                            assert_eq!(c.devices()[1].thermal.unwrap().limits, TRIPS);
                        }
                        Service::Cooling => {
                            assert_eq!(c.devices()[1].cooling.unwrap().vote, Some(3));
                        }
                    }
                    c.release(p, s, &mut ignore).await.map_err(kind)?;
                    c.stop(s).map_err(kind)
                } else {
                    let commands = match service {
                        Service::Sensor | Service::SensorV2 => {
                            [Some(Command::Trip(0, TRIPS)), None]
                        }
                        Service::Cooling => [
                            Some(Command::Cool(0, Action::Set(3))),
                            Some(Command::Cool(0, Action::Subscribe(true))),
                        ],
                    };
                    for command in commands.into_iter().flatten() {
                        c.execute(p, s, command, &mut ignore).await.map_err(kind)?;
                    }
                    saved = c.devices()[0].profile();
                    c.begin(s, interrupted).map_err(kind)?;
                    assert_eq!(c.step(p, s, &mut ignore).map_err(kind)?, Event::Progress);
                    Ok(())
                }
            },
        )
        .await
    })
}
#[test]
fn service_withdrawal_rediscovery_and_named_trip_replay() {
    let n = recover(Service::Sensor, fixture::Restart::Service);
    println!("TS service withdrawal {n}");
    assert!(n > 40);
}
#[test]
fn glink_restart_rediscovery_and_named_local_vote_replay() {
    let n = recover(Service::Cooling, fixture::Restart::Transport);
    println!("TMD GLINK restart {n}");
    assert!(n > 40);
}
