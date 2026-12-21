//! Service-specific reset with concurrent processes on the same channel.
mod common;
#[path = "pdr/registry.rs"]
mod registry;
use common::{Client, Host, config, echo, run, services, span, wait};
use probe::audit;
use proptest::prelude::*;
use qcom_fastrpc::{
    Domain, Error, Event, Input, Invalid, Lease, Mapping, Method, Mode, Operation, Output, Pages,
    Phase, State, Value,
    pdr::{
        AUDIO,
        Service::{self, AdspSensors, Audio, SlpiSensors},
        ServiceState::{Down, EarlyDown, Uninitialized, Up},
    },
};
use qcom_fastrpc_model::{ModelConfig, Port, ReplyMode};
fn attach_process(service: Service) -> Operation<'static> {
    match service {
        Audio => Operation::Static {
            name: AUDIO,
            heap: Some(2),
        },
        _ => Operation::Attach(Domain::Sensors),
    }
}
fn service(service: Service, run: impl FnOnce(&Host, &mut Client<'_, '_>)) {
    services(
        config(),
        ModelConfig::default(),
        4096,
        [Some(service), None],
        run,
    );
}
fn down(s: &Host, c: &mut Client<'_, '_>, svc: Service) {
    c.report(svc, Down).unwrap();
    s.with_device(|m, _| m.reset_process((91, false)));
}
#[test]
fn reject_other_processes_before_publishing() {
    for svc in [Audio, AdspSensors, SlpiSensors] {
        service(svc, |s, c| {
            assert_eq!(c.status(svc).unwrap().state, Uninitialized);
            assert_eq!(
                c.begin(0, 1, attach_process(svc)),
                Err(Invalid::Offline.into())
            );
            assert!(c.after_service_reset(s, svc, |_, _| {}).is_err());
            c.report(svc, Up).unwrap();
            let other = if svc == Audio { AdspSensors } else { Audio };
            assert!(c.report(other, Down).is_err());
            assert!(c.status(other).is_err());
            for wrong in [
                attach_process(other),
                Operation::Static {
                    name: b"audiopd2",
                    heap: None,
                },
                Operation::Attach(Domain::Root),
            ] {
                assert_eq!(c.begin(0, 1, wrong), Err(Invalid::Authority.into()));
            }
            assert_eq!(s.with_device(|m, _| m.accesses), 0);
            let t = c.begin(0, 1, attach_process(svc)).unwrap();
            c.report(svc, EarlyDown).unwrap();
            assert_eq!(c.try_send(&mut Port(s), s, t), Err(Invalid::Offline.into()));
            assert_eq!(c.phase(t), Ok(Phase::Queued));
            c.cancel(t).unwrap();
            c.report(svc, Up).unwrap();
            assert!(c.status(svc).unwrap().accepting());
            c.stop(s).unwrap();
            c.start(s).unwrap();
            assert!(!c.status(svc).unwrap().accepting());
        });
    }
}
#[test]
fn one_audio_heap_across_users_and_process_releases() {
    services(
        config(),
        ModelConfig::default(),
        4096,
        [Some(Audio); 2],
        |s, c| {
            c.report(Audio, Up).unwrap();
            let other = Operation::Static {
                name: b"audiopd\0",
                heap: None,
            };
            let second = Operation::Static {
                name: AUDIO,
                heap: Some(3),
            };
            let t = c.begin(0, 1, attach_process(Audio)).unwrap();
            assert_eq!(c.begin(3, 1, other), Err(Invalid::Busy.into()));
            assert_eq!(wait(s, c, t), Value::Attached(Domain::User));
            c.retire(t).unwrap();
            assert_eq!(c.begin(3, 1, second), Err(Invalid::Busy.into()));
            assert_eq!(run(s, c, 3, other), Value::Attached(Domain::User));
            for i in [0, 3] {
                run(s, c, i, Operation::Release);
            }
            assert_eq!(c.region(2), Ok((Lease::Persistent, false, false)));
            assert_eq!(c.begin(3, 1, second), Err(Invalid::Busy.into()));
            assert!(c.stop(s).is_err());
            down(s, c, Audio);
            c.after_service_reset(s, Audio, |_, _| panic!()).unwrap();
            assert_eq!(c.region(2), Ok((Lease::Free, false, false)));
            c.report(Audio, Up).unwrap();
            assert_eq!(run(s, c, 3, second), Value::Attached(Domain::User));
            run(s, c, 3, Operation::Release);
            down(s, c, Audio);
            c.after_service_reset(s, Audio, |_, _| panic!()).unwrap();
            assert_eq!(c.region(3), Ok((Lease::Free, false, false)));
            c.stop(s).unwrap();
        },
    );
}
#[test]
fn teardown_discards_only_the_selected_jobs() {
    service(AdspSensors, |s, c| {
        let svc = AdspSensors;
        c.report(svc, Up).unwrap();
        run(s, c, 0, attach_process(svc));
        run(s, c, 3, Operation::Attach(Domain::Root));
        let done = echo(c, 0, b"old");
        wait(s, c, done);
        let t = c
            .begin(
                1,
                1,
                Operation::Invoke(Method::new(
                    33,
                    7,
                    &[Input::Copy(b"xyz")],
                    &[Output::Shared(span(0, 0, 3))],
                )),
            )
            .unwrap();
        assert!(c.try_send(&mut Port(s), s, t).unwrap());
        let other = echo(c, 3, b"still active");
        assert!(c.try_send(&mut Port(s), s, other).unwrap());
        down(s, c, svc);
        let status = c.status(svc).unwrap();
        assert_eq!((status.jobs, status.root, status.protected), (2, 0, 0));
        assert_eq!(c.region(0), Ok((Lease::Free, true, false)));
        assert_eq!(
            s.run(c.wait(&mut Port(s), s, t)),
            Err(Invalid::Offline.into())
        );
        assert_eq!(c.poll(&mut Port(s), s), Ok(Event::Stale(t.context())));
        assert_eq!(wait(s, c, other), Value::Done);
        c.report(svc, Up).unwrap();
        assert!(!c.status(svc).unwrap().accepting());
        let mut gone = Vec::new();
        c.after_service_reset(s, svc, |t, p| gone.push((t, p)))
            .unwrap();
        assert_eq!(gone, [(done, Phase::Complete), (t, Phase::Sent),]);
        assert!(c.status(svc).unwrap().accepting());
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        assert_eq!(c.phase(t), Err(Invalid::Ticket.into()));
        assert_eq!(c.domain(0), Ok(None));
        assert_eq!(c.domain(1), Ok(Some(Domain::Root)));
        let mut bytes = [0; 12];
        c.output(other, 0, &mut bytes).unwrap();
        assert_eq!(&bytes, b"still active");
        c.retire(other).unwrap();
        run(s, c, 0, attach_process(svc));
        for i in [0, 3] {
            run(s, c, i, Operation::Release);
        }
        c.stop(s).unwrap();
        let records = s.records();
        assert_eq!(audit::sync(&records, &[]).next(), None);
        assert_eq!(audit::fences(&records, &[]).next(), None);
    });
}
#[test]
fn reset_discards_unpublished_bytes_without_transport_access() {
    service(AdspSensors, |s, c| {
        c.report(AdspSensors, Up).unwrap();
        run(s, c, 0, attach_process(AdspSensors));
        let queued = echo(c, 2, b"queued");
        down(s, c, AdspSensors);
        assert_eq!(
            c.try_send(&mut Port(s), s, queued),
            Err(Invalid::Offline.into())
        );
        c.after_service_reset(s, AdspSensors, |t, p| {
            assert_eq!((t, p), (queued, Phase::Queued));
        })
        .unwrap();
        assert_eq!(s.with_device(|m, _| m.accesses), 2);
        assert_eq!(c.phase(queued), Err(Invalid::Ticket.into()));
        c.stop(s).unwrap();
        let records = s.records();
        assert_eq!(audit::sync(&records, &[]).next(), None);
        assert_eq!(audit::fences(&records, &[]).next(), None);
    });
}
#[test]
fn zero_pid_operations_must_return_from_the_surviving_root() {
    service(Audio, |s, c| {
        c.report(Audio, Up).unwrap();
        let t = c.begin(0, 1, attach_process(Audio)).unwrap();
        assert!(c.try_send(&mut Port(s), s, t).unwrap());
        down(s, c, Audio);
        c.report(Audio, Up).unwrap();
        assert_eq!(c.status(Audio).unwrap().root, 1);
        assert_eq!(
            c.after_service_reset(s, Audio, |_, _| panic!()),
            Err(Invalid::Busy.into())
        );
        assert_eq!(c.phase(t), Ok(Phase::Sent));
        assert_eq!(wait(s, c, t), Value::Attached(Domain::User));
        assert_eq!(c.status(Audio).unwrap().root, 0);
        assert_eq!(c.region(2), Ok((Lease::Persistent, true, false)));
        c.after_service_reset(s, Audio, |id, p| assert_eq!((id, p), (t, Phase::Complete)))
            .unwrap();
        assert_eq!(c.region(2), Ok((Lease::Free, false, false)));
        assert!(c.status(Audio).unwrap().accepting());
        c.stop(s).unwrap();
    });
}
#[test]
fn old_early_markers_never_retire_lost_calls() {
    service(AdspSensors, |s, c| {
        c.report(AdspSensors, Up).unwrap();
        run(s, c, 0, attach_process(AdspSensors));
        s.with_device(|m, _| m.config.replies = ReplyMode::Early);
        let t = echo(c, 0, b"x");
        assert!(c.try_send(&mut Port(s), s, t).unwrap());
        assert_eq!(c.poll(&mut Port(s), s), Ok(Event::Early(t)));
        down(s, c, AdspSensors);
        assert_eq!(c.poll(&mut Port(s), s), Ok(Event::Idle));
        assert_eq!(c.phase(t), Ok(Phase::Early));
        c.after_service_reset(s, AdspSensors, |id, p| {
            assert_eq!((id, p), (t, Phase::Early));
        })
        .unwrap();
        c.stop(s).unwrap();
    });
}
#[test]
fn mapped_sensors_are_frozen_through_recovery() {
    service(SlpiSensors, |s, c| {
        c.report(SlpiSensors, Up).unwrap();
        run(s, c, 0, attach_process(SlpiSensors));
        assert!(c.idle_descriptor(0, 0, 8).is_ok());
        assert!(matches!(
            c.idle_descriptor(1, 0, 8),
            Err(Error::Invalid(Invalid::Authority))
        ));
        assert!(matches!(
            c.idle_descriptor(0, 0, 9),
            Err(Error::Invalid(Invalid::Descriptor))
        ));
        let mapping = Mapping::Memory {
            fd: 8,
            offset: 0,
            mode: Mode::Static,
        };
        run(
            s,
            c,
            0,
            Operation::Map {
                region: 0,
                mapping,
                alias: 0,
            },
        );
        assert!(c.descriptor(0, 0, 8).is_ok());
        assert!(matches!(
            c.idle_descriptor(0, 0, 8),
            Err(Error::Invalid(Invalid::Busy))
        ));
        c.report(SlpiSensors, EarlyDown).unwrap();
        assert!(matches!(
            c.descriptor(0, 0, 8),
            Err(Error::Invalid(Invalid::Offline))
        ));
        assert_eq!(c.read(s, 0, 0, &mut [0; 4]), Err(Invalid::Offline.into()));
        down(s, c, SlpiSensors);
        c.report(SlpiSensors, Up).unwrap();
        assert_eq!(c.write(s, 0, 0, b"test"), Err(Invalid::Offline.into()));
        c.after_service_reset(s, SlpiSensors, |_, _| panic!())
            .unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        assert!(c.idle_descriptor(0, 0, 8).is_ok());
        c.write(s, 0, 0, b"test").unwrap();
        assert!(c.descriptor(0, 0, 8).is_err());
        c.stop(s).unwrap();
    });
}
#[test]
fn protected_heaps_require_full_recovery_when_root_release_is_unconfirmed() {
    for unmap in [true, false] {
        service(AdspSensors, |s, c| {
            c.report(AdspSensors, Up).unwrap();
            run(s, c, 0, attach_process(AdspSensors));
            run(
                s,
                c,
                0,
                Operation::Map {
                    region: 2,
                    mapping: Mapping::Compat(Pages::Heap),
                    alias: 0,
                },
            );
            if unmap {
                run(s, c, 0, Operation::Unmap(2));
            }
            let held = c.region(2);
            down(s, c, AdspSensors);
            assert_eq!(c.status(AdspSensors).unwrap().protected, 1);
            assert_eq!(
                c.after_service_reset(s, AdspSensors, |_, _| panic!()),
                Err(Invalid::Busy.into())
            );
            assert_eq!(c.region(2), held);
            c.after_reset(s);
            assert_eq!(c.state(), State::Stopped);
            c.start(s).unwrap();
            assert_eq!(c.region(2), Ok((Lease::Free, false, false)));
            assert_eq!(c.status(AdspSensors).unwrap().state, Uninitialized);
        });
    }
}
proptest! {
#[test]
fn status_recovery_is_domain_local(steps in proptest::collection::vec((0usize..2,0u8..6),1..60)){
services(config(),ModelConfig::default(),4096,[Some(Audio),Some(AdspSensors)],|s,c|{
    let mut reports=[Uninitialized;2];
    let mut retiring=[false;2];
    let mut live=[false;2];
    for (i,n) in steps{
        let svc=[Audio,AdspSensors][i];
        if n==4{
            assert_eq!(c.after_service_reset(s,svc,|_,_|panic!()).is_ok(),retiring[i]);
            if retiring[i]{live[i]=false;}
            retiring[i]=false;
        }else if n==5{
            if !retiring[i]&&!live[i]&&reports[i]==Up{run(s,c,3*i,attach_process(svc));live[i]=true;}
        }else{
            reports[i]=[Uninitialized,EarlyDown,Down,Up][usize::from(n)];
            if reports[i]==Down {s.with_device(|m,_|m.reset_process((91,i==1)));retiring[i]|=live[i];}
            c.report(svc,reports[i]).unwrap();
        }
        for (j,k) in [Audio,AdspSensors].into_iter().enumerate(){
            let current=c.status(k).unwrap();
            assert_eq!((current.state,current.retiring,current.attached),(reports[j],retiring[j],usize::from(live[j])));
            assert_eq!(current.accepting(),reports[j]==Up&&!retiring[j]);
        }
    }
});
}
}
