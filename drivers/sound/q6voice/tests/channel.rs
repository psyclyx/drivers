//! Fault containment, cancellation and command matching.
mod common;
use common::{APP, attach, cfg, host, opened, ops, sink};
use hw::time::us;
use q6::voice::{Command, Control, Service, Version, opcode as op};
use q6voice::{Completion, Config, Controller, Error, Fault, Invalid, State, Step, Wait};
use q6voice_model::{Fault as Inject, Model, Port};
#[test]
fn unsupported_version_can_be_rejected_or_fall_back() {
    for fallback in [true, false] {
        let s = host();
        let mut scratch = [0; 256];
        let mut config = cfg();
        config.fallback = fallback;
        let mut c = Controller::control_only(APP, Control::MODEM, config, &mut scratch).unwrap();
        s.with_device(|m, _| {
            m.link
                .inject(op::VERSION, Inject::Reject(apr::status::UNSUPPORTED));
        });
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        let response = s.run(client.start(&s));
        if fallback {
            assert_eq!(response, Ok(Version::Legacy));
        } else {
            assert_eq!(response, Err(Error::Device(Fault::Status(3))));
            assert_eq!(client.controller().state(), State::Starting);
            assert_eq!(s.run(client.start(&s)), Ok(Version::V24));
        }
        s.run(client.stop(&s)).unwrap();
    }
}
#[test]
fn known_version_avoids_probe_and_restarts_after_clean_stop() {
    let s = host();
    let mut scratch = [0; 256];
    let config = Config {
        version: Some(Version::V23),
        ..cfg()
    };
    let mut c = Controller::control_only(APP, Control::MODEM, config, &mut scratch).unwrap();
    for _ in 0..2 {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        assert_eq!(s.run(client.start(&s)), Ok(Version::V23));
        s.run(client.open(&s)).unwrap();
        s.run(client.stop(&s)).unwrap();
    }
    assert!(!ops(&s).contains(&op::VERSION));
}
#[test]
fn failed_setup_can_continue_from_confirmed_handles() {
    let s = host();
    let mut scratch = [0; 256];
    let mut c = attach(&mut scratch);
    s.with_device(|m, _| m.inject(op::PASSIVE_STREAM, Inject::Reject(7)));
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.run(client.start(&s)).unwrap();
    assert_eq!(s.run(client.open(&s)), Err(Error::Device(Fault::Status(7))));
    let manager = client.controller().session().manager.unwrap();
    assert!(client.controller().session().stream.is_none());
    s.run(client.open(&s)).unwrap();
    assert_eq!(client.controller().session().manager, Some(manager));
    assert_eq!(
        ops(&s),
        [
            op::VERSION,
            op::PASSIVE_MANAGER,
            op::PASSIVE_STREAM,
            op::PASSIVE_STREAM,
            op::DUAL
        ]
    );
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn cancelled_and_timed_out_commands_can_resume_without_reissue() {
    for cancel in [true, false] {
        let s = host();
        let mut scratch = [0; 256];
        let mut c = opened(&s, &mut scratch);
        s.with_device(|m, _| m.inject(op::DTMF, Inject::Missing));
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        let result = s.run_within(
            if cancel { us(40) } else { us(500) },
            client.execute(&s, Command::Dtmf(true)),
        );
        if cancel {
            assert!(result.is_none());
        } else {
            assert!(matches!(
                result,
                Some(Err(Error::Timeout {
                    waiting_for: Wait::Reply,
                    ..
                }))
            ));
        }
        let request = client.controller().pending().unwrap();
        assert!(!client.controller().session().dtmf);
        assert_eq!(
            client.try_submit(&s, Command::Dtmf(true)),
            Err(Error::Invalid(Invalid::Busy))
        );
        let mut ack = [0; 28];
        request.result(&mut ack, 0).unwrap();
        s.with_device(|m, _| m.link.push(&ack));
        assert_eq!(s.run(client.finish(&s)), Ok(Completion::Done));
        assert!(client.controller().session().dtmf);
        assert_eq!(ops(&s).iter().filter(|&&op| op == op::DTMF).count(), 1);
        s.run(client.stop(&s)).unwrap();
    }
}
#[test]
fn transport_backpressure_never_publishes_a_failed_request() {
    let s = host();
    let mut scratch = [0; 256];
    let mut c = opened(&s, &mut scratch);
    s.with_device(|m, _| m.link.busy = 100);
    let old = ops(&s);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    assert!(matches!(
        s.run(client.execute(&s, Command::Dtmf(true))),
        Err(Error::Timeout {
            waiting_for: Wait::Space,
            ..
        })
    ));
    assert_eq!(ops(&s), old);
    assert!(client.controller().pending().is_none());
    s.with_device(|m, _| m.link.busy = 0);
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn stale_tokens_foreign_ports_and_wrong_handles_are_ignored() {
    let s = host();
    let mut scratch = [0; 256];
    let mut c = opened(&s, &mut scratch);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    s.with_device(|m, _| m.inject(op::HD_ON, Inject::Missing));
    assert!(client.try_submit(&s, Command::Hd(true)).unwrap());
    let real = client.controller().pending().unwrap();
    let mut altered = [real; 5];
    altered[0].source.port += 1;
    altered[1].destination.port += 1;
    altered[2].token += 1;
    altered[3].opcode += 1;
    altered[4].source.service = apr::service::CVS;
    for wrong in altered {
        let mut ack = [0; 28];
        wrong.result(&mut ack, 0).unwrap();
        s.with_device(|m, _| m.link.push(&ack));
        assert_eq!(client.step(&s), Ok(Step::Progress));
        assert_eq!(client.controller().pending(), Some(real));
    }
    let mut ack = [0; 28];
    real.result(&mut ack, 0).unwrap();
    s.with_device(|m, _| m.link.push(&ack));
    assert_eq!(client.step(&s), Ok(Step::Complete(Completion::Done)));
    s.run(client.stop(&s)).unwrap();
}
#[test]
fn malformed_or_zero_handle_requires_reset() {
    for fault in [Inject::Zero, Inject::Short, Inject::Gone] {
        let s = host();
        let mut scratch = [0; 256];
        let mut c = attach(&mut scratch);
        let mut port = Port(&s);
        s.with_device(|m, _| m.inject(op::PASSIVE_MANAGER, fault));
        {
            let mut client = c.bind(&mut port, sink);
            s.run(client.start(&s)).unwrap();
            assert!(s.run(client.open(&s)).is_err());
            assert_eq!(client.controller().state(), State::Failed);
            assert_eq!(s.run(client.stop(&s)), Err(Error::Invalid(Invalid::State)));
        }
        s.with_device(|m, _| *m = Model::default());
        c.after_reset(&s);
        assert_eq!(c.state(), State::Attached);
        assert!(c.pending().is_none());
        let mut client = c.bind(&mut port, sink);
        s.run(client.start(&s)).unwrap();
        s.run(client.stop(&s)).unwrap();
    }
}
#[test]
fn explicit_subsystem_reset_breaks_the_channel() {
    let s = host();
    let mut scratch = [0; 256];
    let mut c = opened(&s, &mut scratch);
    s.with_device(|m, _| m.event(APP, Service::Stream, apr::RESET_EVENTS, &[]));
    assert_eq!(
        c.bind(&mut Port(&s), sink).step(&s),
        Err(Error::Device(Fault::Reset))
    );
    assert_eq!(c.state(), State::Failed);
}
proptest::proptest! {
#[test]
fn constructor_limits_are_total(size in 0usize..128,port:u16,batch in 0u16..3){
let mut scratch=[0;128];
let result=Controller::control_only(port,Control::MODEM,Config{batch,..cfg()},&mut scratch[..size]);
proptest::prop_assert_eq!(result.is_ok(),size>=64&&batch>0);
}
}

#[test]
fn modeled_revision_and_persistent_removal() {
    use q6voice_model::ModelConfig;
    let mut profile = ModelConfig {
        version: Version::V22,
        ..ModelConfig::default()
    };
    profile.link.accepted = true;
    profile.link.busy = 1;
    let s = sim::Sim::new(Model::new(profile), sim::DMA_BASE);
    assert_eq!(s.with_device(|m, _| m.config()), profile);
    let mut scratch = [0; 256];
    let mut c = attach(&mut scratch);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port, sink);
    assert_eq!(s.run(client.start(&s)), Ok(Version::V22));
    s.with_device(|m, _| {
        assert_eq!(m.config().link.busy, 0);
        m.vanish();
    });
    assert_eq!(s.run(client.open(&s)), Err(Error::Gone));
    assert!(!s.irq_asserted());
}
