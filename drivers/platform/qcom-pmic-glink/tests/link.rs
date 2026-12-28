//! Framing, matching, services, loss, timeouts and restart.
mod common;
use common::{charge, run, sim};
use hw::{Kind, time::ms};
use proptest::prelude::*;
use qcom_pmic_glink::{
    AdcChannel, Charger, Controller, Error, Fault, Invalid, MAX_LOG_MESSAGE, MAX_MESSAGE, Property,
    Role, State, Step, Timeouts, Unsupported, events::code,
};
use qcom_pmic_glink_model::{Fault as Failure, Firmware, Model, ModelConfig};
use ucsi::{Mailbox, Opm, PowerRole, Version};

#[test]
fn storage_state_and_channel_are_checked() {
    let s = sim();
    let mut m = Model::default();
    for (role, n) in [(Role::Router, MAX_MESSAGE), (Role::Logs, MAX_LOG_MESSAGE)] {
        let mut rx = vec![0; n];
        assert_eq!(
            Controller::new(role, Timeouts::LINUX, &mut rx[1..]).err(),
            Some(Invalid::Storage.into())
        );
        let mut c = Controller::new(role, Timeouts::LINUX, &mut rx).unwrap();
        let r = run(&s, c.client(&mut m).get(&s, Property::STATUS));
        assert_eq!(r, Err(Invalid::State.into()));
        c.start(&s).unwrap();
        assert_eq!(c.start(&s), Err(Invalid::State.into()));
        let ch = AdcChannel {
            bus: 0x104,
            pmic: 0x68,
            channel: 1,
        };
        let property = run(&s, c.client(&mut m).get(&s, Property::STATUS));
        let adc = run(&s, c.client(&mut m).adc(&s, ch));
        assert_eq!(
            (property.is_ok(), adc.is_ok()),
            (role == Role::Router, role == Role::Logs)
        );
        c.stop(&s).unwrap();
        assert_eq!(c.state(), State::Stopped);
    }
}
#[test]
fn logs_channel_reads_adc_and_text() {
    let s = sim();
    let mut model = Model::default();
    let mut rx = vec![0; MAX_LOG_MESSAGE];
    let mut c = Controller::new(Role::Logs, Timeouts::LINUX, &mut rx).unwrap();
    c.start(&s).unwrap();
    let mut ch = AdcChannel {
        bus: 0x104,
        pmic: 0x69,
        channel: 3,
    };
    let sample = run(&s, c.client(&mut model).adc(&s, ch)).unwrap();
    assert_eq!((sample.raw, sample.value), (77, 1234));
    ch.channel = 9;
    let r = run(&s, c.client(&mut model).adc(&s, ch));
    assert_eq!(r, Err(Fault::Status(0x202).into()));
    run(&s, c.client(&mut model).set_log(&s, 1 << 32, 3)).unwrap();
    assert_eq!(model.firmware.log_level, Some((1 << 32, 3)));
    assert_eq!(
        run(&s, c.client(&mut model).log(&s, true)),
        Ok(&b"charger ready"[..])
    );
    assert_eq!(run(&s, c.client(&mut model).log(&s, false)), Ok(&b""[..]));
}
fn router(s: &common::S, m: &mut Model, f: impl FnOnce(&mut Controller<'_>, &mut Model)) {
    let mut rx = [0; MAX_MESSAGE];
    let mut c = Controller::new(Role::Router, Timeouts::LINUX, &mut rx).unwrap();
    c.start(s).unwrap();
    f(&mut c, m);
}
#[test]
fn stale_and_foreign_messages_do_not_answer_a_request() {
    let s = sim();
    router(&s, &mut Model::default(), |c, m| {
        // A late response to an abandoned read, then a runt and a stranger.
        m.inject(Failure::Silent(Property::VOLTAGE));
        let f = async { c.client(m).get(&s, Property::VOLTAGE).await };
        assert!(s.run_within(ms(5), f).is_none());
        let mut late = m.firmware.handle(&request(0x30, 7, 0));
        late[0][16..20].copy_from_slice(&1u32.to_le_bytes());
        m.post(late.remove(0));
        m.post(vec![0; 11]);
        m.post(vec![0xff; 40]);
        assert_eq!(
            run(&s, c.client(m).get(&s, Property::VOLTAGE)),
            Ok(4_000_000)
        );
        m.inject(Failure::Short(0x30));
        assert_eq!(
            run(&s, c.client(m).get(&s, Property::VOLTAGE)),
            Err(Fault::Response.into())
        );
        m.inject(Failure::Status(Property::VOLTAGE, 5));
        assert_eq!(
            run(&s, c.client(m).get(&s, Property::VOLTAGE)),
            Err(Fault::Status(5).into())
        );
        m.inject(Failure::Silent(Property::VOLTAGE));
        let r = run(&s, c.client(m).get(&s, Property::VOLTAGE));
        assert!(matches!(r, Err(Error::Timeout { .. })));
        assert_eq!(c.state(), State::Online);
        m.inject(Failure::Transport(Kind::Device));
        assert_eq!(
            run(&s, c.client(m).get(&s, Property::VOLTAGE)),
            Err(Fault::Transport(Kind::Device).into())
        );
        assert_eq!(c.pump(&s, m), Ok(Step::Idle));
    });
}
fn request(opcode: u32, id: u32, value: u32) -> Vec<u8> {
    [32778, 1, opcode, 0, id, value]
        .iter()
        .flat_map(|v: &u32| v.to_le_bytes())
        .collect()
}
#[test]
fn notifications_latch_without_loss() {
    let s = sim();
    router(&s, &mut Model::default(), |c, m| {
        run(&s, c.client(m).enable_notifications(&s)).unwrap();
        assert!(m.firmware.subscribed);
        for n in 0..=u8::MAX {
            m.notify(n);
            m.notify(n);
        }
        while c.pump(&s, m).unwrap() != Step::Idle {}
        // The later OTG request replaced the earlier one.
        assert_eq!(c.events().iter().count(), 255);
        assert!(!c.events().contains(code::OTG_ON) && c.events().contains(code::OTG_OFF));
        assert!(c.events().take(code::PLUG) && !c.events().take(code::PLUG));
    });
}
#[test]
fn altmode_notices_and_acknowledgements() {
    let s = sim();
    router(&s, &mut Model::default(), |c, m| {
        run(&s, c.client(m).enable_altmode(&s)).unwrap();
        let mut p = [0; 16];
        (p[0], p[1], p[2], p[8]) = (2, 1, 3, 0xc4);
        m.post(Firmware::alt_notice(0xff01, p));
        p[8] = 0x44;
        m.post(Firmware::alt_notice(0xff01, p));
        p[0] = 4;
        m.post(Firmware::alt_notice(0xff01, p));
        assert_eq!(c.pump(&s, m), Ok(Step::Event));
        assert_eq!(c.pump(&s, m), Ok(Step::Event));
        assert_eq!(c.pump(&s, m), Ok(Step::Dropped));
        let n = c.take_altmode(2).unwrap().unwrap();
        assert_eq!(
            (n.svid, n.port(), n.orientation(), n.mux()),
            (0xff01, 2, 1, 3)
        );
        // The first interrupt was not lost to the second notice.
        assert_eq!((n.pins(), n.hpd(), n.irq()), (Some('D'), true, true));
        assert_eq!(c.take_altmode(2), Ok(None));
        assert_eq!(c.take_altmode(4), Err(Invalid::Port(4).into()));
        run(&s, c.client(m).ack_altmode(&s, 2)).unwrap();
        assert_eq!(m.firmware.altmode, [[0x10, 0], [0x11, 2]]);
        let r = run(&s, c.client(m).ack_altmode(&s, 4));
        assert_eq!(r, Err(Invalid::Port(4).into()));
    });
}
#[test]
fn ucsi_runs_over_both_mailbox_sizes() {
    for version in [Version::V1_2, Version::V2_0, Version::V2_1] {
        let s = sim();
        let mut cfg = ModelConfig::default();
        cfg.ucsi.version = version;
        cfg.ucsi.connectors[0].pdos = vec![0x0001_912c, 0x0002_d12c];
        router(&s, &mut Model::new(cfg), |c, m| {
            let mut early = c.client(m);
            let r = run(&s, early.command(&s, ucsi::Command::RESET));
            assert_eq!(r, Err(Invalid::State.into()));
            let mut opm = Opm::new(ucsi::Timeouts::LINUX);
            run(&s, opm.start(&mut c.client(m), &s)).unwrap();
            let n = m.firmware.connector(1, ucsi_model::attached(7)).unwrap();
            m.post(n);
            c.pump(&s, m).unwrap();
            assert!(c.ucsi_pending());
            let mut link = c.client(m);
            assert_eq!(run(&s, opm.poll(&mut link, &s)), Ok(Some(1)));
            assert_eq!(run(&s, opm.change(&mut link, &s, 1)).unwrap().request(), 7);
            let mut out = [0; 7];
            let f = opm.pdos(&mut link, &s, 1, true, PowerRole::Source, &mut out);
            assert_eq!(run(&s, f), Ok(2));
        });
    }
    let s = sim();
    let mut cfg = ModelConfig::default();
    cfg.ucsi.version = Version(0x500);
    router(&s, &mut Model::new(cfg), |c, m| {
        let mut b = [0; 2];
        let r = run(&s, c.client(m).read(&s, 0, &mut b));
        assert_eq!(r, Err(Unsupported::Ucsi(0x500).into()));
    });
}
#[test]
fn a_new_boot_revokes_the_controller() {
    let s = sim();
    router(&s, &mut Model::default(), |c, m| {
        run(&s, c.client(m).get(&s, Property::STATUS)).unwrap();
        m.notify(code::PLUG);
        c.pump(&s, m).unwrap();
        m.reboot();
        assert_eq!(c.pump(&s, m), Err(Error::Gone));
        assert_eq!(c.state(), State::Failed);
        assert!(c.events().is_empty());
        assert_eq!(
            run(&s, c.client(m).get(&s, Property::STATUS)),
            Err(Error::Gone)
        );
        c.start(&s).unwrap();
        run(&s, c.client(m).get(&s, Property::STATUS)).unwrap();
    });
}
#[test]
fn plain_writes_cannot_reach_a_power_path() {
    let s = sim();
    router(&s, &mut Model::default(), |c, m| {
        for p in [
            Property::ICL,
            Property::FCC,
            Property::USB_LIMIT,
            Property::PATH,
            Property::UFCS_VOLTAGE,
            Property::PPS_CURRENT,
            Property::CHARGING,
            Property::FLOAT_VOLTAGE,
            Property::STATUS,
        ] {
            let r = run(&s, c.client(m).write_hint(&s, p, 1));
            assert_eq!(r, Err(Invalid::Guarded(p.id).into()));
        }
        assert_eq!(m.firmware.writes, []);
        run(&s, c.client(m).write_hint(&s, Property::UI_SOC, 80)).unwrap();
        assert_eq!(m.firmware.writes, [(Property::UI_SOC, 80)]);
        let snap = run(&s, c.client(m).snapshot(&s)).unwrap();
        assert_eq!(
            (snap.temperature, snap.cell_uv, snap.soc),
            (253, 4_000_000, 5600)
        );
        run(&s, c.client(m).arm_ship_mode(&s)).unwrap();
        run(&s, c.client(m).announce_shutdown(&s)).unwrap();
        assert!(Charger::new(charge()).is_ok());
    });
}
proptest! {
    /// Arbitrary channel bytes never panic, answer a request or stop the channel.
    #[test]
    fn garbage_is_survivable(all in prop::collection::vec(prop::collection::vec(any::<u8>(), 0..600), 0..8)) {
        let s = sim();
        router(&s, &mut Model::default(), |c, m| {
            for b in all {
                m.post(b[..b.len().min(MAX_MESSAGE)].to_vec());
            }
            assert_eq!(run(&s, c.client(m).get(&s, Property::VOLTAGE)), Ok(4_000_000));
            assert_eq!(c.state(), State::Online);
        });
    }
}
