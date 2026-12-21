//! WLFW QMI handoff through ICNSS to the SNOC driver and back.
mod common;
#[path = "stack/restart.rs"]
mod restart;
use ath10k::{
    target,
    wmi::{Request, Sleep},
};
use common::*;
use qcom_icnss::{Boot, Config, Controller, Msa, Permissions, Plan};
use qcom_icnss_model::{Model, Platform, WLAN};
use qmi::wlfw::{Direction, MAX_MESSAGE, Mode};

#[test]
fn remote_service_handoff() {
    handoff(false);
}

#[test]
fn crash_after_wake_uses_isolation_instead_of_remote_control() {
    handoff(true);
}

fn handoff(crash: bool) {
    let (s, mut c, mut fw, mut plane) = full_world();
    let mut tx = [0; MAX_MESSAGE];
    let mut rx = [0; MAX_MESSAGE];
    let msa = Msa {
        base: 0x1_4000_0000,
        size: 0x1_0000,
        permissions: Permissions::Assign(4096),
    };
    let cfg = Config::icnss(msa, Plan::EXTERNAL);
    let mut power = Platform::default();
    let mut remote = Model::default();
    let mut service = Controller::<4>::new(&mut tx, &mut rx, cfg).unwrap();
    let mut scratch = Scratch::new();
    s.run(async {
        let mut action = async |r, on| power.change(r, on);
        service
            .start(&mut remote, &s, WLAN, &mut action)
            .await
            .unwrap();
        assert_eq!(
            service
                .wait_ready(&mut remote, &s, &mut action)
                .await
                .unwrap(),
            Boot::Ready
        );
        let target = target::configuration();
        service
            .enable(&mut remote, &s, &mut action, &target, Mode::Mission)
            .await
            .unwrap();
        assert_eq!(remote.pipes, target.engines);
        assert_eq!(remote.routes, target.routes);
        assert_eq!(remote.shadow, target.shadow.unwrap());
        assert_eq!(remote.pipes[7].direction, Direction::HostOnly);
        assert_eq!(remote.pipes[4].max_bytes, 256);
        assert_eq!(remote.pipes[4].flags, 8);
        assert_eq!(remote.routes.last().unwrap().service, 0);
        assert_eq!(remote.mode, Mode::Mission);
        let mut io = scratch.workspace();
        c.start(&s, &mut fw, &mut plane, &mut io, |_| Ok(()))
            .await
            .unwrap();
        let mut owner = fw.management().unwrap();
        owner
            .issue(&mut c, &s, Request::Echo(0x42), &mut io, |_| Ok(()))
            .await
            .unwrap();
        owner
            .suspend(&mut c, &s, Sleep::Wireless, &plane, &mut io, |_| Ok(()))
            .await
            .unwrap();
        assert!(!c.wake_pending(&s).unwrap());
        service.suspend(&mut remote, &s).await.unwrap();
        service.resume(&mut remote, &s).await.unwrap();
        assert!(
            owner
                .resume(&mut c, &s, &mut io, |_| Ok(()))
                .await
                .unwrap()
                .is_some()
        );
        if crash {
            let pins = service.irq_handle(4, 32).unwrap();
            let irq = pins.decode(36);
            assert!(service.on_irq(&s, irq));
            s.with_device(|m, _| m.vanish());
            s.clear_trace();
            c.removed(&s);
            assert_eq!(c.quiesce(&s), Err(ath10k::Error::Gone));
            assert_eq!(
                service.stop(&mut remote, &s, &mut action).await,
                Err(qcom_icnss::Error::Gone)
            );
            assert_eq!(s.trace().len(), 0);
            assert_eq!(service.assignments(), 2);
            assert_eq!(remote.mode, Mode::Mission);
            s.with_device(|m, _| m.reset());
        } else {
            owner
                .suspend(&mut c, &s, Sleep::Target(true), &plane, &mut io, |_| Ok(()))
                .await
                .unwrap();
            c.quiesce(&s).unwrap();
            service.stop(&mut remote, &s, &mut action).await.unwrap();
            assert_eq!(remote.mode, Mode::Off);
        }
        service.after_reset(&s, &mut action).await.unwrap();
        c.after_reset(&s);
        fw.after_reset();
        plane.after_reset(|_| panic!());
        owner.after_reset(|_| panic!());
    });
    assert_eq!(power.held, []);
    assert_clean(&s);
}
