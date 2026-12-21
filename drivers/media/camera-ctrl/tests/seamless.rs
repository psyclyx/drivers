//! IMX858 live mode changes with a caller-owned mode delta.
mod common;

use camera_ctrl::{
    Chip, Error, Fault, Invalid, Register, Sensor, State, Unsupported, Width,
    sensor::{
        Imx858Output,
        seamless::{Phase, Role},
    },
};
use camera_ctrl_model::{Fault as ByteFault, sensor::Fault as Injection};
use common::{
    World, bring_up, delta, imx_setup, imx_table, paired, request, switch, target, world,
};
use hw::time::ms;
use i2c_model::SimI2c;

fn streaming() -> (World, SimI2c, Sensor) {
    let (h, mut b, mut s) = world(Chip::Imx858);
    h.run(async {
        s.start(&mut b, &h).await.unwrap();
        let table = imx_table(false);
        s.configure(&mut b, &h, imx_setup(&table, request().into()))
            .await
            .unwrap();
        s.stream_on(&mut b, &h).await.unwrap();
    });
    (h, b, s)
}

fn writes(b: &mut SimI2c) -> usize {
    target(b).registers().writes().len()
}

#[test]
fn one_hold_across_delta_and_exposures_then_clear_on_next_sof() {
    let (h, mut b, mut s) = streaming();
    let table = delta(true);
    let req = switch(&table, true);
    let final_settings = {
        let mut change = s.seamless(req).unwrap();
        assert_eq!(change.phase(), Phase::Ready);
        assert_eq!(change.extended_lines(), 1480);
        assert_eq!(change.pre_shutter(), 1216);
        h.run(change.extend(&mut b, &h, 1)).unwrap();
        assert_eq!(change.phase(), Phase::Extended);
        let prior = target(&mut b).frame().unwrap();
        assert_eq!(prior.lines, 1480);
        assert_eq!(prior.coarse, 990);
        assert!(prior.secondary.is_none());
        let mark = writes(&mut b);
        h.run(change.switch(&mut b, &h, 2)).unwrap();
        assert_eq!(change.phase(), Phase::Latching);
        let dev = target(&mut b);
        let ops = &dev.registers().writes()[mark..];
        assert_eq!(ops[..2], [(0x0104, 1), (0x3010, 2)]);
        assert_eq!(ops.iter().filter(|(reg, _)| *reg == 0x0104).count(), 2);
        assert_eq!(ops.last().copied(), Some((0x0104, 0)));
        assert_eq!(dev.registers().byte(0x3056), 1);
        let lines = u32::from_be_bytes(core::array::from_fn(|i| {
            dev.registers().byte(0x3058 + i as u32)
        }));
        assert_eq!(lines, change.pre_shutter());
        let live = dev.frame().unwrap();
        assert_eq!(live.lines, 1280);
        assert_eq!(live.coarse, 192);
        assert_eq!(live.secondary.unwrap().coarse, 40);
        h.run(change.complete(&mut b, &h, 3)).unwrap();
        assert_eq!(change.phase(), Phase::Complete);
        change.target()
    };
    assert_eq!(s.mode(), Some(req.mode));
    assert_eq!(s.applied(), Some(final_settings));
    assert_eq!(s.last_frame(), Some(3));
    assert!(
        s.imx858_outputs(0, Imx858Output::Short { vc: 1 }, false)
            .is_ok()
    );
    assert_eq!(target(&mut b).registers().byte(0x3010), 0);
    assert_eq!(target(&mut b).registers().byte(0x3056), 0);
    assert_eq!(s.state(), State::Streaming);
    assert_eq!(target(&mut b).violation(), None);
    let list = delta(false);
    let mut rev = s.seamless(switch(&list, false)).unwrap();
    assert_eq!(rev.extended_lines(), 2704);
    assert_eq!(rev.pre_shutter(), 0);
    h.run(rev.extend(&mut b, &h, 4)).unwrap();
    assert_eq!(target(&mut b).frame().unwrap().lines, 1352);
    h.run(rev.switch(&mut b, &h, 5)).unwrap();
    assert_eq!(target(&mut b).registers().byte(0x3056), 0);
    assert!(target(&mut b).frame().unwrap().secondary.is_none());
    h.run(rev.complete(&mut b, &h, 6)).unwrap();
    assert_eq!(s.controls(), Some(request()));
    h.run(s.update(&mut b, &h, 7, request())).unwrap();
    h.run(s.stop(&mut b, &h)).unwrap();
    assert_eq!(target(&mut b).violation(), None);
}

#[test]
fn synchronized_roles_and_long_shutter_cutoff() {
    let (_, _, mut s) = streaming();
    let list = delta(true);
    let mut req = switch(&list, true);
    req.role = Role::Master;
    assert_eq!(s.seamless(req).unwrap().pre_shutter(), 1266);
    req.role = Role::Slave;
    assert_eq!(s.seamless(req).unwrap().pre_shutter(), 1166);
    req.exposure = paired(1200, 80);
    assert_eq!(s.seamless(req).unwrap().pre_shutter(), 0);
    // An explicitly longer exposure period does not enlarge the
    // transition budget defined by the destination table.
    let normal = delta(false);
    let mut req = switch(&normal, false);
    let mut extended = request();
    extended.frame = 4000;
    extended.exposure = 480;
    req.exposure = extended.into();
    assert_eq!(s.seamless(req).unwrap().pre_shutter(), 0);
}

#[test]
fn bad_delta_or_link_rejected_before_extension() {
    let (h, mut b, mut s) = streaming();
    let mark = writes(&mut b);
    let list = delta(true);
    for i in 0..9 {
        let mut malformed = list;
        let mut req = switch(&list, true);
        match i {
            0 => malformed[0].value = 1800,
            1 => malformed[1].value = 32768,
            2 => malformed[2].value = 0,
            3 => req.mode.width -= 8,
            4 => req.mode.clock_hz += 1,
            5 => req.extra = ms(20000),
            6 => malformed[2].delay = ms(1),
            7 => req.exposure = paired(100, 200),
            _ => malformed[1] = malformed[0],
        }
        req.delta = &malformed;
        assert!(s.seamless(req).is_err(), "{i}");
    }
    for addr in [
        0x0100, 0x0104, 0x3010, 0x3056, 0x0300, 0x0112, 0x034c, 0x0343, 0x3190, 0x319a,
    ] {
        let mut invalid = list.to_vec();
        invalid.push(Register::new(addr, Width::U8).set(1));
        assert_eq!(
            s.seamless(switch(&invalid, true)).err(),
            Some(Invalid::Script(3).into())
        );
    }
    assert_eq!(writes(&mut b), mark);
    assert_eq!(s.state(), State::Streaming);
    h.run(s.stop(&mut b, &h)).unwrap();
    let (h, mut b, mut s) = bring_up(Chip::Imx471);
    h.run(s.stream_on(&mut b, &h)).unwrap();
    assert_eq!(
        s.seamless(switch(&list, true)).err(),
        Some(Unsupported::Control.into())
    );
}

#[test]
fn out_of_order_stale_and_wrapping_sofs_do_nothing() {
    let (h, mut b, mut s) = streaming();
    let list = delta(true);
    let mut change = s.seamless(switch(&list, true)).unwrap();
    let mark = writes(&mut b);
    assert_eq!(
        h.run(change.switch(&mut b, &h, 1)),
        Err(Invalid::State.into())
    );
    assert_eq!(
        h.run(change.extend(&mut b, &h, u64::MAX - 1)),
        Err(Invalid::Frame(u64::MAX - 1).into())
    );
    assert_eq!(writes(&mut b), mark);
    h.run(change.extend(&mut b, &h, 8)).unwrap();
    target(&mut b).frame().unwrap();
    assert_eq!(
        h.run(change.switch(&mut b, &h, 8)),
        Err(Invalid::Frame(8).into())
    );
    h.run(change.switch(&mut b, &h, 9)).unwrap();
    assert_eq!(
        h.run(change.complete(&mut b, &h, 9)),
        Err(Invalid::Frame(9).into())
    );
    assert_eq!(target(&mut b).registers().byte(0x3010), 2);
    target(&mut b).frame().unwrap();
    h.run(change.complete(&mut b, &h, 10)).unwrap();
    assert_eq!(s.last_frame(), Some(10));
}

#[test]
fn abandoned_hold_or_latch_requires_cleanup() {
    for live in [false, true] {
        let (h, mut b, mut s) = streaming();
        let list = delta(true);
        {
            let mut change = s.seamless(switch(&list, true)).unwrap();
            h.run(change.extend(&mut b, &h, 1)).unwrap();
            if live {
                target(&mut b).frame().unwrap();
                h.run(change.switch(&mut b, &h, 2)).unwrap();
            }
        }
        if live {
            assert_eq!(s.state(), State::Applying);
            assert_eq!(
                h.run(s.update(&mut b, &h, 3, request())),
                Err(Invalid::State.into())
            );
            h.run(s.start(&mut b, &h)).unwrap();
            assert_eq!(s.state(), State::Ready);
            assert_eq!(target(&mut b).registers().byte(0x3010), 0);
            assert_eq!(target(&mut b).registers().byte(0x3056), 0);
            assert!(!target(&mut b).streaming());
        } else {
            assert_eq!(s.controls().unwrap().frame, 1480);
            h.run(s.update(&mut b, &h, 2, request())).unwrap();
        }
        h.run(s.stop(&mut b, &h)).unwrap();
    }
}

#[test]
fn reject_unowned_live_stream_before_mode_or_exposure_writes() {
    let (h, mut b, mut s) = world(Chip::Imx858);
    target(&mut b).load(0, 5, &[27]);
    h.run(s.start(&mut b, &h)).unwrap();
    let mark = writes(&mut b);
    let table = imx_table(false);
    let setup = imx_setup(&table, request().into());
    assert!(matches!(
        h.run(s.configure(&mut b, &h, setup)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(writes(&mut b), mark);
    assert_eq!(s.applied(), None);
    assert_eq!(s.state(), State::Failed);
    target(&mut b).load(0, 5, &[255]);
    h.run(s.start(&mut b, &h)).unwrap();
    h.run(s.configure(&mut b, &h, setup)).unwrap();
    h.run(s.stop(&mut b, &h)).unwrap();
}

#[test]
fn stop_clears_one_shot_controls_before_waiting_for_counter() {
    let (h, mut b, mut s) = streaming();
    let list = delta(true);
    {
        let mut change = s.seamless(switch(&list, true)).unwrap();
        h.run(change.extend(&mut b, &h, 1)).unwrap();
        target(&mut b).frame().unwrap();
        h.run(change.switch(&mut b, &h, 2)).unwrap();
    }
    target(&mut b).inject(Injection::HoldStandby(true));
    let mark = writes(&mut b);
    assert!(matches!(
        h.run(s.stop(&mut b, &h)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(s.state(), State::Failed);
    assert_eq!(
        &target(&mut b).registers().writes()[mark..],
        &[(0x0100, 0), (0x3056, 0), (0x3010, 0)]
    );
    target(&mut b).inject(Injection::HoldStandby(false));
    h.run(s.stop(&mut b, &h)).unwrap();
    assert_eq!(s.state(), State::Stopped);
    assert_eq!(target(&mut b).registers().byte(5), 255);
    assert_eq!(target(&mut b).violation(), None);
}

#[test]
fn lost_live_setting_detected_during_readback() {
    let (h, mut b, mut s) = streaming();
    let list = delta(true);
    let mut change = s.seamless(switch(&list, true)).unwrap();
    h.run(change.extend(&mut b, &h, 1)).unwrap();
    target(&mut b).frame().unwrap();
    target(&mut b).inject(Injection::Bus(ByteFault::Discard(0x0342)));
    h.run(change.switch(&mut b, &h, 2)).unwrap();
    target(&mut b).frame().unwrap();
    assert!(matches!(
        h.run(change.complete(&mut b, &h, 3)),
        Err(Error::Device(Fault::Readback { offset: 0x0342, .. }))
    ));
    assert_eq!(change.phase(), Phase::Interrupted);
    assert_eq!(s.state(), State::Failed);
    h.run(s.stop(&mut b, &h)).unwrap();
}

#[test]
fn any_rejected_write_can_be_stopped_without_a_second_switch() {
    let list = delta(true);
    let mut count = 0;
    for reject in 0..64 {
        let (h, mut b, mut s) = streaming();
        let mut change = s.seamless(switch(&list, true)).unwrap();
        h.run(change.extend(&mut b, &h, 1)).unwrap();
        target(&mut b).frame().unwrap();
        target(&mut b).inject(Injection::Bus(ByteFault::RejectAfter(reject)));
        let result = h.run(async {
            change.switch(&mut b, &h, 2).await?;
            target(&mut b).frame().unwrap();
            change.complete(&mut b, &h, 3).await
        });
        if result.is_ok() {
            break;
        }
        count += 1;
        assert_eq!(change.phase(), Phase::Interrupted);
        h.run(s.stop(&mut b, &h)).unwrap();
        assert!(!target(&mut b).held());
        assert!(!target(&mut b).streaming());
        assert_eq!(target(&mut b).registers().byte(0x3010), 0);
        assert_eq!(target(&mut b).registers().byte(0x3056), 0);
    }
    assert_eq!(count, 31);
}

#[test]
fn lost_one_shot_clear_is_detected_and_retried_at_stop() {
    for (address, value) in [(0x3056, 1), (0x3010, 2)] {
        let (h, mut b, mut s) = streaming();
        let list = delta(true);
        let mut change = s.seamless(switch(&list, true)).unwrap();
        h.run(change.extend(&mut b, &h, 1)).unwrap();
        target(&mut b).frame().unwrap();
        h.run(change.switch(&mut b, &h, 2)).unwrap();
        target(&mut b).frame().unwrap();
        target(&mut b).inject(Injection::Bus(ByteFault::Discard(address)));
        assert!(matches!(
            h.run(change.complete(&mut b, &h, 3)),
            Err(Error::Device(Fault::Readback { offset, .. })) if offset == address
        ));
        assert_eq!(target(&mut b).registers().byte(address), value);
        h.run(s.stop(&mut b, &h)).unwrap();
        let dev = target(&mut b);
        assert_eq!(dev.registers().byte(0x3010), 0);
        assert_eq!(dev.registers().byte(0x3056), 0);
        assert!(!dev.streaming());
    }
}
