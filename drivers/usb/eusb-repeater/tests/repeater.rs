//! Supply handoff, detector status and calibration error recovery.
mod common;
use common::{ADDRESS, TUNES, bring_up, device, power, world};
use eusb_repeater::{Config, Controller, Error, Fault, Invalid, State, Tune, regs as r};
use eusb_repeater_model::Fault as F;
use hw::{Instant, time::ms};
use i2c::{Addr, ErrorKind};
use proptest::prelude::*;

#[test]
fn tune_order_and_detector() {
    let (h, mut b, mut c) = world();
    assert_eq!(c.ready_at(), None);
    assert_eq!(h.run(c.start(&mut b, &h)), Err(Invalid::State.into()));
    assert_eq!(b.transfers, 0);
    power(&h, &mut b, &mut c, true, true);
    assert_eq!(c.ready_at(), Some(Instant::ZERO + ms(3)));
    h.advance(ms(2));
    device(&mut b).set(r::U_TX_ADJUST_PORT1, 0xc4);
    h.run(c.start(&mut b, &h)).unwrap();
    assert_eq!(h.now(), Instant::ZERO + ms(3));
    assert_eq!(c.state(), State::Running);
    assert_eq!(device(&mut b).early(), 0);
    assert_eq!(
        device(&mut b).writes(),
        &[
            (r::I2C_GLOBAL_CONFIG, 1),
            (r::UART_PORT1, 0x23),
            (r::U_TX_ADJUST_PORT1, 0xdc),
            (r::U_TX_ADJUST_PORT1, 0xde),
            (r::E_HS_TX_PRE_EMPHASIS_P1, 0x35),
        ]
    );
    device(&mut b).set(r::BC_STATUS_1, 0xb5);
    let status = h.run(c.monitor(&mut b, &h)).unwrap();
    assert_eq!(status.charging, 0xb5);
    assert_eq!(status.mode, 0x23);
    assert_eq!(status.global, 1);
    assert_eq!(status.revision, device(&mut b).config().revision);
    assert_eq!(h.now(), Instant::ZERO + ms(3));
    h.run(c.stop(&mut b, &h)).unwrap();
    assert_eq!(device(&mut b).get(r::I2C_GLOBAL_CONFIG), 0x41);
    assert_eq!(c.state(), State::Disabled);
    let before = b.transfers;
    h.run(c.stop(&mut b, &h)).unwrap();
    assert_eq!(b.transfers, before);
}

#[test]
fn no_data_immediately_disables_after_ready() {
    let (h, mut b, mut c) = world();
    power(&h, &mut b, &mut c, true, false);
    assert_eq!(h.now(), Instant::ZERO + ms(3));
    assert_eq!(c.state(), State::Disabled);
    assert_eq!(device(&mut b).writes(), &[(r::I2C_GLOBAL_CONFIG, 0x41)]);
    h.run(c.start(&mut b, &h)).unwrap();
    power(&h, &mut b, &mut c, false, true);
    assert_eq!(c.state(), State::Off);
    assert_eq!(c.ready_at(), None);
    assert_eq!(h.run(c.monitor(&mut b, &h)), Err(Invalid::State.into()));
    assert_eq!(device(&mut b).early(), 0);
}

#[test]
fn sleep_power_bounce_retunes_only_the_last_epoch() {
    let (h, mut b, mut c) = world();
    bring_up(&h, &mut b, &mut c);
    let before = b.transfers;
    c.suspend();
    assert!(c.suspended());
    power(&h, &mut b, &mut c, false, false);
    power(&h, &mut b, &mut c, true, false);
    h.advance(ms(4));
    power(&h, &mut b, &mut c, false, false);
    power(&h, &mut b, &mut c, true, true);
    assert_eq!(h.run(c.start(&mut b, &h)), Err(Invalid::State.into()));
    assert_eq!(b.transfers, before);
    h.run(c.resume(&mut b, &h)).unwrap();
    assert_eq!(h.now(), Instant::ZERO + ms(10));
    assert!(!c.suspended());
    assert_eq!(c.state(), State::Running);
    assert_eq!(device(&mut b).early(), 0);
    assert_eq!(device(&mut b).get(r::E_HS_TX_PRE_EMPHASIS_P1), 0x35);
    let before = b.transfers;
    c.suspend();
    h.run(c.resume(&mut b, &h)).unwrap();
    assert_eq!(b.transfers, before);
    c.suspend();
    power(&h, &mut b, &mut c, true, false);
    h.run(c.resume(&mut b, &h)).unwrap();
    assert_eq!(c.state(), State::Disabled);
    assert_eq!(device(&mut b).early(), 0);
}

#[test]
fn transient_errors_replay_the_operation() {
    let (h, mut b, mut c) = world();
    power(&h, &mut b, &mut c, true, true);
    b.inject(i2c_model::Fault::Fail {
        kind: ErrorKind::ArbitrationLost,
        times: 2,
    });
    h.run(c.start(&mut b, &h)).unwrap();
    assert_eq!(h.now(), Instant::ZERO + ms(5));
    assert_eq!(device(&mut b).writes().len(), TUNES.len() + 1);
    b.inject(i2c_model::Fault::Fail {
        kind: ErrorKind::Timeout,
        times: 3,
    });
    assert_eq!(
        h.run(c.monitor(&mut b, &h)),
        Err(Fault::Bus(ErrorKind::Timeout).into())
    );
    assert_eq!(h.now(), Instant::ZERO + ms(7));
}

#[test]
fn nack_after_partial_tune_rolls_back_to_disabled() {
    let (h, mut b, mut c) = world();
    power(&h, &mut b, &mut c, true, true);
    device(&mut b).inject(F::Nak(r::U_TX_ADJUST_PORT1));
    assert_eq!(
        h.run(c.start(&mut b, &h)),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert_eq!(h.now(), Instant::ZERO + ms(5));
    assert_eq!(c.state(), State::Disabled);
    assert_eq!(device(&mut b).get(r::I2C_GLOBAL_CONFIG), 0x41);
    device(&mut b).clear();
    h.run(c.start(&mut b, &h)).unwrap();
    assert_eq!(c.state(), State::Running);
}

#[test]
fn ack_without_latch_is_caught() {
    let (h, mut b, mut c) = world();
    power(&h, &mut b, &mut c, true, true);
    let reg = r::E_HS_TX_PRE_EMPHASIS_P1;
    device(&mut b).inject(F::Ignore(reg));
    assert_eq!(
        h.run(c.start(&mut b, &h)),
        Err(Fault::Readback {
            reg,
            wanted: 0x35,
            got: 0
        }
        .into())
    );
    assert_eq!(c.state(), State::Disabled);
    assert_eq!(device(&mut b).get(r::I2C_GLOBAL_CONFIG), 0x41);
}

#[test]
fn failed_disable_is_retryable() {
    let (h, mut b, mut c) = world();
    bring_up(&h, &mut b, &mut c);
    device(&mut b).inject(F::Ignore(r::I2C_GLOBAL_CONFIG));
    assert!(matches!(
        h.run(c.stop(&mut b, &h)),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    assert_eq!(c.state(), State::Failed);
    device(&mut b).clear();
    h.run(c.stop(&mut b, &h)).unwrap();
    assert_eq!(c.state(), State::Disabled);
}

#[test]
fn distinguish_removed_adapter_and_target() {
    let (h, mut b, mut c) = world();
    power(&h, &mut b, &mut c, true, true);
    device(&mut b).vanish();
    assert_eq!(
        h.run(c.monitor(&mut b, &h)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    assert_eq!(b.transfers, 3);
    b.vanish();
    assert_eq!(h.run(c.start(&mut b, &h)), Err(Error::Gone));
    assert_eq!(b.transfers, 4);
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn validate_up_front() {
    for addr in [Addr::new(0), Addr::ten(0x199).unwrap()] {
        assert_eq!(
            Controller::new(Config::new(addr, TUNES)).err(),
            Some(Invalid::Address.into())
        );
    }
    for t in [
        Tune::byte(r::I2C_GLOBAL_CONFIG, 0),
        Tune {
            shift: 7,
            ..TUNES[1]
        },
        Tune {
            mask: 0,
            ..TUNES[1]
        },
        Tune {
            value: 8,
            ..TUNES[1]
        },
    ] {
        assert_eq!(
            Controller::new(Config::new(ADDRESS, &[TUNES[0], t])).err(),
            Some(Invalid::Tune(t.reg).into())
        );
    }
}

proptest! {
    #[test]
    fn validate_and_pack_fields(shift in 0u8..=10, mask in any::<u8>(), value in any::<u8>(), old in any::<u8>()){
        let tune=Tune{reg:r::U_TX_ADJUST_PORT1,shift,mask,value};
        let field=u32::from(mask)<<shift;
        let new=tune.apply(old);
        prop_assert_eq!(new.is_some(),field>0 && field<=255 && value & !mask==0);
        if let Some(v)=new {
            prop_assert_eq!(u32::from(v^old)&!field,0);
            prop_assert_eq!((v>>shift)&mask,value);
        }
    }
    #[test]
    fn exact_power_interval(elapsed in 0u64..15){
        let (h,mut b,mut c)=world();
        power(&h,&mut b,&mut c,true,true);
        h.advance(ms(elapsed));
        h.run(c.ready(&h)).unwrap();
        prop_assert_eq!(h.now(),Instant::ZERO+ms(elapsed.max(3)));
        prop_assert_eq!(b.transfers,0);
    }
}
