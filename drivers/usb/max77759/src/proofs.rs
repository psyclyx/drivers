use crate::{Orientation, pd, wire};
use usb_pd::Completion;
#[kani::proof]
fn threshold() {
    let mv = kani::any();
    if let Ok(v) = wire::threshold(mv) {
        assert!(v <= 0x3ff);
        assert_eq!(v * 25, mv);
    }
    if let Ok(v) = wire::disconnect(Some(mv), kani::any(), kani::any()) {
        assert!(wire::threshold(v).is_ok());
    }
}
#[kani::proof]
fn inactive_pin() {
    let role = kani::any();
    let status = kani::any();
    let cc2 = kani::any();
    let line = if cc2 {
        Orientation::Cc2
    } else {
        Orientation::Cc1
    };
    if let Ok(v) = wire::oriented(role, status, line) {
        assert_eq!(v & 0x40, 0);
        assert_eq!(v & 0x30, role & 0x30);
        assert_eq!(if cc2 { v & 3 } else { (v >> 2) & 3 }, 3);
        assert_eq!(status & 0x20, 0);
    }
}
#[kani::proof]
fn reset_wins() {
    let alert = kani::any::<u16>();
    if alert & 8 != 0 {
        assert_eq!(pd::completion(alert), Some(Completion::Discarded));
    } else if alert & 0x40 != 0 {
        assert_eq!(pd::completion(alert), Some(Completion::Sent));
    }
}
#[kani::proof]
fn boost_trip() {
    use crate::boost::{Config, State};
    use hw::time::Instant;
    let now = Instant::from_nanos(kani::any());
    let at = Instant::from_nanos(kani::any());
    let cfg = Config::linux(kani::any());
    let mv = kani::any();
    let sample = Some(mv);
    let next = State::Recheck(at).sample(cfg, now, sample);
    if mv > cfg.clear_mv {
        assert_eq!(next, State::Clearing(mv));
        assert!(next.blocked());
    } else if now < at {
        assert_eq!(next, State::Recheck(at));
    } else {
        assert_eq!(next, State::Armed);
    }
    let held = if kani::any() {
        State::Clearing(mv)
    } else {
        State::Tripped(mv)
    };
    assert_eq!(held.sample(cfg, now, kani::any()), held);
}
#[kani::proof]
fn converter() {
    let value = kani::any();
    let sar = crate::connector::resistance(true, value);
    let flash = crate::connector::resistance(false, value);
    assert_eq!(sar, u16::from(value) * 49 / 10);
    assert_eq!(flash, 25 * (12 + u16::from(value)));
}

#[kani::proof]
fn companion_response() {
    use crate::connector::Channels;
    let data: [u8; 5] = kani::any();
    let channels = if kani::any() {
        Channels::All
    } else {
        Channels::SbuOnly
    };
    if crate::maxq::Response::parse(data, channels).is_ok() {
        assert_eq!(data[0], 0x85);
        assert_eq!(data[1], channels as u8);
        assert!(data[2] < 4);
    }
}
#[kani::proof]
fn data_current_ceiling() {
    use crate::{
        Rp,
        charging::{Config, Detector, Enumeration},
    };
    let mut detector = Detector::new(Config::LINUX);
    detector.enumeration(Enumeration::Configured(kani::any()));
    let max = kani::any();
    let rp = match kani::any::<u8>() {
        0 => Rp::Default,
        1 => Rp::A1_5,
        _ => Rp::A3,
    };
    assert!(detector.ceiling(rp, max) <= max);
}
#[kani::proof]
fn aux_configuration() {
    use crate::{
        Sbu,
        aux::{Config, Mux},
    };
    let first = kani::any::<u8>();
    let second = kani::any::<u8>();
    let level = kani::any();
    let cfg = Config {
        enable: Some(gpio::Line {
            pin: first,
            active_low: kani::any(),
        }),
        select: Some(gpio::Line {
            pin: second,
            active_low: kani::any(),
        }),
        level,
    };
    assert_eq!(Mux::new(cfg).is_ok(), level != 0 && first != second);
    let cc2 = kani::any();
    let crossbar = kani::any();
    let bits = Sbu::DisplayPort(if cc2 {
        Orientation::Cc2
    } else {
        Orientation::Cc1
    })
    .bits(crossbar);
    assert_ne!(bits, Sbu::Open.bits(crossbar));
    assert_ne!(bits, Sbu::Uart.bits(crossbar));
    assert_eq!(bits & 0x80 != 0, crossbar);
    assert_eq!(bits & 0x40 != 0, crossbar && cc2);
}
