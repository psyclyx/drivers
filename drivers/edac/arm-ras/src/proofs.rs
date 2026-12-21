//! Register layout and hotplug invariants.
use crate::{
    regs::Status,
    routes::Route,
    wire::{Ack, Config, Kryo, Unit, decode},
};
#[kani::proof]
fn target() {
    let eligible: u64 = kani::any();
    let r = Route {
        irq: 0,
        eligible,
        enable: false,
    };
    if let Some(cpu) = r.target(kani::any()) {
        assert!(cpu < 64 && eligible & (1 << cpu) != 0);
    } else {
        assert!(eligible == 0);
    }
}
#[kani::proof]
fn private() {
    let cfg = Config::Kryo {
        cpu: Kryo::Silver,
        shared: false,
    };
    let raw: u64 = kani::any();
    let d = decode(cfg, 0, Status(kani::any()), raw);
    assert_eq!(d.way.unwrap(), ((raw >> 30) & 3) as u8);
    assert_eq!(d.ack, Ack::Status);
    assert!((d.unit == Unit::L2) == (raw & 14 == 2));
}
#[kani::proof]
fn shared() {
    let status: u64 = kani::any();
    let cfg = Config::Kryo {
        cpu: Kryo::Gold,
        shared: true,
    };
    let raw: u64 = kani::any();
    let d = decode(cfg, 1, Status(status), raw);
    assert!((d.ack == Ack::Status) == (raw & 14 == 4 && status & 255 != 18));
    assert!((d.unit == Unit::L3) == (raw & 14 == 4));
}

#[kani::proof]
fn external() {
    let status = Status(kani::any());
    let decoded = decode(Config::Exynos(crate::Order::DsuCore), 0, status, 0);
    let record = crate::Report {
        index: 0,
        status,
        address: None,
        misc: None,
        misc1: None,
        decoded,
    };
    if let Some(word) = record.clear() {
        assert!(status.0 & 255 != 0);
        assert!(word & 65535 == 0);
        assert!(Status(word).get(Status::CE) == 3);
        assert!(Status(word).get(Status::UET) == 3);
        assert!((word ^ status.0) & !0x0330_ffff == 0);
    } else {
        assert!(status.0 & 255 == 0);
    }
}
