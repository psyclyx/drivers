//! Synthetic dual-role controller and wrapper.
#![allow(dead_code, unreachable_pub)]
use dwc3_msm::{
    Config, Controller, Link, Orientation, Quirks, Revision, Role, Route, Session, Suspend,
    Timeouts, Wake,
    gsi::{self, Buffers, Channel, Layout},
};
use dwc3_msm_model::{ModelConfig, MsmModel, resources};
use hw::{Bound, BusAddr, Segment, time::us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<MsmModel>;
pub type C = Controller<SimMmio<MsmModel>>;
pub const HOST: Session = Session {
    role: Role::Host,
    route: Route::Usb3(Orientation::Normal),
};
pub const GADGET: Session = Session {
    role: Role::Device,
    route: Route::Split(Orientation::Reverse),
};
pub const SLEEP: Suspend = Suspend {
    link: Link::Super,
    usb2: Wake::Phy,
    usb3: Wake::Phy,
};
pub const LAYOUT: Layout = Layout {
    control: 0x300,
    doorbell_lo: 0x380,
    doorbell_hi: 0x400,
    ring_lo: 0x480,
    ring_hi: 0x500,
    status: 0x580,
};
pub fn fast() -> Timeouts {
    let limit = Bound::new(us(50), us(5));
    Timeouts {
        p3: limit,
        l2: limit,
        gsi_idle: limit,
        ..Timeouts::LINUX
    }
}
pub fn config() -> Config {
    Config {
        revision: Revision::Usb31A170,
        quirks: Quirks::DIS_U3_SUSPHY,
        dbm: true,
        timeouts: fast(),
    }
}
pub fn model() -> ModelConfig {
    ModelConfig {
        gsi: Some(LAYOUT),
        ..ModelConfig::default()
    }
}
pub fn world_with(cfg: Config, m: ModelConfig) -> (S, C) {
    let s = Sim::new(MsmModel::new(m), DMA_BASE);
    let ctrl = Controller::new(s.mmio(), cfg);
    (s, ctrl)
}
pub fn world() -> (S, C) {
    world_with(config(), model())
}
pub fn bring_up(s: &S, c: &mut C, session: Session) {
    s.run(c.start(s, &mut resources(s), session)).unwrap();
}
pub fn clean(s: &S, c: &mut C) {
    s.run(c.stop(s, &mut resources(s))).unwrap();
    s.with_device(|m, _| {
        assert!(m.violations().is_empty(), "{:?}", m.violations());
        assert_eq!(m.held(), []);
    });
}
pub fn gsi_cfg() -> gsi::Config {
    gsi::Config {
        layout: LAYOUT,
        core: BusAddr(0x2_0000_0000),
        dummy: BusAddr(0x4_f000),
        timeouts: fast(),
    }
}
pub fn buffers(s: &S) -> Buffers<SimDma<MsmModel>> {
    Buffers {
        events: s.alloc(64, 64),
        trbs: s.alloc(256, 256),
    }
}
pub fn channel(index: u8) -> Channel {
    Channel {
        interrupt: index,
        endpoint: 1 + index,
        buffers: 4,
        kib: 2,
        payload: Segment::new(BusAddr(0x7_0000_0000 + u64::from(index) * 0x10000), 8192),
    }
}
