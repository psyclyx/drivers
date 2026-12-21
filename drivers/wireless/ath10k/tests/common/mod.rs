//! Synthetic SNOC transport fixtures.
#![allow(dead_code, unreachable_pub)]
use ath10k::{Config, Controller, Depths, Engine, Profile, Timeouts, ce::Buffers, target};
use ath10k_model::{Model, ModelConfig};
use hw::{Bound, BusAddr, time::us};
use sim::{Sim, SimDma, SimMmio};

pub type S = Sim<Model>;
pub type D = SimDma<Model>;
pub type C = Controller<SimMmio<Model>, D>;
// Exercise the high address fields and
// all three bits available in the bus mask.
pub const BASE: BusAddr = BusAddr(0x7_0100_0000);
pub const DEPTHS: Depths = Depths([4; target::HOST]);
pub fn fast() -> Timeouts {
    let t = Bound::new(us(100), us(5));
    Timeouts {
        ready: t,
        connect: t,
        submit: t,
        firmware: t,
        version: t,
        operation: t,
        barrier: t,
        suspend: t,
        drain: t,
    }
}
pub fn config() -> Config {
    Config {
        depths: DEPTHS,
        timeouts: fast(),
        ..Config::LINUX
    }
}
pub fn alloc(s: &S, depths: Depths) -> Buffers<D> {
    Buffers {
        pipes: Engine::ALL.map(|id| s.alloc(depths.bytes(id), 64)),
        indices: s.alloc(target::INDEX_BYTES, 64),
    }
}
pub fn world_with(model: ModelConfig, cfg: &Config) -> (S, C) {
    profile_world(model, cfg, Profile::Ath10k)
}
pub fn profile_world(model: ModelConfig, cfg: &Config, profile: Profile) -> (S, C) {
    let s = Sim::new(Model::new(model), BASE);
    let c = Controller::with_profile(s.mmio(), alloc(&s, cfg.depths), *cfg, profile).unwrap();
    (s, c)
}
pub fn world() -> (S, C) {
    world_with(ModelConfig::default(), &config())
}
pub fn bring_up(s: &S, c: &mut C) {
    c.configure(s).unwrap();
    s.run(c.start_htc(s, &mut [0; target::FRAME])).unwrap();
}

pub type Plane = ath10k::htt::Data<D, 2>;
pub const SETTINGS: ath10k::htt::Config = ath10k::htt::Config {
    tx: 70,
    rx: ath10k::htt::Layout {
        entries: 128,
        fill: 8,
        reorder: ath10k::htt::Reorder::Firmware,
    },
    aggregation: ath10k::htt::Aggregation::LINUX,
};
pub fn firmware() -> ModelConfig {
    ModelConfig {
        loopback: false,
        ..ModelConfig::default()
    }
}
pub fn data(s: &S, cfg: ath10k::htt::Config) -> Plane {
    profile_data(s, cfg, Profile::Ath10k)
}
pub fn profile_data(s: &S, cfg: ath10k::htt::Config, profile: Profile) -> Plane {
    let b = ath10k::htt::Buffers {
        bank: s.alloc(cfg.tx_bytes(), 64),
        pool: s.alloc(cfg.rx.bytes_for(profile), 64),
        index: s.alloc(4, 64),
    };
    Plane::with_profile(b, cfg, profile).unwrap()
}
pub fn data_world(cfg: ath10k::htt::Config) -> (S, C, Plane) {
    profile_data_world(cfg, Profile::Ath10k)
}
pub fn profile_data_world(cfg: ath10k::htt::Config, profile: Profile) -> (S, C, Plane) {
    let (s, mut c) = profile_world(firmware(), &config(), profile);
    bring_up(&s, &mut c);
    let mut io = profile_data(&s, cfg, profile);
    s.run(c.start_htt(&s, &mut io, &mut [0; target::FRAME], |_| Ok(())))
        .unwrap();
    (s, c, io)
}
pub fn assert_clean(s: &S) {
    s.with_device(|m, _| assert_eq!(m.violations(), [] as [&str; 0]));
}

pub type Fw = ath10k::wmi::Firmware<D>;

pub struct Scratch {
    pub tx: [u8; target::FRAME],
    pub rx: [u8; target::FRAME],
}
impl Scratch {
    pub const fn new() -> Self {
        Self {
            tx: [0; target::FRAME],
            rx: [0; target::FRAME],
        }
    }
    pub fn workspace(&mut self) -> ath10k::wmi::Workspace<'_> {
        ath10k::wmi::Workspace {
            tx: &mut self.tx,
            rx: &mut self.rx,
        }
    }
}
pub fn full_world() -> (S, C, Fw, Plane) {
    full_world_with(ModelConfig::firmware())
}
fn full_world_with(cfg: ModelConfig) -> (S, C, Fw, Plane) {
    let (s, c) = world_with(cfg, &config());
    let fw = Fw::new(s.alloc(1024, 64), ath10k::htt::Format::Native);
    let plane = data(&s, SETTINGS);
    (s, c, fw, plane)
}

pub fn operational() -> (S, C, Fw, Plane) {
    operational_with(ModelConfig::firmware())
}
pub fn operational_with(cfg: ModelConfig) -> (S, C, Fw, Plane) {
    let (s, mut c, mut fw, mut plane) = full_world_with(cfg);
    s.run(c.start(
        &s,
        &mut fw,
        &mut plane,
        &mut Scratch::new().workspace(),
        |_| Ok(()),
    ))
    .unwrap();
    assert_clean(&s);
    (s, c, fw, plane)
}
pub const WDI: ath10k::wdi::Config = ath10k::wdi::Config {
    tx_entries: 4,
    ce_entries: 8,
    ..ath10k::wdi::Config::LINUX
};
pub const BELLS: ath10k::wdi::Doorbells = ath10k::wdi::Doorbells {
    tx: BusAddr(0x6_0000_c000),
    rx: BusAddr(0x6_0000_c100),
};
pub fn wdi_buffers(s: &S) -> ath10k::wdi::Buffers<D> {
    use ath10k::wdi::{Buffers, INDICES, SLOT};
    let l = WDI.layout(SETTINGS).unwrap();
    Buffers {
        tx: s.alloc(l.tx, l.tx as u64),
        ce: s.alloc(l.ce, l.ce as u64),
        rx: s.alloc(l.rx, l.rx as u64),
        returns: s.alloc(l.returns, l.returns as u64),
        indices: s.alloc(INDICES, 64),
        pool: s.alloc(l.pool, SLOT as u64),
    }
}
pub fn prepared(s: &S, data: &Plane) -> ath10k::wdi::Offload<D> {
    let mut w = ath10k::wdi::Offload::new(wdi_buffers(s), WDI, data).unwrap();
    w.prepare(s).unwrap();
    w
}
