//! Bring up a three-trio receiver, then a paired GS route with synthetic tuning.
use csi2::{Lanes, Link, Phy};
use exynos_csiphy::{
    Channel, Companion, Config, Controller, Profile, Settle, TrioSetup, TrioTuning, Trios,
};
use exynos_csiphy_model::{BIAS, ModelConfig, PhyModel, STRIDE, SYSREG, TrioRole};
use hw::{Window, time::us};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(PhyModel::new(ModelConfig::default()), DMA_BASE);
    let profile = Profile::Dc80;
    let ch = Channel::contiguous(profile, s.mmio(), Some(5));
    let mut votes = Vec::new();
    let mut c = Controller::new(
        [ch],
        Window::new(s.mmio(), BIAS),
        Window::new(s.mmio(), SYSREG),
        |on| {
            votes.push(on);
            Ok(())
        },
        Config::default(),
    )
    .unwrap();
    let link = Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 2_400_000_000).unwrap();
    s.run(c.start(&s, 0, link, Settle::Lpe4)).unwrap();
    s.with_device(|m, cx| assert!(m.ready(cx.now(), 0, profile, link, Some(5))));
    c.stop(&s, 0).unwrap();
    assert_eq!(votes, [true, false]);
    paired(link);
    println!("exynos-csiphy enabled direct and paired trios and balanced isolation votes");
}

fn paired(link: Link) {
    let cfg = ModelConfig::default();
    let s = Sim::new(PhyModel::new(cfg), DMA_BASE);
    let mut c = Trios::new(
        [
            (Window::new(s.mmio(), 0), 3),
            (Window::new(s.mmio(), STRIDE), 7),
        ],
        Window::new(s.mmio(), BIAS),
        Window::new(s.mmio(), SYSREG),
        |_| Ok(()),
        [9, 8, 7, 6, 5, 4],
    )
    .unwrap();
    let tuning = TrioTuning {
        general: 0x122,
        analog: [1, 2, 3, 4, 5, 6, 7, 8],
        timing: [14, 42],
        framing: [11, 12, 13],
        recovery: 15,
    };
    let setup = TrioSetup {
        clock: 0x404,
        tuning,
        companion: Some(Companion {
            port: 1,
            tuning: TrioTuning {
                general: 0x145,
                ..tuning
            },
            settle: us(350),
        }),
    };
    c.prepare(&s, 0, link, &setup).unwrap();
    c.enable_pair(&s, 0).unwrap();
    s.run(c.lock(&s, 0)).unwrap();
    c.enable(&s, 0).unwrap();
    s.advance(cfg.settle);
    s.with_device(|m, cx| {
        assert!(m.trio_ready(cx.now(), 0, 3, TrioRole::Primary));
        assert!(m.trio_ready(cx.now(), 1, 7, TrioRole::Companion));
    });
    s.run(c.stop(&s, 0)).unwrap();
    assert_eq!(c.active(), 0);
}
