//! Synthetic USB/DP PHY test fixture.
#![allow(dead_code, unreachable_pub)]
use dp::{Lanes, Link, Rate, alt::Pin};
use exynos_usbdrd::{
    Ack, Boot, Config, Controller, Display, EusbTune, Reference, Revision, Timeouts, UsbTune, Wake,
    Word,
};
use exynos_usbdrd_model::{ModelConfig, PhyModel, resources, windows};
use hw::{Bound, Window, time::us};
use sim::{DMA_BASE, Sim, SimMmio};
use usb_pd::typec::Orientation;
pub type S = Sim<PhyModel>;
pub type Phy = Controller<'static, Window<SimMmio<PhyModel>>>;
pub const EUSB: &[EusbTune] = &[
    EusbTune::Pair(0x8201, 0x10),
    EusbTune::HsVref(5),
    EusbTune::Rise(3),
    EusbTune::Receive(5),
];
pub const USB: &[UsbTune] = &[
    UsbTune::Pre1(1),
    UsbTune::Main1(40),
    UsbTune::Post1(7),
    UsbTune::Pre2(3),
    UsbTune::Main2(37),
    UsbTune::Post2(2),
    UsbTune::Swing(4),
    UsbTune::Attenuation(3),
    UsbTune::Gain(7),
    UsbTune::Boost(12),
    UsbTune::RxTerm(2),
    UsbTune::TxTerm(3),
    UsbTune::Detect(777),
];
pub const PATCH: &[Word] = &[
    Word {
        address: 0x8812,
        data: 0x7654,
    },
    Word {
        address: 0x8813,
        data: 0x4321,
    },
];
pub const WAKE: Wake = Wake {
    hs: true,
    u3: Some(true),
};
pub const DP: Display = Display {
    pin: Pin::D,
    link: Link {
        spread: true,
        ..Link::new(Rate::Hbr2, Lanes::Two)
    },
    boost: true,
};
pub fn fast() -> Timeouts {
    let b = Bound::new(us(100), us(5));
    Timeouts {
        sram: b,
        rx: Bound::new(us(300), us(20)),
        crossbar: b,
        display: b,
        tx: b,
        retention: b,
        wake: b,
        ..Timeouts::LINUX
    }
}
pub fn config() -> Config<'static> {
    Config {
        timeouts: fast(),
        eusb: EUSB,
        usb: USB,
        ..Config::new(
            Revision::V701,
            Reference::Mhz19_2,
            Boot::Ram {
                patch: PATCH,
                ack: Ack::Posted,
            },
        )
    }
}
pub fn world_with(cfg: &Config<'static>, model: ModelConfig) -> (S, Phy) {
    let sim = Sim::new(PhyModel::new(model), DMA_BASE);
    let phy = Controller::new(windows(sim.mmio()), *cfg).unwrap();
    (sim, phy)
}
pub fn world() -> (S, Phy) {
    world_with(&config(), ModelConfig::default())
}
pub fn bring_up(s: &S, c: &mut Phy) {
    s.run(c.start(s, Orientation::Cc1, true, &mut resources(s)))
        .unwrap();
}
pub fn check_stop(s: &S, c: &mut Phy) {
    s.run(c.stop(s, &mut resources(s))).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
}
