//! Schedule a synthetic sensor frame and service the selected channel.
use csi2::{Lanes, Link, PacketId, Phy, Raw};
use exynos_csis::{Config, Controller, Revision, Stream};
use exynos_csis_model::{CsisModel, Frame, ModelConfig};
use hw::time::us;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let l = Link::new(Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 1_000_000_000).unwrap();
    let id = PacketId::new(12, Raw::Bits12.dt()).unwrap();
    let cfg = Config::new(Revision::V80, l)
        .output(2, Stream::new(id, 160, 120))
        .unwrap();
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, cx| {
        m.schedule(
            cx,
            us(500),
            Frame {
                id,
                width: 160,
                height: 120,
            },
        );
    });
    let irq = s.run(c.wait_frame(&s, 2)).unwrap();
    assert_eq!(irq.end, 4);
    assert_eq!(c.frame_count(&s, 2), Ok(1));
    s.run(c.stop(&s)).unwrap();
    println!("exynos-csis received VC 12 RAW12 on output 2");
}
