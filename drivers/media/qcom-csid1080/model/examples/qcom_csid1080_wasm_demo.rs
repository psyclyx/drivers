//! Two raw streams of a staggered exposure through the full decoder.
use csi2::{Lanes, PacketId, Phy, Raw};
use hw::time::us;
use qcom_csid1080::{Config, Controller, Path, Source, Stream, Variant};
use qcom_csid1080_model::{Csid1080Model, Frame};
use sim::{DMA_BASE, Sim};

fn main() {
    let lanes = Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap();
    let id = |vc| PacketId::new(vc, Raw::Bits10.dt()).unwrap();
    let cfg = Config::new(Variant::Full, Source::Phy(5), lanes)
        .stream(Path::Rdi0, Stream::new(id(0), Raw::Bits10))
        .stream(Path::Rdi1, Stream::new(id(1), Raw::Bits10));
    let model = Csid1080Model::new(Variant::Full, 0x000a_0800, us(20));
    let s = Sim::new(model, DMA_BASE);
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.configure(&s)).unwrap();
    c.resume(&s).unwrap();
    for vc in 0..2 {
        let frame = Frame {
            packet: id(vc),
            width: 4096,
            height: 3072,
            ticks: [100, 200],
        };
        let out = s.with_device(|m, _| m.frame(frame));
        assert_eq!(out.len(), 1);
        let events = c.poll(&s).unwrap();
        assert!(events.eof.has(out[0].path) && events.updated.has(out[0].path));
    }
    s.run(c.stop(&s)).unwrap();
    println!("qcom-csid1080 sorted two exposures into two raw paths");
}
