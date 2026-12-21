//! One RAW10 packet decoded into words and split IPP outputs.
use csi2::{Lanes, PacketId, Phy, Raw};
use qcom_csid::{Config, Controller, Output, Path, Route};
use qcom_csid_model::{CsidModel, Frame, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let packet = PacketId::new(2, Raw::Bits10.dt()).unwrap();
    let route = Route::new(packet, Output::Plain);
    let cfg = Config::new(1, Lanes::new(Phy::Dphy, &[0, 1]).unwrap()).route(Path::Rdi0, route);
    let s = Sim::new(CsidModel::new(ModelConfig::default()), DMA_BASE);
    let mut decoder = Controller::new(s.mmio(), cfg).unwrap();
    s.run(decoder.start(&s)).unwrap();
    let frame = Frame {
        packet,
        number: 7,
        rows: 1,
        bytes: &[1, 2, 3, 4, 0xe4],
        ticks: [101, 221],
        crc: [123; 2],
    };
    let image = s.with_device(|m, _| m.frame(frame));
    assert_eq!(image[1].as_ref().unwrap().bytes, [4, 0, 9, 0, 14, 0, 19, 0]);
    assert!(decoder.poll(&s).unwrap().sof.contains(Path::Rdi0.flag()));
    s.run(decoder.stop(&s)).unwrap();
    split(cfg.lanes, frame);
    println!("qcom-csid decoded RAW10 to RDI and two IPP stripes");
}

fn split(lanes: Lanes, frame: Frame<'_>) {
    use hw::Window;
    use qcom_csid::{
        Crop, Halt,
        dual::{Controller, Split},
    };
    use qcom_csid_model::{
        SIZE,
        dual::{Model, ModelConfig},
    };
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let regs = [0, SIZE].map(|base| Window::new(s.mmio(), base));
    let split = Split {
        crop: Crop {
            left: 0,
            top: 0,
            width: 4,
            height: 1,
            early_eof: true,
        },
        left: 2,
        border: [0; 2],
    };
    let mut pair = Controller::new(regs, &Config::new(1, lanes), frame.packet, split).unwrap();
    s.run(pair.start(&s)).unwrap();
    let [Some(left), Some(right)] = s.with_device(|m, _| m.frame(frame)) else {
        panic!("missing stripe")
    };
    assert_eq!(left.bytes, [4, 0, 9, 0]);
    assert_eq!(right.bytes, [14, 0, 19, 0]);
    assert!(
        pair.poll(&s)
            .unwrap()
            .iter()
            .all(|e| e.eof.contains(Path::Ipp.flag()))
    );
    s.run(pair.halt(&s, Halt::Boundary)).unwrap();
    s.run(pair.stop(&s)).unwrap();
}
