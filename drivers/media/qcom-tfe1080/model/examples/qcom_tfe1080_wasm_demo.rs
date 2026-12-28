//! Two raw frames through one write master.
use csi2::Raw;
use qcom_tfe1080::{Config, Controller, Image, Port, Samples, Variant};
use qcom_tfe1080_model::{Outcome, Tfe1080Model};
use sim::{DMA_BASE, Sim};

fn main() {
    let image = Image::Lines {
        width: 64,
        height: 2,
        samples: Samples::Packed(Raw::Bits10),
        stride: None,
    };
    let cfg = Config::new(Variant::Full, 2).output(Port::Rdi0, image);
    let s = Sim::new(Tfe1080Model::new(Variant::Full, 0x000a_0800), DMA_BASE);
    let buf = s.alloc(cfg.layout().unwrap().bytes, 256);
    let mut c = Controller::new(s.mmio(), buf, cfg).unwrap();
    c.start(&s).unwrap();
    for shade in [0x11u8, 0x22] {
        let f = c.submit(&s, Port::Rdi0.flag()).unwrap();
        let line = [shade; 80];
        let outcome = s.with_device(|m, cx| {
            m.take_over();
            m.write(cx, Port::Rdi0, &[&line, &line])
        });
        let Outcome::Done(bits) = outcome else {
            panic!("{outcome:?}")
        };
        assert!(c.on_done(bits).unwrap().has(f));
        let mut got = [0; 80];
        c.read(&s, f, Port::Rdi0, 80, &mut got).unwrap();
        assert_eq!(got, line);
        c.release(f).unwrap();
    }
    c.stop(&s).unwrap();
    println!("qcom-tfe1080 wrote two RAW10 frames");
}
