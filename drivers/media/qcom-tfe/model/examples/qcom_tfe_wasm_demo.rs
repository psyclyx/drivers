//! Capture an opaque two-row payload and a dual pixel frame.
use qcom_tfe::{Config, Controller, Format, Path, Paths, Port, Stream};
use qcom_tfe_model::{ModelConfig, Payload, TfeModel};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(TfeModel::new(ModelConfig::default()), DMA_BASE);
    let config = Config::new(2)
        .output(Stream::new(Port::Rdi2, Format::Bytes, 5, 2, 8))
        .unwrap();
    let arena = s.alloc(config.layout().unwrap().bytes, 64);
    s.with_device(|m, _| m.map(&arena));
    let mut tfe = Controller::new(s.mmio(), arena, config).unwrap();
    s.run(tfe.start(&s)).unwrap();
    let frame = tfe.submit(&s, Paths::RDI2).unwrap();
    s.with_device(|m, cx| {
        m.capture(
            cx,
            Path::Rdi2,
            &[Payload {
                port: Port::Rdi2,
                rows: 2,
                bytes: b"0123456789",
            }],
        )
    });
    s.run(tfe.wait(&s, frame)).unwrap();
    let mut row = [0; 5];
    tfe.read(&s, frame, Port::Rdi2, 8, &mut row).unwrap();
    assert_eq!(&row, b"56789");
    tfe.release(frame).unwrap();
    s.run(tfe.stop(&s)).unwrap();
    split();
    println!("qcom-tfe captured strided RDI rows and a paired CAMIF frame");
}

fn split() {
    use csi2::Bayer;
    use hw::Window;
    use qcom_tfe::{
        Camif, Pattern,
        dual::{self, Side},
    };
    use qcom_tfe_model::{
        SIZE,
        dual::{Model, ModelConfig},
    };
    let s = Sim::new(Model::new(ModelConfig::default()), DMA_BASE);
    let [left, right] = [0, 4].map(|x| {
        let mut stream = Stream::new(Port::Full, Format::Plain8, 4, 1, 8);
        stream.stripe = x;
        let mut cfg = Config::new(2).output(stream).unwrap();
        cfg.camif = Some(Camif::new(Pattern::Bayer(Bayer::Rggb), 1, 0));
        cfg
    });
    let cfg = dual::Config::new([0, 1], left, right).unwrap();
    let arena = s.alloc(cfg.layout().unwrap().bytes(), 64);
    s.with_device(|m, _| m.map(&arena));
    let mut pair =
        dual::Controller::new(s.mmio(), Window::new(s.mmio(), SIZE), arena, &cfg).unwrap();
    s.run(pair.start(&s)).unwrap();
    let f = pair.submit(&s).unwrap();
    for (side, line) in [(Side::Left, [1, 2, 3, 4]), (Side::Right, [5, 6, 7, 8])] {
        let done = s.with_device(|m, cx| m.pixels(cx, side, &line, &[]));
        assert_eq!(done.written, 1);
    }
    s.run(pair.wait(&s, f)).unwrap();
    let mut line = [0; 8];
    pair.read(&s, f, Port::Full, Side::Left, 0, &mut line)
        .unwrap();
    assert_eq!(line, [1, 2, 3, 4, 5, 6, 7, 8]);
    pair.release(f).unwrap();
    s.run(pair.stop(&s)).unwrap();
}
