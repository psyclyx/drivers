//! Demosaic a neutral frame, reduce and load a sample RAM prefix.
use exynos_be::{Bank, Block, Config, Controller, Job, Lookup, Output, Ram, Size, Stage, rgbp};
use exynos_be_model::{Model, ModelConfig};
use hw::BusAddr;
use sim::Sim;

fn main() {
    let block = Block::Rgbp;
    let s = Sim::new(Model::new(ModelConfig::new(block)), BusAddr(0x1100_0000));
    let source = Size::new(48, 32).unwrap();
    let frame = rgbp::Frame {
        target: Size::new(24, 16).unwrap(),
        ..rgbp::Frame::new(source, rgbp::Order::Grbg, Output::Live)
    };
    let shading = Lookup {
        ram: Ram::Shading,
        bank: Bank::B,
        words: &[0x1234, 0x4567, 0x2345, 0x7654],
    };
    let job = Job {
        lookups: &[shading],
        ..Job::new(71, Stage::Rgbp(&frame))
    };
    let loader = s.alloc(job.loader_bytes().unwrap(), 64);
    s.with_device(|m, _| m.map_loader(&loader));
    let mut c = Controller::new(s.mmio(), Config::new(block), [], Some((loader, 0))).unwrap();
    s.run(c.start(&s)).unwrap();
    c.submit(&s, job).unwrap();
    s.with_device(|m, _| m.feed_bayer(48, 32, &[0x3456; 48 * 32]).unwrap());
    let done = s.run(c.wait(&s)).unwrap();
    let live = s.with_device(|m, _| {
        assert_eq!(m.lookup(Ram::Shading, Bank::B), shading.words);
        m.take_output().unwrap()
    });
    assert_eq!(done.id, live.id);
    assert_eq!([live.width, live.height], [24, 16]);
    assert!(
        live.pixels
            .iter()
            .all(|p| p.0 == [0x3456, 32768, 32768, 65535])
    );
    s.run(c.stop(&s)).unwrap();
    println!(
        "RGBP frame {} produced {} live samples after 2x reduction",
        done.id,
        live.pixels.len()
    );
}
