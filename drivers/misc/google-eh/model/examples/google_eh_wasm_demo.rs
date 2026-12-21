//! Compress and recover a page with the simulator codec.
use google_eh::{Config, Controller, Layout, Outcome, PAGE, Source};
use google_eh_model::{Model, buffers};
use hw::{DmaBuffer, Segment};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let cfg = Config {
        depth: 4,
        commands: 2,
        layout: Layout::Split,
        ..Config::LINUX
    };
    let mut ctrl = Controller::new(s.mmio(), buffers(&s, cfg, true), cfg).unwrap();
    s.run(ctrl.start(&s)).unwrap();
    let mut input = s.alloc(PAGE, PAGE as u64);
    let dst = s.alloc(PAGE, PAGE as u64);
    let data = core::array::from_fn::<_, PAGE, _>(|i| (i / 64) as u8);
    input.write_bytes(0, &data);
    input.sync_for_device(0, PAGE);
    ctrl.submit(&s, Segment::new(input.bus_addr(), PAGE as u32))
        .unwrap()
        .unwrap();
    s.run(ctrl.wait_ready(&s)).unwrap();
    let mut block = [0; PAGE];
    let done = ctrl.poll(&s).unwrap().unwrap();
    let Outcome::Compressed { hash, .. } = done.outcome else {
        panic!("expected compressed data")
    };
    let bytes = done.copy(&mut block).unwrap();
    dst.sync_for_device(0, PAGE);
    let tag = ctrl
        .decompress(
            &s,
            Source::Bytes(&block[..bytes]),
            Segment::new(dst.bus_addr(), PAGE as u32),
            Some(hash),
        )
        .unwrap()
        .unwrap();
    s.run(ctrl.wait_command(&s, tag)).unwrap();
    dst.sync_for_cpu(0, PAGE);
    dst.read_bytes(0, &mut block);
    assert_eq!(data, block);
    s.run(ctrl.stop(&s)).unwrap();
    println!("Test codec compressed {PAGE} bytes to {bytes} and restored the page");
}
