//! Controller and channel future placement.
use hw::{
    BusAddr, NopHal, Segment,
    dma::HostDma,
    testing::{PresetMmio, assert_send},
};
use pl330::{Config, Controller};
use sim::{DMA_BASE, FlatRegs, Sim};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn send_control_futures() {
    let m = PresetMmio(&[
        (0xfe0, 0x30),
        (0xfe4, 0x13),
        (0xfe8, 4),
        (0xff0, 0x0d),
        (0xff4, 0xf0),
        (0xff8, 5),
        (0xffc, 0xb1),
    ]);
    let code = HostDma::new([0; 512], BusAddr(0x1000));
    let mut c = Controller::new(m, None, code, Config::new(512)).unwrap();
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    measure("start", c.start(&NopHal));
    s.run(c.start(&NopHal)).unwrap();
    let t = c.allocate(None).unwrap();
    let copy = dma::Transfer::Copy {
        source: Segment::new(BusAddr(0x2000), 128),
        destination: BusAddr(0x3000),
    };
    measure("submit", c.submit(&NopHal, t, copy));
    measure("wait", c.wait(&NopHal, t));
    measure("stop_channel", c.stop_channel(&NopHal, t));
    measure("resume", c.resume(&NopHal));
    measure("stop", c.stop(&NopHal));
}
