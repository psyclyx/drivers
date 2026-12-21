//! Send and debug-build future footprints.
use dma::bam::{Descriptor, Pipe};
use hw::{
    BusAddr, NopHal,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
};
use qcom_bam::{Buffer, Config, Controller, Layout};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn control_is_send() {
    let mut first = [Descriptor::EMPTY; 4];
    let mut second = [Descriptor::EMPTY; 4];
    let buffers = [
        Buffer::new(HostDma::new([0; 32], BusAddr(0x1000)), &mut first),
        Buffer::new(HostDma::new([0; 32], BusAddr(0x2000)), &mut second),
    ];
    let mut c = Controller::new(ZeroMmio, buffers, Config::local(Layout::V1_7, 0, 0, 1)).unwrap();
    measure("start", c.start(&NopHal));
    measure("pause", c.pause(&NopHal));
    measure("resume", c.resume(&NopHal));
    measure("drain", c.drain(&NopHal, Pipe::Consumer));
    measure("stop", c.stop(&NopHal));
    assert_send(&c.irq_handle());
}
