//! Control futures over a movable PIO binding and real BAM queues.
mod common;
use common::*;
use dma::bam::Descriptor;
use hw::{
    BusAddr, NopHal,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
};
use qcom_bam::{Buffer, Config as BamConfig, Controller as Bam};
use slim_ngd::{Controller, Mailbox, Pio, Queues, Receiver, Suspend};
use slim_ngd_model::{ModelConfig, Service};
use slimbus::{Access, Bus, Command, Manager, Space};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut peer = Service::default();
    let mut pio = Controller::new(ZeroMmio, Pio, fast()).unwrap();
    measure("pio_start", pio.start(&mut peer, &NopHal));
    measure("pio_lookup", pio.resolve(&NopHal, EA));
    measure("pio_stop", pio.stop(&mut peer, &NopHal));
    let mut producer = [Descriptor::EMPTY; 12];
    let mut consumer = [Descriptor::EMPTY; 12];
    let buffers = [
        Buffer::new(HostDma::new([0; 96], BusAddr(0x1000)), &mut consumer),
        Buffer::new(HostDma::new([0; 96], BusAddr(0x2000)), &mut producer),
    ];
    let pair = ModelConfig::default().pipes.unwrap();
    let cfg = BamConfig::remote(LAYOUT, EE, pair.tx, pair.rx);
    let bam = Bam::new(ZeroMmio, buffers, cfg).unwrap();
    let dma = |base| HostDma::new([0; 64], BusAddr(base));
    let q = Queues::new(bam, pair, dma(0x3000), dma(0x4000), Receiver::Words).unwrap();
    assert_eq!(q.bits(), 6);
    let mut c = Controller::new(ZeroMmio, q, fast()).unwrap();
    measure("start", c.start(&mut peer, &NopHal));
    measure("resolve", c.resolve(&NopHal, EA));
    let mut data = [0; 4];
    let access = Access::read(Space::Value, 0x21, &mut data).unwrap();
    measure("transfer", c.transfer(&NopHal, la(), access));
    measure(
        "command",
        c.command(&NopHal, Command::Reconfigure { owner: la() }),
    );
    measure("suspend", c.suspend(&mut peer, &NopHal, Suspend::Deferred));
    measure("resume", c.resume(&mut peer, &NopHal));
    measure("stop", c.stop(&mut peer, &NopHal));
}
