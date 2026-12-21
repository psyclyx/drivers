//! Exercise the same interrupt, TX and RX paths on WASI.
use exynos_gnss::{BLOCK, Config, Controller};
use exynos_gnss_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut device = Model::default();
    let mut bus = device.spi(2);
    let client = spi::Client {
        cs: 2,
        mode: spi::Mode::Mode0,
        max_hz: 10_000_000,
    };
    let mut c = Controller::new(Config::new(client, device.config().pins())).unwrap();
    c.start(&mut device, &h).unwrap();
    let mut rx = [0; BLOCK];
    device.reply(b"ACK\0");
    let capture = c.irq_handle();
    c.request(&mut device, &h).unwrap();
    let event = capture.take_irq(&device).unwrap().unwrap();
    c.on_irq(event.at(h.now()));
    let n = h
        .run(c.finish(&mut bus, &mut device, &h, b"GET", &mut rx))
        .unwrap();
    assert_eq!(&rx[..n], b"ACK\0");
    device.deliver(&[0xa5; BLOCK]);
    c.on_irq(c.irq_handle().take_irq(&device).unwrap().unwrap());
    let n = h
        .run(c.receive(&mut bus, &mut device, &h, &mut rx))
        .unwrap();
    assert_eq!(rx, [0xa5; BLOCK]);
    assert_eq!(device.errors(), 0);
    c.stop(&mut device, &h).unwrap();
    println!("GNSS duplex reply and {n}-byte unsolicited burst");
}
