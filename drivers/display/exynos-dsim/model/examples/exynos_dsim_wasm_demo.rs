//! Program a DSIM host, exercise BTA and power cycle via ULPS.
use dsi_model::{CLIENT, LINK};
use exynos_dsim::{Clock, Config, Instance, Mode};
use exynos_dsim_model::{Host, bind};
use sim::{DMA_BASE, Sim};
fn main() {
    let h = Sim::new(Host::default(), DMA_BASE);
    let cfg = Config::new(
        Instance::Primary,
        Mode::new(LINK),
        Clock::calculate(24_000_000, 900, 12).unwrap(),
    );
    let mut host = bind(h.mmio(), cfg).unwrap();
    h.run(async {
        host.configure(&h).await.unwrap();
        host.start(&h).await.unwrap();
        CLIENT.brightness(&mut host, &h, 0x12ab).await.unwrap();
        let mut v = [0; 2];
        CLIENT.read(&mut host, &h, 0x52, &mut v).await.unwrap();
        assert_eq!(v, [0x12, 0xab]);
        host.suspend(&h).await.unwrap();
        host.resume(&h).await.unwrap();
        host.stop(&h).await.unwrap();
    });
    println!("DSIM brightness and ULPS ok");
}
