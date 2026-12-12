//! The control futures are `Send` when the caller's types are: built over
//! `PresetMmio` (attach reads `REG_CAPS`), `HostDma`, `ZeroConfig` and
//! `NopHal`, never polled. Also prints their sizes for the README.

use hw::dma::HostDma;
use hw::testing::{PresetMmio, ZeroConfig, assert_send};
use hw::{BusAddr, NopHal, PciId, PciKey};
use thunderbolt::cm::Domain;
use thunderbolt::ctl::{Ctl, DESC_BYTES, FRAMES_BYTES};
use thunderbolt::ctrl::{Config, Controller};
use thunderbolt::wire::Route;
use thunderbolt::wire::ctl::Space;

const CAPS: &[(usize, u32)] = &[(0x39640, 12)];

#[test]
fn control_futures_are_send() {
    let hal = NopHal::new();
    let regs = PresetMmio(CAPS);
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x8086, 0x9a1b))).unwrap();
    let mut nhi = Controller::new(regs, cfg).unwrap();
    let dma = |n: usize, at: u64| HostDma::new(vec![0u8; n], BusAddr(at));
    let mut ctl = Ctl::new(
        regs,
        dma(DESC_BYTES, 0x1000),
        dma(DESC_BYTES, 0x2000),
        dma(FRAMES_BYTES, 0x3000),
        &cfg,
    )
    .unwrap();
    let mut dom: Domain<8, 16, 8> = Domain::new(&cfg);
    let pci = ZeroConfig;
    let mut buf = [0u32; 4];
    let sizes = [
        ("Controller::init_pci", {
            let f = nhi.init_pci(&hal, &pci);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Controller::reset", {
            let f = nhi.reset(&hal);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Controller::mailbox", {
            let f = nhi.mailbox(&hal, 7, 0);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Ctl::read", {
            let f = ctl.read(&hal, Route::ROOT, Space::Switch, 0, 0, &mut buf);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Ctl::write", {
            let f = ctl.write(&hal, Route::ROOT, Space::Switch, 0, 0, &[0]);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::start", {
            let f = dom.start(&hal, &mut ctl, true);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::process", {
            let f = dom.process(&hal, &mut ctl);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::authorize", {
            let f = dom.authorize(&hal, &mut ctl, 1);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::deauthorize", {
            let f = dom.deauthorize(&hal, &mut ctl, 1);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::tunnel_dp", {
            let f = dom.tunnel_dp(&hal, &mut ctl);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::suspend", {
            let f = dom.suspend(&hal, &mut ctl);
            assert_send(&f);
            size_of_val(&f)
        }),
        ("Domain::stop", {
            let f = dom.stop(&hal, &mut ctl, true);
            assert_send(&f);
            size_of_val(&f)
        }),
    ];
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 64 * 1024, "{name} future is {size} bytes");
    }
    eprintln!(
        "Controller: {} bytes, Ctl: {} bytes, Domain<8, 16, 8>: {} bytes",
        size_of_val(&nhi),
        size_of_val(&ctl),
        size_of_val(&dom)
    );
}
