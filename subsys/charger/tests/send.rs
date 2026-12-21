//! Future placement for a worker over the deterministic transport.
use charger::{
    alt::Retries,
    pd::{Port, Swap},
};
use charger_model::{Model, config};
use hw::{NopHal, testing::assert_send};
use usb_pd::power::{Draw, Request};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn worker_futures_are_send() {
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::default();
    let mut bus = ();
    let mut w = p.worker(&mut phy, &mut bus, &NopHal);
    let req = Request {
        position: 1,
        draw: Draw::Current(500, 500),
        usb: true,
        no_suspend: true,
        mismatch: false,
    };
    measure("attach", w.attach(false, false, false));
    measure("discover", w.discover(false));
    measure("poll", w.poll());
    measure("request", w.request(req));
    measure("maintain", w.maintain());
    measure("swap", w.swap(Swap::Data, &mut async |_, (), _| true));
    measure("display", w.display(&[dp::alt::Pin::C], Retries::LINUX));
}
