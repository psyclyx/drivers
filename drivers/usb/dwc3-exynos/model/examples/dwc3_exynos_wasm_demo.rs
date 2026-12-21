//! Role switch, display reservation and retained host sleep.
use dp::alt::Pin;
use dwc3_exynos::{Config, Controller, Route, Signals, Wake};
use dwc3_exynos_model::{ExynosModel, ModelConfig, resources};
use sim::{DMA_BASE, Sim};
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;
fn main() {
    let s = Sim::new(ExynosModel::new(ModelConfig::default()), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::new(10)).unwrap();
    let mut op = resources(&s);
    let signals = Signals {
        device: true,
        host: false,
        host_ready: true,
        data: true,
    };
    let route = |host, pin| {
        Route::resolve(
            Orientation::Cc2,
            Signals { host, ..signals },
            Speed::SuperPlus,
            pin,
        )
    };
    s.run(c.switch(&s, &mut op, route(false, None))).unwrap();
    s.run(c.switch(&s, &mut op, route(true, Some(Pin::D))))
        .unwrap();
    println!("shared USB and DP {:?}", c.route());
    s.run(c.suspend(
        &s,
        &mut op,
        Wake {
            hs: true,
            u3: Some(false),
        },
    ))
    .unwrap();
    s.run(c.resume(&s, &mut op, false)).unwrap();
    s.run(c.stop(&s, &mut op)).unwrap();
    s.with_device(|m, _| {
        assert!(m.held().is_empty() && m.violations().is_empty());
        println!("{} provider transitions", m.requests().len());
    });
}
