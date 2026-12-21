//! Simulated DSI video panel.
use mdss_panel::{
    Cabc, Controller,
    power::{Delays, Power, Retention},
};
use mdss_panel_model::{Chip, bus, config};
use regulator::{
    FixedLevel,
    sequence::{Sequence, Step},
};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Nt36672c);
    let cfg = config();
    let mut c = Controller::new(&cfg).unwrap();
    let mut reset = mdss_panel_model::Reset::default();
    let mut supplies = [FixedLevel(1)];
    let mut p = Power::new(
        gpio::Line {
            pin: (),
            active_low: true,
        },
        Delays::default(),
        Sequence::new([Step::new(1)]).unwrap(),
    );
    s.run(p.pre_prepare(&mut supplies, &mut reset, &mut (), &s))
        .unwrap();
    s.run(p.prepare(&mut c, &mut reset, &mut (), &s)).unwrap();
    s.run(c.enable_link(&mut b, &s, &dsi_model::LINK)).unwrap();
    s.run(c.post_enable(&mut b, &s)).unwrap();
    s.run(c.cabc(&mut b, &s, Cabc::Ui)).unwrap();
    s.run(c.check(&mut b, &s)).unwrap();
    s.run(c.disable(&mut b, &s)).unwrap();
    s.run(p.unprepare(Retention::Off, &mut reset, &mut (), &s))
        .unwrap();
    s.run(p.off(&mut supplies, &mut (), &s)).unwrap();
    assert_eq!(p.held(), 0);
    println!("mdss-panel {} messages", b.log.len());
}
