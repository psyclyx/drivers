//! Exercise DSC, power and refresh through a DSI target bus.
use dsi_model::CHANNEL;
use gs_cm4::{Config, Controller, Idle, Mode, Resolution, Revision, Scan, Settings, Te};
use gs_cm4_model::Glass;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::new(CHANNEL, Revision::Mp)).unwrap();
    let mut b = Glass::bus(CHANNEL);
    let s = Settings::new(Mode {
        resolution: Resolution::Fhd,
        scan: Scan::Variable(Te::Hz120),
    });
    c.prepared(&h);
    h.run(async {
        assert_eq!(
            c.identify(&mut b, &h).await.unwrap().revision(),
            Revision::Mp
        );
        c.enable(&mut b, &h, s).await.unwrap();
        c.idle(&mut b, &h, Some(Idle::Hz10)).await.unwrap();
        c.brightness(&mut b, &h, 2100).await.unwrap();
        c.blank(&mut b, &h).await.unwrap();
        c.unblank(&mut b, &h, s).await.unwrap();
        c.disable(&mut b, &h).await.unwrap();
    });
    let panel = b.target::<Glass>(CHANNEL).unwrap();
    assert!(panel.panel.sleeping && !panel.unlocked);
    println!("CM4 DSC and self-refresh ok");
}
