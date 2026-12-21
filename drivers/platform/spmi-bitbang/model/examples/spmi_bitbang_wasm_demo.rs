//! Read and update one register through a line-level SPMI peer.
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_bitbang::Controller;
use spmi_bitbang_model::Model;
use spmi_model::Ram;
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut target = Model::default();
    let page = Peripheral::new(4, 3).unwrap();
    target.bus.attach(page, Ram::default());
    let mut c = Controller::new(target.config().adapter()).unwrap();
    c.start(&mut target, &s).unwrap();
    s.run(async {
        let mut p = c.port(&mut target);
        page.write(&mut p, &s, 0x30, &[9]).await.unwrap();
        assert!(
            page.update_checked(&mut p, &s, 0x30, 0xf0, 0x70)
                .await
                .unwrap()
        );
        assert_eq!(page.byte(&mut p, &s, 0x30).await, Ok(0x79));
    });
    c.stop(&mut target, &s).unwrap();
    assert!(target.released());
    assert_eq!(target.errors, 0);
    println!(
        "{} commands, {} clock cycles",
        target.history.len(),
        target.levels.len()
    );
}
