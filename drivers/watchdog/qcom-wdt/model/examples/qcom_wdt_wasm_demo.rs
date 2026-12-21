//! Detect a missing CPU heartbeat and report the resulting warning.
use hw::time::s;
use qcom_wdt::{Action, Config, Controller};
use qcom_wdt_model::Model;
use sim::{DMA_BASE, Sim};
use watchdog::Round;
fn main() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(h.mmio(), Config::APSS).unwrap();
    c.start(&h).unwrap();
    let mut round = Round::new(3, 0xf, 0, false);
    round.acknowledge(3, 0xb, false);
    assert!(!round.service(&mut c, &h).unwrap());
    h.advance(s(11));
    let event = c.irq_handle().take_irq().unwrap().unwrap();
    println!(
        "missing CPUs {:#x}, reset in {:?}",
        round.missing(),
        event.remaining(Config::APSS.hz).unwrap()
    );
    c.on_irq(&h, event, Action::Refresh).unwrap();
    c.stop(&h).unwrap();
}
