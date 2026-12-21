//! Basic counter retrieval over the peripheral bus.
use coresight_tpdm::{Bank, Basic, Controller, Counters, Datasets, Integration, Program, Selector};
use coresight_tpdm_model::{Model, ModelConfig};
use hw::AmbaId;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(
        Model::new(ModelConfig::default().datasets(Datasets::BC)),
        DMA_BASE,
    );
    let mut c = Controller::new(
        s.mmio(),
        Integration {
            identity: Some(AmbaId(0x000b_b968)),
            ..Integration::default()
        },
    );
    let basic = Basic {
        counters: Counters {
            enabled: 1,
            apb: true,
            interrupts: 0,
        },
        ..Basic::default()
    };
    c.start(
        &s,
        &Program {
            basic: Some(&basic),
            ..Program::default()
        },
    )
    .unwrap();
    for _ in 0..5 {
        s.with_device(|m, _| m.pulse(1));
    }
    c.capture(&s, Bank::Basic).unwrap();
    c.increment(&s, Bank::Basic, 1).unwrap();
    assert_eq!(c.shadow(&s, Bank::Basic, 0), Ok(5));
    assert_eq!(c.counter(&s, Selector::Basic(0)), Ok(6));
    c.stop(&s).unwrap();
    println!("TPDM held the fifth event while the live counter advanced");
}
