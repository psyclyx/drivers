//! Monitor setup, readback and release.
use qcom_core_hang::{Change, Config, Controller, Registers};
use qcom_core_hang_model::{Bank, Model, ModelConfig};

fn main() {
    let r = Registers {
        threshold: 0x1000,
        config: 0x1008,
    };
    let mut m = Model::new(ModelConfig {
        banks: vec![Bank {
            regs: r,
            threshold: 0,
            control: 0x8000,
        }],
    });
    let mut c = Controller::new(Config { cpus: [Some(r)] }).unwrap();
    let h = hw::NopHal;
    let change = Change {
        threshold: Some(1024),
        event: Some(3),
        enabled: Some(true),
    };
    hw::hal::block_on(
        async {
            c.start(&mut m, &h).await.unwrap();
            c.apply(&mut m, &h, change).await.unwrap();
            let live = c.sample(&mut m, &h, 0).await.unwrap();
            assert!(live.enabled);
            println!("event {} threshold {}", live.event, live.threshold);
            c.stop(&mut m, &h).await.unwrap();
            assert_eq!(m.banks, m.config().banks);
        },
        || panic!("unexpected wait"),
    );
}
