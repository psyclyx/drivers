//! WASI demo: a watchdog bite on one CPU stops the other one.
use arm_sdei::{
    Controller, Handler,
    call::{self, QCOM_WATCHDOG_BITE, SOFTWARE},
};
use arm_sdei_model::Firmware;
use hw::NopHal;
fn main() {
    let mut fw = Firmware::default();
    let mut events = Controller::<2>::new();
    let version = events.start(&NopHal, &mut fw).expect("start");
    println!("SDEI {}.{}", version.major, version.minor);
    for (id, argument) in [(SOFTWARE, 0), (QCOM_WATCHDOG_BITE, 1)] {
        let entry = 0x1000;
        events
            .add(&mut fw, id, Handler { entry, argument })
            .expect("add");
    }
    for cpu in 0..2 {
        fw.cpu = cpu;
        call::unmask(&mut fw).expect("unmask");
        events.register(&mut fw, cpu, SOFTWARE).expect("register");
        events.enable(&mut fw, cpu, SOFTWARE).expect("enable");
    }
    events
        .register(&mut fw, 1, QCOM_WATCHDOG_BITE)
        .expect("register");
    events
        .enable(&mut fw, 1, QCOM_WATCHDOG_BITE)
        .expect("enable");
    fw.cpu = 0;
    assert!(fw.raise(QCOM_WATCHDOG_BITE));
    call::signal(&mut fw, 1).expect("signal");
    for (cpu, id, ..) in &fw.calls {
        println!("event {id:#x} on CPU {cpu}");
    }
}
