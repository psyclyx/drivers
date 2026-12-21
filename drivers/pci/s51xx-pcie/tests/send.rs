//! Send bounds and debug suspend sizes.
use hw::{
    NopHal,
    testing::{ZeroConfig, ZeroMmio, assert_send},
};
use s51xx_pcie::{Controller, Restore};
use s51xx_pcie_model::ModelConfig;

fn check(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn futures_are_send() {
    let mut d = Controller::new(ZeroMmio, ModelConfig::default().driver()).unwrap();
    check("start", d.start(&NopHal, &ZeroConfig));
    check("send", d.send(&NopHal, &ZeroConfig, 1));
    check("retry_unaccepted", d.retry_unaccepted(&NopHal, &ZeroConfig));
    check(
        "suspend",
        d.suspend(&NopHal, &ZeroConfig, &mut async |_| Ok(())),
    );
    check(
        "resume",
        d.resume(&NopHal, &ZeroConfig, Restore::Boot, &mut async |_| Ok(())),
    );
}
