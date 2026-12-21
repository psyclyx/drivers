//! Future placement independently of caller storage.
mod common;
use common::*;
use hw::{NopHal, testing::assert_send};
use qcom_icnss::Board;
use qcom_icnss_model::{MODEM, WLAN};
use qmi::wlfw::Mode;
fn measured(name: &str, fut: impl Future + Send) {
    assert_send(&fut);
    println!("{name} {}", size_of_val(&fut));
    drop(fut);
}
#[test]
fn futures_are_send() {
    let (_, mut m, _) = world();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    measured("start", c.start(&mut m, &NopHal, WLAN, &mut accept));
    measured("wait_ready", c.wait_ready(&mut m, &NopHal, &mut accept));
    measured("provision", c.provision(&mut m, &NopHal, MODEM));
    measured(
        "board",
        c.board(
            &mut m,
            &NopHal,
            Board {
                file: 0,
                kind: None,
                bytes: &[1; 32],
            },
        ),
    );
    measured(
        "enable",
        c.enable(&mut m, &NopHal, &mut accept, &CONFIG, Mode::Mission),
    );
    measured("suspend", c.suspend(&mut m, &NopHal));
    measured("stop", c.stop(&mut m, &NopHal, &mut accept));
    measured("after_reset", c.after_reset(&NopHal, &mut accept));
}
