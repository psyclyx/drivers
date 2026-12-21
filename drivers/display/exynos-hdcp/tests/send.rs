//! Send-capable port, caller storage and service future sizes.
mod common;
use common::{aux, owner};
use exynos_hdcp::Scratch;
use exynos_hdcp_model::Sink;
use hw::{NopHal, testing::assert_send};
fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn controller_is_send() {
    let mut scratch = Scratch::EMPTY;
    let mut c = owner(&mut scratch);
    assert_send(&c);
    let mut a = aux(Sink::modern(Some(4)));
    measure("connect", c.connect(&NopHal));
    measure("authenticate", c.authenticate(&NopHal, &mut a, true));
    measure("check", c.check(&NopHal, &mut a));
    measure("disconnect", c.disconnect(&NopHal));
    println!("scratch {}", size_of::<Scratch>());
}
