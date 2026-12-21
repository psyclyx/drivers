use crate::{Config, Snapshot};
#[kani::proof]
fn fields() {
    let bg: u32 = kani::any();
    let bias: u32 = kani::any();
    let on: bool = kani::any();
    let split = Snapshot::decode(Config::Split, bg, bias);
    assert_eq!(split.enabled(), bg & 6 == 6 && bias & 7 == 7);
    assert_eq!(split, Snapshot::decode(Config::Split, bg & 6, bias & 7));
    assert_eq!(
        Snapshot::decode(Config::Kona, bg, bias).enabled(),
        bg & 1 != 0
    );
    assert_eq!(Snapshot::request(Config::Kona, on).enabled(), on);
    assert_eq!(Snapshot::request(Config::Split, on).enabled(), on);
}
