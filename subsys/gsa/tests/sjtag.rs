//! Validate debug status, consent and tick conversion as independent fields.
use core::time::Duration;
use gsa::sjtag::{Access, Report, Status};
use proptest::prelude::*;

#[test]
fn timebase_is_external_and_count_does_not_wrap() {
    let report = Report::from_gsa([u32::MAX, 0x8053_0150, u32::MAX]).unwrap();
    assert_eq!(report.consent, None);
    assert_eq!(report.status.access(), Access::Authenticated);
    assert_eq!(report.status.progress(), 5);
    assert_eq!(report.status.state(), 3);
    assert_eq!(report.status.message(), 5);
    assert_eq!(report.duration(0), None);
    assert_eq!(
        report.duration(u32::MAX),
        Some(Duration::from_millis(18_446_744_065_119_617_025))
    );
}

proptest! {
    #[test]
    fn command_errors_invalidate_the_whole_report(raw: u32, policy:u32, ticks:u32, millis:u32) {
        let result = Report::from_gsa([policy,raw,ticks]);
        if raw & 0x7000_0000 != 0 {
            prop_assert_eq!(result, Err(raw));
        } else {
            let report = result.unwrap();
            prop_assert_eq!(Status::decode(raw), Ok(report.status));
            prop_assert_eq!(report.status.raw(), raw);
            prop_assert_eq!(report.consent, (policy != u32::MAX).then_some(policy != 0));
            prop_assert_eq!(report.status.access(), match raw & 0x110 {
                0x10 => Access::Locked,
                0x110 => Access::Authenticated,
                _ => Access::Open,
            });
            prop_assert_eq!(report.duration(millis).map(|t| t.as_millis()), (millis > 0).then_some(u128::from(ticks) * u128::from(millis)));
        }
    }
}
