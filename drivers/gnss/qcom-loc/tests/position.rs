//! Coordinate, measurement and sentence boundaries.
use proptest::prelude::*;
use qcom_loc::{Coordinates, Fix, Sentence};
use qmi::loc::{batch, fix};

#[test]
fn range_is_checked_before_rounding() {
    let north = 90.0f64.to_bits();
    let west = (-180.0f64).to_bits();
    let pair = Coordinates::from_bits(north, west).unwrap();
    assert_eq!(pair.latitude(), 90_000_000_000);
    assert_eq!(pair.longitude(), -180_000_000_000);
    assert_eq!(pair.bits(), (north, west));
    assert!(Coordinates::from_bits(north + 1, west).is_none());
    assert!(Coordinates::from_bits(north, west + 1).is_none());
    assert!(Coordinates::from_bits(f64::NAN.to_bits(), 0).is_none());
    assert!(Coordinates::new(i64::MIN, i64::MAX).is_none());
    assert!(pair.assistance(0, None).is_err());
}
#[test]
fn measured_values_and_incomplete_fixes() {
    let mut report = fix::Report {
        latitude: Some((-4.25f64).to_bits()),
        longitude: Some(40.5f64.to_bits()),
        height: Some((-3.125f32).to_bits()),
        radius: Some(2.75f32.to_bits()),
        speed: Some(6.5f32.to_bits()),
        heading: Some(45.5f32.to_bits()),
        ..Default::default()
    };
    let fix = Fix::from_report(&report).unwrap().unwrap();
    assert_eq!(fix.coordinates.latitude(), -4_250_000_000);
    assert_eq!(fix.height_mm, Some(-3125));
    assert_eq!(fix.radius_mm, Some(2750));
    assert_eq!(fix.speed_mm_s, Some(6500));
    assert_eq!(fix.heading_udeg, Some(45_500_000));
    report.radius = Some((-f32::MIN_POSITIVE).to_bits());
    assert!(Fix::from_report(&report).is_err());
    report.radius = None;
    report.speed = Some(f32::NAN.to_bits());
    assert!(Fix::from_report(&report).is_err());
    report.speed = None;
    report.heading = Some(361.0f32.to_bits());
    assert!(Fix::from_report(&report).is_err());
    report.heading = None;
    report.longitude = None;
    assert!(Fix::from_report(&report).is_err());
    report.latitude = None;
    assert!(Fix::from_report(&report).unwrap().is_none());
    report.latitude = Some(f64::NAN.to_bits());
    report.status = 4;
    assert!(Fix::from_report(&report).unwrap().is_none());
}
#[test]
fn batch_validity_precedes_measurement_use() {
    let mut row = batch::Record {
        valid: 3 | (1 << 10),
        utc: 12,
        speed: f32::NAN.to_bits(),
        ..Default::default()
    };
    let position = Fix::from_record(&row).unwrap().unwrap();
    assert_eq!(position.utc, Some(12));
    assert_eq!(position.speed_mm_s, None);
    row.valid |= 1 << 3;
    assert!(Fix::from_record(&row).is_err());
}
#[test]
fn sentence_checksum_and_fields() {
    let sentence = Sentence::parse(b"$PTEST,1,,3*68\r\n\0").unwrap();
    assert!(sentence.checked());
    let fields: Vec<_> = sentence.fields().collect();
    assert_eq!(fields, &[b"PTEST".as_slice(), b"1", b"", b"3"]);
    assert!(!Sentence::parse(b"!OTHER,3").unwrap().checked());
    for bad in [
        b"".as_slice(),
        b"$",
        b"$,1",
        b"$A*00",
        b"$A*gg",
        b"$A*4",
        b"$A\n$B",
        b"$A\x01",
        b"$A*41*41",
    ] {
        assert!(Sentence::parse(bad).is_err());
    }
}
proptest! {
#[test] fn coordinate_roundtrip(lat in -90_000_000_000i64..=90_000_000_000,lon in -180_000_000_000i64..=180_000_000_000){
 let coordinates=Coordinates::new(lat,lon).unwrap();
 let (a,b)=coordinates.bits();
 prop_assert!(Coordinates::from_bits(a,b)==Some(coordinates));
}
#[test] fn arbitrary_sentence(bytes in proptest::collection::vec(any::<u8>(),0..80)){
 if let Ok(sentence)=Sentence::parse(&bytes){
    prop_assert!(matches!(bytes.first(),Some(b'$'|b'!')));
    prop_assert!(!sentence.fields().next().unwrap().is_empty());
 }
}
}
