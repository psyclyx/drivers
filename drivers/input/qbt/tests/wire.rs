//! Host ABI offsets and geometry properties.
use hw::Instant;
use proptest::prelude::*;
use qbt::{Area, Finger, Firmware, Origin, Phase, Point, Radius, Scale, wire};
fn record() -> Finger {
    Finger {
        time: Instant::from_nanos(2_000_000_071),
        point: Point { x: 3, y: 8 },
        origin: Origin::LowPower,
        phase: Phase::Down,
    }
}
#[test]
fn native_layout_and_validation() {
    let bytes = record().encode().unwrap();
    assert_eq!(bytes.len(), 40);
    assert_eq!(&bytes[..8], &2u64.to_le_bytes());
    assert_eq!(&bytes[8..16], &71u64.to_le_bytes());
    assert_eq!(&bytes[24..28], &u32::MAX.to_le_bytes());
    assert_eq!(&bytes[28..32], &1u32.to_le_bytes());
    assert_eq!(bytes[32], 1);
    assert_eq!(Finger::parse(&bytes), Ok(record()));
    for (i, v) in [(15, 2), (18, 1), (24, 15), (28, 3), (32, 4)] {
        let mut bad = bytes;
        bad[i] = v;
        assert!(Finger::parse(&bad).is_err());
    }
    assert!(
        Finger {
            origin: Origin::Touch(10),
            ..record()
        }
        .encode()
        .is_err()
    );
    assert_eq!(Firmware::Ipc.encode(), [3, 0, 0, 0]);
    assert!(Firmware::parse(&[2, 0, 0]).is_err());
}
#[test]
fn counted_buffer_zeroes_unused_records() {
    let mut dst = [0x55; wire::BATCH_BYTES];
    let data = [record(); 3];
    let n = wire::batch(&mut dst, &data).unwrap();
    assert_eq!(n, 5128);
    assert_eq!(
        wire::events(&dst)
            .unwrap()
            .collect::<Result<Vec<_>, _>>()
            .unwrap(),
        data
    );
    assert!(dst[128..].iter().all(|v| *v == 0));
    assert!(wire::batch(&mut dst[..n - 1], &data).is_err());
    assert!(wire::batch(&mut dst, &[record(); 129]).is_err());
    dst[0] = 129;
    assert!(wire::events(&dst).is_err());
}
#[test]
fn policy_versions_and_affine_mapping() {
    let mut b = [0; 36];
    b[0] = 2;
    b[4] = 1;
    b[5] = 1;
    for (dst, v) in b[8..32]
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip([100u32, 300, 200, 400, 3, 7])
    {
        *dst = v.to_le_bytes();
    }
    let config = wire::policy(&b[..32], 600).unwrap();
    assert!(config.events && config.intr2);
    assert_eq!(config.scale, Scale::new(600, 300).unwrap());
    assert_eq!(config.radius, Some(Radius { x: 3, y: 7 }));
    b[0] = 3;
    assert!(wire::policy(&b[..32], 600).is_err());
    let config = wire::policy(&b, 600).unwrap();
    assert!(!config.intr2);
    b[32] = 2;
    assert!(wire::policy(&b, 600).is_err());
    b[32] = 1;
    b[11] = 0xff;
    assert!(wire::policy(&b, 600).is_err());
    assert!(Scale::new(0, 1).is_err());
    assert!(Scale::new(1, 0).is_err());
}
proptest! {
 #[test]
 fn all_contact_fields(time in any::<u64>(),x in any::<u16>(),y in any::<u16>(),slot in 0u8..12,phase in 0u8..3){
 let origin=match slot{10=>Origin::LowPower,11=>Origin::Detector,n=>Origin::Touch(n)};
 let phase=match phase{0=>Phase::Up,1=>Phase::Down,_=>Phase::Move};
 let e=Finger{time:Instant::from_nanos(time),point:Point{x,y},origin,phase};
 prop_assert_eq!(Finger::parse(&e.encode().unwrap()),Ok(e));
 }
 #[test]
 fn scale_and_margins(source in 1u16..=u16::MAX,target in 1u16..=u16::MAX,v in any::<u16>(),edges in any::<[u16;4]>()){
 let value=Scale::new(source,target).unwrap().axis(v);
 prop_assert_eq!(value.ok(),u16::try_from(u64::from(v)*u64::from(target)/u64::from(source)).ok());
 let [left,right,top,bottom]=edges;
 let area=Area{left,right,top,bottom};
 let margin=area.expanded();
 prop_assert_eq!(margin.is_ok(),left<=right&&top<=bottom);
 if let Ok(m)=margin{
 prop_assert!(m.left<=left&&m.top<=top&&m.right>=right&&m.bottom>=bottom);
 }
 }
 #[test]
 fn arbitrary_policy_and_records(bytes in prop::collection::vec(any::<u8>(),0..48)){
 if let Ok(p)=wire::policy(&bytes,1234){prop_assert!(p.area.valid());}
 if let Ok(e)=Finger::parse(&bytes){prop_assert_eq!(Finger::parse(&e.encode().unwrap()),Ok(e));}
 }
}
