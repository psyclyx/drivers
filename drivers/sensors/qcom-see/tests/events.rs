//! Sensor schema selection, nested event validation and sample conversion.
use proptest::prelude::*;
use protobuf::{Message, Writer};
use qcom_see::{
    Batch, Data, Event, Suid,
    event::{self, Accuracy, Schema},
};

const SENSOR: Suid = Suid { low: 22, high: 33 };
fn packet(id: u32, payload: &[u8]) -> Event<'_> {
    Event {
        suid: SENSOR,
        id,
        timestamp: 7,
        payload,
    }
}
fn data(id: u32, payload: &[u8], schema: Schema) -> Data<'_> {
    packet(id, payload).decode(schema).unwrap()
}
#[test]
fn overlapping_sensor_ids_are_explicit() {
    let p = &[8, 1, 16, 32, 24, 3];
    let Data::Proximity(v) = data(769, p, Schema::Proximity) else {
        panic!()
    };
    assert!(v.near);
    assert_eq!(v.adc, 32);
    assert_eq!(v.accuracy, Accuracy::High);
    assert_eq!(data(1031, p, Schema::Proximity), Data::Proximity(v));
    assert_eq!(data(769, p, Schema::Standard), Data::Opaque(p));
    assert_eq!(
        data(769, &[], Schema::PersistentMotion),
        Data::Detected(Schema::PersistentMotion)
    );
    let Data::Sar(report) = data(769, &[8, 0, 18, 2, 33, 44, 24, 1], Schema::Sar) else {
        panic!()
    };
    assert_eq!(report.data, Some(&[33, 44][..]));
    assert!(packet(769, p).decode(Schema::Sar).is_err());
    assert_eq!(
        data(770, &[8, 1, 16, 2], Schema::Hall),
        Data::Hall(true, Accuracy::Medium)
    );
    assert_eq!(data(772, &[8, 2], Schema::Motion), Data::Motion(2));
    assert_eq!(
        data(776, &[8, 3], Schema::Orientation),
        Data::Orientation(3)
    );
    assert_eq!(data(775, &[8, 9], Schema::Pedometer), Data::Steps(9));
    assert_eq!(data(1028, &[8, 10], Schema::Pedometer), Data::Steps(10));
    assert_eq!(data(928, &[8, 2], Schema::Presence), Data::Presence(2));
    for (id, schema) in [
        (772, Schema::SignificantMotion),
        (770, Schema::PersistentStationary),
        (774, Schema::Tilt),
        (800, Schema::OnTable),
    ] {
        assert_eq!(data(id, &[], schema), Data::Detected(schema));
    }
    let Data::DeviceMode(list) = data(772, &[10, 4, 8, 2, 16, 1], Schema::DeviceMode) else {
        panic!()
    };
    assert_eq!(list.entries().next(), Some(Ok((2, 1))));
}
#[test]
fn physical_timing_and_calibration() {
    let mut raw = [0; 250];
    let mut w = Writer::new(&mut raw);
    w.fixed32(1, 0x42c8_0000).unwrap();
    w.uint(2, 25).unwrap();
    w.packed_fixed32(3, &[0xbf80_0000, 0x3f80_0000]).unwrap();
    w.fixed32(4, 0x3f00_0000).unwrap();
    w.text(5, "normal").unwrap();
    w.uint(6, 700).unwrap();
    w.boolean(7, true).unwrap();
    w.boolean(8, false).unwrap();
    w.uint(9, 5).unwrap();
    w.uint(10, u64::MAX).unwrap();
    let p = w.finish();
    let Data::Configured(c) = data(event::CONFIG, p, Schema::Standard) else {
        panic!()
    };
    assert_eq!(c.rate.unwrap().scaled(1), Some(100));
    assert_eq!(c.watermark, Some(25));
    assert_eq!(c.range.scaled::<2>(2), Ok([-2, 2]));
    assert_eq!(c.resolution.unwrap().scaled(1000), Some(500));
    assert_eq!(c.mode, Some("normal"));
    assert_eq!(c.current, Some(700));
    assert_eq!(c.synchronous, Some(true));
    assert_eq!(c.interrupts, Some(false));
    assert_eq!(c.dae_watermark, Some(5));
    assert_eq!(c.anchor, Some(u64::MAX));
    assert_eq!(data(event::CONFIG, p, Schema::Opaque), Data::Opaque(p));
    let mut w = Writer::new(&mut raw);
    w.packed_fixed32(1, &[0, 0, 0x3f80_0000]).unwrap();
    w.fixed32(2, 0x4000_0000).unwrap();
    w.fixed32(3, 0x3f80_0000).unwrap();
    w.uint(4, 2).unwrap();
    w.fixed32(5, 100).unwrap();
    let Data::Calibrated(c) = data(event::CALIBRATION, w.finish(), Schema::Calibration) else {
        panic!()
    };
    assert_eq!(c.bias.scaled::<3>(1), Ok([0, 0, 1]));
    assert_eq!(c.scale.scaled::<1>(1), Ok([2]));
    assert_eq!(c.matrix.scaled::<1>(1), Ok([1]));
    assert_eq!(c.accuracy, Accuracy::Medium);
    assert_eq!(c.id, Some(100));
}
#[test]
fn malformed_final_header_rejects_whole_batch() {
    let mut raw = [0; 140];
    let mut w = Writer::new(&mut raw);
    SENSOR.encode(&mut w, 1).unwrap();
    for complete in [true, false] {
        w.message(2, |w| {
            w.fixed32(1, event::FLUSH)?;
            w.fixed64(2, 0)?;
            if complete {
                w.bytes(3, &[])?;
            }
            Ok(())
        })
        .unwrap();
    }
    let message = w.finish();
    assert!(Message::parse(message).is_ok());
    assert!(Batch::parse(message).is_err());
    let sample = [10, 1, 3, 16, 2];
    let Data::Sample(v) = data(event::SAMPLE, &sample, Schema::Standard) else {
        panic!()
    };
    assert!(v.data.read::<1>().is_err());
    assert!(
        packet(event::SAMPLE, &[16, 4])
            .decode(Schema::Standard)
            .is_err()
    );
    assert!(packet(event::SAMPLE, &[]).decode(Schema::Standard).is_err());
}
#[test]
fn nested_debug_and_resampler() {
    let mut raw = [0; 80];
    let mut w = Writer::new(&mut raw);
    w.boolean(1, true).unwrap();
    w.text(2, "trace").unwrap();
    w.message(3, |w| {
        w.text(1, "opaque.proto")?;
        w.uint(2, 42)?;
        w.bytes(3, b"raw")
    })
    .unwrap();
    let Data::Debug(report) = data(event::DEBUG, w.finish(), Schema::Opaque) else {
        panic!()
    };
    assert!(report.partial);
    assert_eq!(report.binary.unwrap().payload, b"raw");
    let Data::Resampled(Some(rate)) = data(event::RESAMPLER, &[13, 0, 0, 128, 63], Schema::Opaque)
    else {
        panic!()
    };
    assert_eq!(rate.scaled(10), Some(10));
}
proptest! {
 #[test]
 fn mixed_axis_vectors(axes in any::<[u32;5]>(),status in 0u8..4){
 let mut raw=[0;60];
 let mut w=Writer::new(&mut raw);
 w.fixed32(1,axes[0]).unwrap();
 w.packed_fixed32(1,&axes[1..4]).unwrap();
 w.fixed32(1,axes[4]).unwrap();
 w.uint(2,u64::from(status)).unwrap();
 let Data::Sample(sample)=data(event::SAMPLE,w.finish(),Schema::Standard)else{panic!()};
 prop_assert_eq!(sample.data.read::<5>().unwrap().map(qcom_see::Binary32::to_bits),axes);
 prop_assert_eq!(sample.accuracy as u8,status);
 }
}
