//! Byte-level cleanup, legacy monitor and SMEM behavior.
use hw::DmaBuffer;
use proptest::prelude::*;
use qcom_ssr::{
    Driven, Event, FAILURE_BYTES, Request, Stage, snapshot,
    wire::{self, Cleanup},
};
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn cleanup_layout() {
    let msg = Cleanup {
        sequence: 0x1020_3040,
        name: b"abc",
    };
    let bytes = msg.bytes().unwrap();
    assert_eq!(
        &bytes[..20],
        &[
            0, 0, 0, 0, 0, 0, 0, 0, 64, 48, 32, 16, 3, 0, 0, 0, 97, 98, 99, 0
        ]
    );
    assert_eq!(&bytes[20..], &[0; 28]);
    assert_eq!(Cleanup::parse(&bytes), Ok(msg));
    assert_eq!(
        wire::done(0x1020_3040),
        [0, 0, 0, 0, 1, 0, 0, 0, 64, 48, 32, 16]
    );
    for n in 0..bytes.len() {
        assert!(Cleanup::parse(&bytes[..n]).is_err());
    }
    for pos in [0, 4, 12, 17, 19] {
        let mut bad = bytes;
        bad[pos] = if pos == 17 { 0 } else { 0xff };
        assert!(Cleanup::parse(&bad).is_err());
    }
    for name in [&[1; 32][..], b"a\0", b""] {
        assert!(Cleanup { sequence: 0, name }.bytes().is_err());
    }
}
#[test]
fn legacy_layout() {
    let mut out = [0xff; wire::MAX_LEGACY];
    let n = wire::legacy(&mut out, Request::Shutdown).unwrap();
    assert_eq!(&out[..n], b"ssr:shutdown\0");
    assert_eq!(wire::parse_legacy(&out[..n]), Ok(Request::Shutdown));
    assert!(wire::parse_legacy(&out[..n - 1]).is_err());
    let event = Event {
        name: b"peer",
        stage: Stage::BeforeShutdown,
        driven: Some(Driven::Forced),
    };
    let n = wire::legacy(&mut out, Request::Event(event)).unwrap();
    assert_eq!(&out[..n], b"ssr:peer:before_shutdown");
    assert_eq!(
        wire::parse_legacy(&out[..n]),
        Ok(Request::Event(Event {
            driven: None,
            ..event
        }))
    );
    let previous = out;
    assert!(wire::legacy(&mut out[..2], Request::Event(event)).is_err());
    assert_eq!(previous, out);
    assert!(
        wire::legacy(
            &mut out,
            Request::Event(Event {
                name: b"x:y",
                ..event
            })
        )
        .is_err()
    );
    assert!(
        wire::legacy(
            &mut out,
            Request::Event(Event {
                stage: Stage::AfterShutdown,
                ..event
            })
        )
        .is_err()
    );
    assert!(wire::legacy(&mut out, Request::FailureReason).is_err());
}
#[test]
fn smem_reason() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut out = [0; FAILURE_BYTES];
    let mut item = sim.alloc(512, 128);
    item.write_bytes(0, &[0; 512]);
    item.sync_for_device(0, 512);
    assert_eq!(snapshot(&sim, &item, &mut out), None);
    sim.with_bus(|b| b.region_mut(DMA_BASE)[..5].copy_from_slice(b"bad\0!"));
    assert_eq!(snapshot(&sim, &item, &mut out).unwrap(), b"bad");
    sim.with_bus(|b| b.region_mut(DMA_BASE).fill(0xaa));
    assert_eq!(snapshot(&sim, &item, &mut out).unwrap(), &[0xaa; 255]);
    let mut tiny = sim.alloc(1, 8);
    tiny.write_bytes(0, &[1]);
    tiny.sync_for_device(0, 1);
    assert!(snapshot(&sim, &tiny, &mut out).is_none());
}
proptest! {
 #[test]
 fn arbitrary_cleanup(sequence in any::<u32>(),name in prop::collection::vec(1u8..=255,1..32)){
 let msg=Cleanup{sequence,name:&name};
 let encoded=msg.bytes().unwrap();
 prop_assert_eq!(Cleanup::parse(&encoded),Ok(msg));
 prop_assert_eq!(wire::completed(&wire::done(sequence)),Ok(sequence));
 }
 #[test]
 fn untrusted(data in prop::collection::vec(any::<u8>(),0..=72)){
 if let Ok(msg)=Cleanup::parse(&data){
 prop_assert!(msg.name.len()<=31);
 prop_assert_eq!(data.len(),48);
 }
 if let Ok(seq)=wire::completed(&data){let raw=wire::done(seq);prop_assert_eq!(raw.as_slice(),data.as_slice());}
 if let Ok(req)=wire::parse_legacy(&data){let mut out=[0;wire::MAX_LEGACY];let n=wire::legacy(&mut out,req).unwrap();prop_assert_eq!(&out[..n],data.as_slice());}
 }
}
