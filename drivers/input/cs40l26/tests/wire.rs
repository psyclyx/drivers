//! Binary protocol boundaries and round trips.
use cs40l26::{
    Limits, Sine, Wave,
    asp::{self, Format},
    irq::{Event, Queue},
    wave::{self, Entry, Section},
    wire::{self, Brownout, CALIBRATION, FirmwareInfo, HAPTICS, Rail},
    wseq::{Op, Sequence},
};
use cs40l26_model::STREAM;
use proptest::prelude::*;
proptest! {
    #[test]
    fn sequencer(reg in any::<u32>(),data in any::<u32>()){
        let ops=[Op::Full(reg,data),Op::Short(reg as u8,data),Op::Low(reg&0x00ff_ffff,data as u16),Op::High(reg&0x00ff_ffff,data as u16),Op::End];
        for op in ops{
            let mut bytes=[255;12];
            let n=op.encode(&mut bytes).unwrap();
            prop_assert_eq!(Op::decode(&bytes),Ok(op));
            prop_assert!(Op::decode(&bytes[..n-1]).is_err());
            prop_assert!(bytes[..n].as_chunks::<4>().0.iter().all(|w|w[0]==0));
            prop_assert!(bytes[n..].iter().all(|b|*b==255));
        }
    }
    #[test]
    fn malformed(mut data in prop::collection::vec(any::<u8>(),0..500)){
        let _=Sequence::parse(&mut data);
        let _=wave::validate(&data);
        let _=Entry::at(&data,data.first().copied().unwrap_or(0));
        let _=Op::decode(&data);
    }
    #[test]
    fn convert(peak in 0u32..5_000_000,mv in 0u32..12_000_000,clip in 0u32..12_000_000){
        let limits=Limits{peak_ua:peak,boost_uv:mv,clip_uv:clip,dcm:false,explicit:true};
        let code=limits.codes();
        prop_assert_eq!(code.is_some(),(800_000..=4_800_000).contains(&peak)&&(2_500_000..=11_000_000).contains(&mv)&&(250_000..=11_000_000).contains(&clip));
        if let Some(c)=code{
            prop_assert_eq!(u32::from(c.peak)+16,peak/50_000);
            prop_assert_eq!(u32::from(c.boost)+50,mv/50_000);
            prop_assert_eq!(u32::from(c.clip),clip/250_000);
        }
    }
    #[test]
    fn queue_cursor(len in 2u32..512,w in 0u32..512,r in 0u32..512){
        let base=0x0280_1000;
        let desc=[base,len,base+4*w,base+4*r];
        let q=Queue::parse(desc);
        prop_assert_eq!(q.is_ok(),r<len&&w<len);
        if let Ok(q)=q{
            prop_assert_eq!(q.is_none(),r==w);
            if let Some(op)=q{
                prop_assert_eq!(op.read,base+r*4);
                prop_assert_eq!(op.next,base+(r+1)%len*4);
                prop_assert_eq!(op.more,(r+1)%len!=w);
            }
        }
    }
    #[test]
    fn slot_ranges(i in any::<u8>(),length in any::<u16>(),period in 0u8..16){
        prop_assert_eq!(Wave::Rom(i).command().is_some(),i<39);
        prop_assert_eq!(Wave::Open(i).command().is_some(),i<17);
        prop_assert_eq!(Wave::Ram(i).command().is_some(),i<128);
        prop_assert_eq!(Wave::Buzz(i).command().is_some(),i<5);
        let code=Sine{period_ms:period,level:i,duration_ms:length}.codes();
        prop_assert_eq!(code.is_some(),(4..=10).contains(&period)&&length!=0);
        if let Some([n,hz,level])=code{
            prop_assert_eq!(hz,1000/u32::from(period));
            prop_assert_eq!(n,u32::from(length).div_ceil(4));
            prop_assert_eq!(level,u32::from(i));
        }
    }
    #[test]
    fn asp_format(slots in 0u8..66,width in 0u8..40,rate in prop_oneof![Just(48_000u32),Just(96_000)],rx in prop::array::uniform2(0u8..12)){
        let s=asp::Stream{slots,width,rate_hz:rate,rx,format:Format::DspA,..STREAM};
        let valid=(24..=32).contains(&width)&&slots<=64&&rx[0]<slots&&rx[1]<slots&&rx[0]!=rx[1]&&asp::clock(rate*u32::from(slots)*u32::from(width)).is_some();
        prop_assert_eq!(s.fields().is_ok(),valid);
    }
}
#[test]
fn framing() {
    let mut bytes = [0; 24];
    Op::End.encode(&mut bytes).unwrap();
    let mut seq = Sequence::parse(&mut bytes).unwrap();
    seq.put(Op::High(0x7404, 0x1133), true).unwrap();
    assert_eq!(
        seq.bytes(),
        [0, 5, 0, 0x74, 0, 4, 0x11, 0x33, 0, 255, 255, 255]
    );
    seq.put(Op::High(0x7404, 0x1122), true).unwrap();
    seq.put(Op::Full(0x1234_5678, 0xaabb_ccdd), true).unwrap();
    let saved = seq.bytes().to_vec();
    assert!(seq.put(Op::Low(0x1234, 0xabcd), true).is_err());
    assert_eq!(seq.bytes(), saved);
    assert_eq!(
        &seq.bytes()[8..20],
        &[0, 0, 0x12, 0x34, 0, 0x56, 0x78, 0xaa, 0, 0xbb, 0xcc, 0xdd]
    );
    assert_eq!(Op::decode(seq.bytes()), Ok(Op::High(0x7404, 0x1122)));
    assert!(Sequence::parse(&mut bytes[..20]).is_err());
}
#[test]
fn composite_and_timing() {
    let a = Section {
        rom: false,
        index: 1,
        amplitude: 40,
        repeat: 255,
        delay_ms: 4,
        duration: Some(75),
        samples: None,
    };
    let b = Section {
        rom: true,
        index: 2,
        amplitude: 90,
        repeat: 2,
        delay_ms: 1,
        duration: None,
        samples: Some(40),
    };
    let mut out = [0; 64];
    let bytes = wave::composite(&[a, b], 1, &mut out).unwrap();
    wave::validate(bytes).unwrap();
    assert_eq!(bytes.len(), 40);
    assert_eq!(wave::length(&[a, b], 1), Ok((150 + 32 + 40 + 8) * 3 * 2));
    assert_eq!(&bytes[20..32], &[0, 40, 1, 255, 0, 128, 0, 4, 0, 0, 0, 75]);
    assert!(wave::validate(&bytes[..32]).is_err());
    assert!(wave::length(&[a], 0).is_err());
    assert!(wave::length(&[a, a, b], 0).is_err());
    assert!(
        wave::length(
            &[
                Section {
                    duration: None,
                    ..a
                },
                b
            ],
            0
        )
        .is_err()
    );
    assert!(
        wave::length(
            &[Section {
                samples: Some(0x003f_ffff),
                ..b
            }],
            255
        )
        .is_err()
    );
    let pwle = [0, 0, 0, 12, 0, 0, 0, 3, 0, 0, 0, 1, 0, 0, 0, 80];
    assert_eq!(Entry::at(&pwle, 0).unwrap().samples(), Ok(Some(80)));
    wave::validate(&pwle).unwrap();
}
#[test]
fn scalar_boundaries() {
    for (id, rev) in [
        (HAPTICS, 0x0007_022b),
        (HAPTICS, 0x0027_0216),
        (HAPTICS, 0x000a_0000),
        (CALIBRATION, 0x0001_0123),
        (CALIBRATION, 0x0021_010d),
        (CALIBRATION, 0x000a_0000),
    ] {
        assert!(FirmwareInfo::decode(id, rev).is_ok());
        assert!(FirmwareInfo::decode(id, rev - 1).is_err());
    }
    assert_eq!(wire::ticks(99, true), None);
    assert_eq!(wire::ticks(0, false), Some(0));
    assert_eq!(wire::ticks(10000, true), Some(327_680));
    assert_eq!(wire::elapsed(0x0080_0001), 0x0e80_0000);
    assert_eq!(wire::elapsed(0x007f_ffff), 0x0e7f_ffff);
    assert_eq!(wire::attenuation(0), Some(400));
    assert_eq!(wire::attenuation(50), Some(24));
    assert_eq!(wire::attenuation(100), Some(0));
    assert_eq!(wire::attenuation(101), None);
    assert!((1..=100).all(|x| wire::attenuation(x) <= wire::attenuation(x - 1)));
    for (supply, min, max, code) in [
        (Rail::Vp, 2_497_000, 3_874_000, 31),
        (Rail::Vbst, 109_000, 3_445_000, 63),
    ] {
        assert_eq!(Brownout::linux(min).encode(supply).unwrap() & 255, 2);
        assert_eq!(Brownout::linux(max).encode(supply).unwrap() & 255, code);
        assert!(Brownout::linux(min - 1).encode(supply).is_none());
        assert!(Brownout::linux(max + 1).encode(supply).is_none());
    }
    assert_eq!(Event::decode(0x0c00_9876), Event::Panic(0x9876));
    assert!(Queue::parse([0xffff_fffc, 10, 4, 4]).is_err());
    assert!(Queue::parse([0x5000, 4, 0x5000, 0x5004]).is_err());
    assert!(Queue::parse([0x0280_0000, u32::MAX, 0, 0]).is_err());
}

#[test]
fn physical_and_isolated_feedback() {
    use serial_audio::{Idle, Timing};
    let s = asp::Stream {
        slots: 8,
        format: Format::DspA,
        invert_frame: true,
        rx: [5, 2],
        ..STREAM
    };
    let pin = s.endpoint(None).unwrap();
    assert!(!pin.provider);
    assert_eq!(pin.frame.timing(), Timing::DSP_A.polarity(false, true));
    assert_eq!((pin.rx, pin.tx, pin.idle), (0x24, 0, Idle::Release));
    let mut feedback = asp::Feedback {
        tx: [7, 3],
        idle: Idle::Drive,
    };
    let wired = s.endpoint(Some(feedback)).unwrap();
    assert_eq!((wired.rx, wired.tx, wired.idle), (0x24, 0x88, Idle::Drive));
    for invalid in [[7, 7], [8, 0]] {
        feedback.tx = invalid;
        assert!(s.endpoint(Some(feedback)).is_err());
    }
}
