//! Bit, clock and routing regressions.
use cs35l41::{
    Boost, Format, Level, Sharing, Source, Tx, irq,
    otp::{self, Map},
    spi_port, wire,
};
use cs35l41_model::STREAM;
use proptest::prelude::*;
proptest! {
    #[test]
    fn crossing_words(words in any::<[u32;32]>(),source in 0u16..1030,width in 0u8..35){
        let field=otp::bits(&words,source,width);
        let source=usize::from(source);
        let width=usize::from(width);
        prop_assert_eq!(field.is_some(),width>0 && width<=32 && source+width<=1024);
        if let Some(value)=field {
            let mut expected=0;
            for i in 0..width {
                expected|=((words[(source+i)/32]>>((source+i)%32))&1)<<i;
            }
            prop_assert_eq!(value,expected);
        }
    }
    #[test]
    fn lossless_trims(words in any::<[u32;32]>()){
        for map in [Map::First,Map::Second] {
            let mut count=0;
            let mut used=0;
            let mut destinations=std::collections::HashSet::new();
            for t in otp::decode(&words,map){
                prop_assert!(destinations.insert(t.reg.offset));
                prop_assert_eq!(t.value & !t.mask,0);
                count+=t.value.count_ones();
                used+=t.mask.count_ones();
            }
            let written=(80usize..768).filter(|&b|b!=711 || map==Map::Second).filter(|&b|(words[b/32]>>(b%32))&1==1).count() as u32;
            prop_assert_eq!(used,688-u32::from(map==Map::First));
            prop_assert_eq!(count,written);
        }
    }
    #[test]
    fn converter(inductor_nh in prop_oneof![Just(1000u16),Just(1200),Just(1500),Just(2200),any::<u16>()], capacitor_uf in 0u16..500, peak_ma in 1500u16..4600,mv in 2000u16..11500){
        let b=Boost{inductor_nh,capacitor_uf,peak_ma,voltage_mv:Some(mv),sharing:Sharing::Active};
        let good=[1000,1200,1500,2200].contains(&inductor_nh) && capacitor_uf>0 && (1600..=4500).contains(&peak_ma) && (2550..=11000).contains(&mv);
        prop_assert_eq!(b.encode().is_some(),good);
        if let Some(c)=b.encode(){
            prop_assert_eq!(1600+50*u16::from(c.peak-16),peak_ma/50*50);
            prop_assert_eq!(2500+50*u16::from(c.voltage.unwrap()),mv/50*50);
            prop_assert_eq!([1000,1200,1500,2200][usize::from(c.slope&3)],inductor_nh);
        }
    }
    #[test]
    fn level_and_header(gain in 0u8..32,db in -1000i16..200,address in any::<u32>(),read in any::<bool>()){
        let code=Level{gain,volume:Some(db)}.encode();
        prop_assert_eq!(code.is_some(),gain<=20&&(-816..=96).contains(&db));
        if let Some((v,g))=code {
            prop_assert_eq!(g,u32::from(gain)*32);
            prop_assert_eq!(((v.cast_signed())<<18)>>21,i32::from(db));
        }
        let [a,b,c,d,e,f]=spi_port::header(address,read);
        prop_assert_eq!((e,f),(0,0));
        prop_assert_eq!(a>>7,u8::from(read));
        prop_assert_eq!(u32::from_be_bytes([a&127,b,c,d]),address&0x7fff_ffff);
    }
    #[test]
    fn slots(slots in 0u8..75,rx in prop::array::uniform2(0u8..70),tx in prop::array::uniform2(0u8..70)){
        let mut s=STREAM;
        s.protocol=Format::DspA;
        s.slots=slots;
        s.rx=rx;
        s.tx=[None,Some(Tx{slot:tx[0],source:Source::Boost}),None,Some(Tx{slot:tx[1],source:Source::Dsp2})];
        s.reference.source=wire::Reference::Master;
        let f=s.fields();
        let valid=slots<=64 && rx[0]!=rx[1] && tx[0]!=tx[1] && rx.into_iter().chain(tx).all(|v|v<slots);
        prop_assert_eq!(f.is_ok(),valid);
        if let Ok(f)=f{
            prop_assert_eq!(f.rx.to_le_bytes(),[rx[0],rx[1],0,0]);
            prop_assert_eq!(f.tx.to_le_bytes(),[0,tx[0],0,tx[1]]);
            prop_assert_eq!(f.lanes,0xa);
            prop_assert_eq!(f.adcs,1<<9);
            prop_assert!(f.dsp);
        }
    }
}
#[test]
fn rate_and_bclk() {
    for (hz, code) in [
        (8000, 17),
        (12000, 1),
        (16000, 18),
        (44100, 11),
        (48000, 3),
        (88200, 12),
        (96000, 4),
        (192_000, 5),
    ] {
        assert_eq!(wire::rate(hz), Some(code));
        let mut s = STREAM;
        s.rate_hz = hz;
        s.reference.hz = hz * 64;
        assert_eq!(s.fields().unwrap().rate, code);
        s.reference.hz += 1;
        assert!(s.fields().is_err());
    }
    assert_eq!(wire::clocks(32768).unwrap().0, 0);
    assert_eq!(wire::clocks(27_000_000), Some((63, 0x24010)));
    assert_eq!(wire::clocks(6_144_000), Some((40, 0x18010)));
    assert_eq!(wire::clocks(0), None);
    assert_eq!(irq::Event::decode(0x0265), irq::Event::PortBlocked(2));
    assert_eq!(irq::Event::decode(0xef), irq::Event::Other(0xef));
}
#[test]
fn wrong_geometry() {
    let s = STREAM;
    for malformed in [
        wire::Stream {
            width: 16,
            word: 24,
            ..s
        },
        wire::Stream { word: 8, ..s },
        wire::Stream { slots: 3, ..s },
        wire::Stream { rate_hz: 0, ..s },
        wire::Stream { rx: [0, 0], ..s },
    ] {
        assert!(malformed.fields().is_err());
    }
}

#[test]
fn auto_ramp_only_for_recent_receiver_to_speaker_changes() {
    use cs35l41::ramp::{
        Device::{Receiver, Speaker},
        automatic,
    };
    use hw::time::{ms, us};
    assert!(!automatic(Receiver, Speaker, ms(0), 0));
    assert!(automatic(Receiver, Speaker, ms(0), 1));
    assert!(automatic(Receiver, Speaker, us(24_999), 25));
    assert!(!automatic(Receiver, Speaker, ms(25), 25));
    assert!(automatic(Receiver, Speaker, ms(1_000_000), u16::MAX));
    assert!(!automatic(Speaker, Receiver, ms(0), u16::MAX));
    assert!(!automatic(Receiver, Receiver, ms(0), u16::MAX));
}
#[test]
fn plateau_descending_and_instant_ramp_segments() {
    use cs35l41::ramp::Ramp;
    use hw::time::ms;
    let target = Level::from_mixer(8, 4).unwrap();
    let params = Ramp {
        initial_db: 0,
        knee_db: 120,
        knee_ms: 17,
        end_ms: 0,
    };
    let mut p = params.plan(target).unwrap();
    let down = p.next().unwrap();
    assert_eq!(down.previous(), target);
    assert_eq!(down.level().volume, None);
    assert_eq!(down.interval(), ms(17));
    let up = p.next().unwrap();
    assert_eq!(up.interval(), ms(0));
    assert_eq!(up.level(), target);
    assert_eq!(p.next(), None);
    let flat = Ramp {
        initial_db: 120,
        ..params
    }
    .plan(target)
    .unwrap()
    .next()
    .unwrap();
    assert_eq!(flat.previous(), flat.level());
    assert_eq!(flat.interval(), ms(17));
    assert!(
        Ramp {
            initial_db: 121,
            ..params
        }
        .plan(target)
        .is_err()
    );
    assert!(params.plan(Level { gain: 21, ..target }).is_err());
}

proptest! {
    #[test]
    fn ramp_bounds_and_duration(
        position in 0_u16..=913,
        gain in 0_u8..=20,
        initial_db in 0_u8..=120,
        knee_db in 0_u8..=120,
        knee_ms in any::<u16>(),
        end_ms in any::<u16>()
    ){
        use cs35l41::ramp::Ramp;
        use hw::time::ms;
        let target = Level::from_mixer(position, gain).unwrap();
        let mut plan = Ramp { initial_db, knee_db, knee_ms, end_ms }.plan(target).unwrap();
        let mut last = plan.current();
        let mut elapsed = ms(0);
        let mut count = 0;
        while let Some(step) = plan.next() {
            prop_assert_eq!(step.previous(),last);
            prop_assert_eq!(step.level(),plan.current());
            let code = step.level().mixer().unwrap();
            prop_assert!(code<=position);
            prop_assert_eq!(step.level().gain,gain);
            if !step.interval().is_zero() {
                prop_assert!(code<=last.mixer().unwrap()+1);
            }
            elapsed += step.interval();
            last = step.level();
            count += 1;
            prop_assert!(count<=915);
        }
        prop_assert_eq!(last,target);
        prop_assert_eq!(elapsed,ms(u64::from(knee_ms)+u64::from(end_ms)));
    }
}

#[test]
fn shared_sdout_requires_release_during_slot_and_disable() {
    use cs35l41::Options;
    use serial_audio::{Idle, Timing};
    for mode in [None, Some(0), Some(1), Some(2), Some(3)] {
        let opts = Options {
            hiz: mode,
            ..Default::default()
        };
        let ep = STREAM.endpoint(&opts).unwrap();
        assert_eq!(ep.frame.timing(), Timing::I2S);
        assert_eq!((ep.tx, ep.rx, ep.provider), (3, 3, false));
        assert_eq!(ep.idle == Idle::Release, mode == Some(3));
        let silent = wire::Stream {
            tx: [None; 4],
            ..STREAM
        };
        assert_eq!(
            silent.endpoint(&opts).unwrap().idle == Idle::Release,
            matches!(mode, Some(2 | 3))
        );
    }
    assert!(
        STREAM
            .endpoint(&Options {
                hiz: Some(4),
                ..Default::default()
            })
            .is_err()
    );
    let tx = Tx {
        slot: 63,
        source: Source::Supply,
    };
    let stream = wire::Stream {
        protocol: Format::DspA,
        slots: 64,
        rx: [60, 61],
        tx: [None, None, None, Some(tx)],
        master: true,
        invert_bit: true,
        reference: wire::Clock {
            source: wire::Reference::Master,
            ..STREAM.reference
        },
        ..STREAM
    };
    let endpoint = stream.endpoint(&Options::default()).unwrap();
    assert_eq!(endpoint.frame.timing(), Timing::DSP_A.polarity(true, false));
    assert!(endpoint.provider);
    assert_eq!((endpoint.tx, endpoint.rx), (1 << 63, 3 << 60));
}
