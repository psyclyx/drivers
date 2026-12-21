//! Counter allocation, command encodings and trace parsing.
use exynos_bcm::{
    Config, Counter, Error, Event, Events, Fault, Filter, Group, Invalid, Mode, Other, Others,
    Sample, Target, Value, ctrl::Version, dump, wire,
};
use proptest::prelude::*;

/// Reference order from platform_pmu_get_event_idx. Look for the first
/// vacancy, then promote a narrow event or move a wide one if required.
fn choose(occupied: u8, code: u16) -> Option<u8> {
    let free = |i: &u8| occupied & (1 << i) == 0;
    let first = (0..8).find(free)?;
    if code < 32 && (2..4).contains(&first) {
        (4..6).find(free).or(Some(first))
    } else if code >= 32 && first % 4 < 2 {
        [2, 3, 6, 7].into_iter().find(free)
    } else {
        Some(first)
    }
}

#[test]
fn assignments() {
    for bits in 0..=u8::MAX {
        let mut bank = Group::EMPTY;
        let counters = bank.extend([Event::RD_DATA; 8]).unwrap();
        for c in counters {
            if bits & (1 << c.index()) == 0 {
                bank.remove(c).unwrap();
                assert_eq!(bank.remove(c), Err(Error::Invalid(Invalid::Counter)));
            }
        }
        assert_eq!(bank.used(), bits);
        for ev in [Event::RD_REQ, Event::SUM_RW_REQ, Event::MAX_WR_LAT] {
            let mut group = bank;
            assert_eq!(
                group.add(ev).ok().map(Counter::index),
                choose(bits, ev.raw())
            );
        }
        let mut group = bank;
        assert_eq!(group.add(Event::CYCLES), Ok(Counter::CYCLES));
        assert_eq!(group.used(), bits);
        assert!(group.add(Event::CYCLES).is_err());
        group.remove(Counter::CYCLES).unwrap();
        assert_eq!(group, bank);
    }
}

#[test]
fn boundaries() {
    for period in [0, 99, 100, 1_000_000, 1_000_001, u32::MAX] {
        assert_eq!(
            wire::period_valid(period),
            (100..=1_000_000).contains(&period)
        );
    }
    for i in 0..=u8::MAX {
        assert_eq!(Mode::parse(i.into()).map(|v| v as u8), (i < 4).then_some(i));
        assert_eq!(
            Counter::from_index(i).map(Counter::index),
            (i < 8 || i == 31).then_some(i)
        );
        let mask = Config::perf(i).mask();
        assert_eq!(
            mask.map(u128::count_ones),
            (1..=128).contains(&i).then_some(u32::from(i))
        );
    }
    for i in [0, 1, 7, 10, usize::MAX / 88, usize::MAX / 48, usize::MAX] {
        for mode in [Mode::Interval, Mode::Accumulator] {
            let w = dump::stride(mode);
            let expected = i
                .checked_mul(w)
                .and_then(|at| at.checked_add(8))
                .filter(|at| at.checked_add(w).is_some());
            assert_eq!(dump::offset(mode, usize::MAX, i), expected);
        }
    }
}

proptest! {
    #[test]
    fn group(codes in prop::collection::vec(prop_oneof![0u16..32,0x20u16..0xff, Just(255u16),0x100u16..0x1ff], 1..24)){
        let mut group=Group::EMPTY;
        let mut occupied=0;
        let mut cycles=false;
        let mut assigned=[0xff;8];
        let mut peaks=0;
        for code in codes{
            let ev=Event::from_raw(code).unwrap();
            let before=group;
            let which=if code==255{
                let free=!cycles;
                cycles=true;
                free.then_some(31)
            }else{
                choose(occupied,code)
            };
            let result=group.add(ev);
            prop_assert_eq!(result.ok().map(Counter::index),which);
            if let Some(i @ 0..=7)=which {
                occupied|=1<<i;
                assigned[usize::from(i)]=code as u8;
                peaks|=u8::from(code>=256)<<i;
            }else if which.is_none(){
                prop_assert_eq!(before,group);
            }
            let (events,f)=group.settings();
            prop_assert_eq!((events.codes,f.active,group.used()),(assigned,peaks,occupied));
            let saved=group;
            prop_assert!(group.extend([ev,Event::CYCLES,Event::CYCLES]).is_err());
            prop_assert_eq!(group,saved);
        }
    }
    #[test]
    fn fields(lo:u32,hi:u32,active:u8,index in 0u8..7,ip in 0u8..128){
        let f=Filter{mask:lo,value:hi,active};
        let events=Events::unpack(index,lo,hi);
        let others=Others{filters:[Other::unpack(lo),Other::unpack(lo>>16)],active};
        for value in [Value::Enabled(lo&1!=0),Value::Preset(events),Value::Events(events),Value::Ids(f),Value::Others(others),Value::Peaks(f),Value::User(lo,hi)]{
            let field=value.field();
            let mut data=value.set(Target::Ip(ip),128).unwrap();
            prop_assert_eq!(data[0],0);
            prop_assert_eq!(data[1]>>10,u32::from(ip));
            prop_assert_eq!(data[1]&0x23f,32+field as u32);
            let mut all=data;
            all[1]=(all[1]&511)|512;
            prop_assert_eq!(value.set(Target::All,128).unwrap(),all);
            prop_assert_eq!(field.get(ip,128).unwrap(),[0,(u32::from(ip)<<10) + field as u32,0,0,0]);
            data[1]&=!32;
            prop_assert_eq!(field.value(data),Ok(value));
            data[1]^=1;
            prop_assert_eq!(field.value(data),Err(Error::Device(Fault::Reply)));
        }
        prop_assert_eq!(events.pack(),[lo,hi]);
        prop_assert_eq!(others.filters[0].pack().unwrap(),lo&0x7fff);
        prop_assert_eq!(others.filters[1].pack().unwrap(),(lo>>16)&0x7fff);
        prop_assert_eq!(Version::parse(lo).map(|v|(v.major,v.minor,v.patch,v.rtl)),(lo!=0).then_some(((lo>>16) as u8 &15,(lo>>12) as u8 &15,(lo>>8) as u8 &15,lo as u8 &15)));
    }
    #[test]
    fn rows(mode in 0u32..4, header:u32, sequence:u32, values:[u64;10], truncate in 1usize..48, index in 0usize..10) {
        let mode=Mode::parse(mode).unwrap();
        let mut words=values;
        let width=if mode==Mode::Accumulator { 8 }else{ 4 };
        let mut record=vec![0u8;8+(8+10*width)*index];
        record.extend_from_slice(&header.to_le_bytes());
        record.extend_from_slice(&sequence.to_le_bytes());
        for w in &mut words{
            record.extend_from_slice(&w.to_le_bytes()[..width]);
            if width==4{
                *w&=0xffff_ffff;
            }
        }
        let expected=Sample{ip:header as u8&127, preset:(header>>16) as u8&7, sequence, time:words[0],cycles:words[1],counts:words[2..].try_into().unwrap()};
        prop_assert_eq!(Sample::parse(&record[..],mode,index),Ok((header>=1<<31).then_some(expected)));
        for n in [index+1,usize::MAX]{
            prop_assert_eq!(Sample::parse(&record[..],mode,n),Err(Error::Invalid(Invalid::Sample)));
        }
        prop_assert_eq!(Sample::parse(&record[..record.len()-truncate],mode,index),Err(Error::Invalid(Invalid::Sample)));
    }
}
