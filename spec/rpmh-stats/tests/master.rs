//! Shared record layouts and timer accounting.
use hw::{BusAddr, DmaBytes, dma::HostDma};
use proptest::prelude::*;
use rpmh_stats::{BYTES, Observation, Record, duration};
const START: Record = Record {
    version: 1,
    count: 7,
    last_entered: 50,
    last_exited: 40,
    accumulated: 16,
};
#[test]
fn ongoing_sleep_and_wake() {
    let first = START.observe(55).unwrap();
    let second = START.observe(75).unwrap();
    let whole = second.since(first).unwrap();
    assert_eq!(whole.percent(), 100);
    let final_state = Record {
        last_exited: 80,
        count: 8,
        accumulated: 46,
        ..START
    };
    let end = final_state.observe(100).unwrap();
    let interval = end.since(second).unwrap();
    assert_eq!(interval.elapsed(), 25);
    assert_eq!(interval.asleep(), 5);
    assert_eq!(interval.percent(), 20);
    assert_eq!(interval.entries(), 1);
    let complete = final_state.completed(120, 170).unwrap();
    assert_eq!(complete.accumulated, 96);
    assert_eq!(complete.count, 9);
    assert!(complete.completed(169, 180).is_none());
}
#[test]
fn repeated_and_inconsistent_snapshots() {
    assert!(START.completed(80, 90).is_none());
    assert!(START.observe(49).is_none());
    assert!(
        Record {
            accumulated: u64::MAX,
            ..START
        }
        .observe(51)
        .is_none()
    );
    let baseline = START.observe(60).unwrap();
    assert!(baseline.since(baseline).is_none());
    for observation in [
        Observation {
            version: 2,
            now: 65,
            ..baseline
        },
        Observation {
            count: 1,
            now: 65,
            ..baseline
        },
        Observation {
            asleep: 0,
            now: 65,
            ..baseline
        },
        Observation {
            now: 61,
            asleep: 30,
            ..baseline
        },
    ] {
        assert!(observation.since(baseline).is_none());
    }
    assert_eq!(duration(1, 0), None);
    assert_eq!(duration(12, 5).unwrap().as_millis(), 2400);
    assert_eq!(duration(u64::MAX, 1).unwrap().as_secs(), u64::MAX);
}
proptest! {
 #[test]
 fn bytes_and_dma(version in any::<u32>(),count in any::<u32>(),ticks in any::<[u64;3]>()){
 let mut data=[0;BYTES+1];
 data[1..5].copy_from_slice(&version.to_le_bytes());
 data[5..9].copy_from_slice(&count.to_le_bytes());
 for (dst,src) in data[9..].as_chunks_mut::<8>().0.iter_mut().zip(ticks){dst.copy_from_slice(&src.to_le_bytes());}
 let expected=Record{version,count,last_entered:ticks[0],last_exited:ticks[1],accumulated:ticks[2]};
 prop_assert_eq!(Record::parse(&data[1..]),Some(expected));
 let storage=HostDma::new(data,BusAddr(0x1000));
 prop_assert_eq!(Record::parse_at(&DmaBytes(&storage),1),Some(expected));
 prop_assert_eq!(Record::parse_at(&data,2),None);
 prop_assert_eq!(Record::parse_at(&data,usize::MAX),None);
 }
 #[test]
 fn clock_scale(ticks in any::<u64>(),hz in 1u64..=u64::MAX){
 let time=duration(ticks,hz).unwrap();
 prop_assert_eq!(time.as_nanos(),u128::from(ticks)*1_000_000_000/u128::from(hz));
 }
 #[test]
 fn interval_ratio(start in any::<u32>(),elapsed in 1u32..=u32::MAX,part in 0u32..=100){
 let first=Observation{version:3,count:0,now:u64::from(start),asleep:0};
 let window=u64::from(elapsed);
 let asleep=window*u64::from(part)/100;
 let last=Observation{now:first.now+window,asleep,..first};
 let delta=last.since(first).unwrap();
 prop_assert_eq!(u64::from(delta.percent()),asleep*100/window);
 }
}
