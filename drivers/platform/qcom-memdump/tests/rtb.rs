//! KRTB_BUF producer indices, counter sampling and postmortem reads.
use hw::{BusAddr, NopHal, dma::HostDma};
use proptest::prelude::*;
use qcom_memdump::{
    Invalid,
    rtb::{BYTES, Event, MAX_BYTES, Sample, Trace},
};
use qcom_memdump_model::rtb::{Counter, read};

const INITIAL: Counter = Counter {
    time: 0x1234_5678_9abc,
    ticks: 123,
};
const WRITE: Sample = Sample {
    event: Event::Write,
    caller: 0x3420,
    data: 1,
    no_pc: true,
};

#[test]
fn shared_filter_and_freeze() {
    let mut bytes = [0xa5; 4 * BYTES + 36];
    let mut d = HostDma::new(&mut bytes, BusAddr(0x8000));
    let h = NopHal;
    let mut c = Trace::<_, 1>::new(&h, &mut d).unwrap();
    assert_eq!(c.entries(), 4);
    assert_eq!(c.entry(0x1000).unwrap().payload.len, 196);
    assert_eq!(c.entry(u64::MAX), Err(Invalid::Address.into()));
    let mut t = INITIAL;
    assert_eq!(c.log(&h, &mut t, 0, WRITE), Ok(None));
    assert_eq!(t, INITIAL);
    c.set_filter(Event::Write.bit());
    assert_eq!(c.log(&h, &mut t, 1, WRITE), Err(Invalid::Index.into()));
    assert_eq!(t, INITIAL);
    for expected in [1, 2, 3, 5] {
        assert_eq!(c.log(&h, &mut t, 0, WRITE), Ok(Some(expected)));
    }
    c.freeze(&h);
    let before = t;
    c.set_filter(u32::MAX);
    assert_eq!(c.log(&h, &mut t, 0, WRITE), Err(Invalid::State.into()));
    assert_eq!(t, before);
    assert!(read(&bytes, 1).is_none());
    let anchor = read(&bytes, 4).unwrap();
    assert_eq!(anchor.kind, 0x86);
    assert_eq!(anchor.caller | (anchor.data << 32), INITIAL.time + 5);
    let event = read(&bytes, 5).unwrap();
    assert_eq!(
        (event.kind, event.caller, event.data),
        (0x82, WRITE.caller, 1)
    );
    assert_eq!((event.time, event.cycles), (INITIAL.time + 7, 128));
    assert!(bytes[4 * BYTES..].iter().all(|&b| b == 0));
    bytes[BYTES + 1] ^= 1;
    assert!(read(&bytes, 5).is_none());
}
#[test]
fn invalid_layout_does_not_clear_retained_data() {
    let mut bytes = [0x7c; 320];
    for (at, len) in [(0, 320), (u64::MAX - 7, 320), (9, 320), (8, 319), (8, 40)] {
        let mut d = HostDma::new(&mut bytes[..len], BusAddr(at));
        assert!(Trace::<_, 1>::new(&NopHal, &mut d).is_err());
    }
    let mut d = HostDma::new(&mut bytes, BusAddr(8));
    assert!(Trace::<_, 0>::new(&NopHal, &mut d).is_err());
    assert!(Trace::<_, 3>::new(&NopHal, &mut d).is_err());
    assert!(Trace::<_, 8>::new(&NopHal, &mut d).is_err());
    assert_eq!(bytes, [0x7c; 320]);
}

#[test]
fn eight_lanes_and_full_extent() {
    let mut bytes = vec![1; MAX_BYTES + 4];
    let mut d = HostDma::new(&mut bytes, BusAddr(0x1000));
    assert!(Trace::<_, 8>::new(&NopHal, &mut d).is_err());
    let mut d = HostDma::new(&mut bytes[..MAX_BYTES], BusAddr(0x1000));
    let mut c = Trace::<_, 8>::new(&NopHal, &mut d).unwrap();
    assert_eq!(c.entries(), 16384);
    c.set_filter(Event::Write.bit());
    let mut t = INITIAL;
    for lane in (0..8).rev() {
        let event = Sample {
            data: lane as u64,
            ..WRITE
        };
        assert_eq!(
            c.log(&NopHal, &mut t, lane, event),
            Ok(Some(8 + lane as u32))
        );
    }
    for n in 0..8 {
        assert_eq!(read(&bytes, n).unwrap().kind, 0x86);
        assert_eq!(read(&bytes, 8 + n).unwrap().data, u64::from(n));
    }
    assert!(read(&bytes, 16).is_none());
    assert_eq!(&bytes[MAX_BYTES..], &[1; 4]);
}

proptest! {
    #[test]
    fn lane_interleaving(lanes in proptest::collection::vec(0usize..4,1..96)){
        let mut bytes=[0;16*BYTES];
        let mut d=HostDma::new(&mut bytes,BusAddr(8));
        let mut c=Trace::<_,4>::new(&NopHal,&mut d).unwrap();
        let mut t=INITIAL;
        c.set_filter(Event::Write.bit());
        let mut progress=[0u32;4];
        let mut latest=[None;4];
        for (tick,lane) in lanes.into_iter().enumerate(){
            let i=progress[lane];
            // Three events fit between successive anchors for each CPU.
            let expected=16*(i/3)+4*(i%3+1)+lane as u32;
            let event=Sample{data:tick as u64,..WRITE};
            prop_assert_eq!(c.log(&NopHal,&mut t,lane,event),Ok(Some(expected)));
            progress[lane]+=1;
            latest[lane]=Some((expected,event.data));
        }
        for (index,payload) in latest.into_iter().flatten(){
            prop_assert_eq!(read(&bytes,index).unwrap().data,payload);
        }
    }
}
