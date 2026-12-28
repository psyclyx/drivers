//! Counters in shared memory.
mod common;
use common::{cpucp, run, vendor};
use hw::{Bound, Mmio, time::us};
use qcom_cpucp::{
    Error, Fault, Invalid, Wait, regs,
    telemetry::{Counters, Shape, Slept, TELEMETRY, name},
};
use qcom_cpucp_model::{Injection, NAMES, TELEMETRY as AT, VALUES};

const BASE: u64 = 0x8800_0000;
const LINUX: Bound = Counters::<hw::testing::ZeroMmio, hw::testing::ZeroMmio>::LINUX;

#[test]
fn sleep_statistics() {
    let s = cpucp();
    let m = s.mmio();
    s.with_device(|d, _| {
        let address = BASE + AT as u64;
        d.answers.insert((TELEMETRY.0, 0), vec![address as u32, 0]);
        d.count(53, *b"cl5tnr_10\0\0\0\0\0\0\0", 0x1_2345_6789);
        d.count(52, *b"cl5ent_10\0\0\0\0\0\0\0", 7);
    });
    run(&s, async {
        let mut v = vendor(&m);
        assert_eq!(v.telemetry(&s).await, Ok(BASE + AT as u64));
        v.update_telemetry(&s).await.unwrap();
        s.with_device(|d, _| {
            assert_eq!(d.commands[1], (0x10, TELEMETRY.0, 1, vec![1, 0]));
        });
        let head = m.window(AT);
        let shape = Shape::read(&head).unwrap();
        assert_eq!((shape.cores, shape.clusters, shape.counters), (8, 2, 64));
        assert_eq!(shape.names, BASE + NAMES as u64);
        let all = Counters::new(head, m.window(VALUES), &shape, LINUX);
        let (count, time) = Slept::Cl5(0).counters().unwrap();
        assert_eq!(all.get(&s, count).await, Ok(Some(7)));
        assert_eq!(all.get(&s, time).await, Ok(Some(0x1_2345_6789)));
        let names = m.window(NAMES);
        assert_eq!(name(&names, count).as_bytes(), b"cl5ent_10");
        // A counter that the chip does not have.
        assert_eq!(all.get(&s, 63).await, Ok(None));
        assert_eq!(all.get(&s, 64).await, Err(Invalid::Counter(64).into()));
    });
}
#[test]
fn numbers() {
    assert_eq!(Slept::C2(0).counters(), Some((16, 17)));
    assert_eq!(Slept::C2(7).counters(), Some((30, 31)));
    assert_eq!(Slept::C4(7).counters(), Some((46, 47)));
    assert_eq!(Slept::Cl5(1).counters(), Some((54, 55)));
    assert_eq!(Slept::Ss3.counters(), Some((60, 61)));
    for none in [Slept::C2(8), Slept::C4(8), Slept::Cl5(2)] {
        assert_eq!(none.counters(), None);
    }
}
#[test]
fn a_change_while_reading() {
    let s = cpucp();
    let m = s.mmio();
    s.with_device(|d, _| d.count(60, [0; 16], 5));
    let shape = Shape::read(&m.window(AT)).unwrap();
    let all = Counters::new(m.window(AT), m.window(VALUES), &shape, LINUX);
    run(&s, async {
        s.with_device(|d, _| d.inject(Injection::Busy(100)));
        assert_eq!(all.get(&s, 60).await, Ok(Some(5)));
        s.with_device(|d, _| d.inject(Injection::Tear));
        assert_eq!(all.get(&s, 60).await, Ok(Some(5)));
        s.with_device(|d, _| d.inject(Injection::Busy(1_000_000)));
        let late = all.get(&s, 60).await;
        assert!(matches!(
            late,
            Err(Error::Timeout {
                waiting_for: Wait::Counters,
                ..
            })
        ));
        let spin = Bound::new(us(10), us(0));
        let all = Counters::new(m.window(AT), m.window(VALUES), &shape, spin);
        assert_eq!(all.get(&s, 60).await, Err(Invalid::Timing.into()));
    });
}
#[test]
fn bad_memory() {
    let s = cpucp();
    let m = s.mmio();
    let shape = Shape::read(&m.window(AT)).unwrap();
    m.window(AT).write(regs::VALUES, 0);
    assert_eq!(Shape::read(&m.window(AT)), Err(Fault::Reply.into()));
    let all = Counters::new(m.window(AT), m.window(VALUES), &shape, LINUX);
    run(&s, async {
        s.with_device(|d, _| {
            d.answers.insert((TELEMETRY.0, 0), vec![0, 0]);
        });
        let r = vendor(&m).telemetry(&s).await;
        assert_eq!(r, Err(Fault::Reply.into()));
        s.with_device(|d, _| d.vanish());
        assert_eq!(all.get(&s, 60).await, Err(Error::Gone));
        assert_eq!(Shape::read(&m.window(AT)), Err(Error::Gone));
    });
}
