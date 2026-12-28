//! Doorbells, events and logs.
mod common;
use common::{run, world};
use hw::{Mmio, NopHal, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_cpucp::{
    Agent, Config, Error, Fault, Inbox, Invalid, Irq, Notice, Perf, Receiver, Sender, Vendor,
    log::{self, Region},
    vendor::misc::hint,
};
use qcom_cpucp_model::{EVENTS, LOG, LOG_BYTES, RX, TX};
use scmi::{Header, Kind, perf};

#[test]
fn rings_reach_the_cpu_once() {
    let s = world();
    let m = s.mmio();
    let mut r = Receiver::new(m.window(RX));
    let irq = Irq::new(m.window(RX));
    // A ring from before the start is dropped.
    s.with_device(|d, _| d.ring(3, 1));
    r.start().unwrap();
    r.enable(1, true).unwrap();
    r.enable(7, true).unwrap();
    assert!(!s.irq_asserted());
    assert!(irq.take(0xff).unwrap().is_empty());
    s.with_device(|d, _| {
        d.ring(1, 0x1234_5678_9abc_def0);
        d.ring(7, u64::MAX);
    });
    assert!(s.irq_asserted());
    // The other user of the block takes only its channels.
    let log = irq.take(1 << 1).unwrap();
    assert_eq!(log.get(1), Some(0x1234_5678_9abc_def0));
    assert_eq!(log.get(7), None);
    let rest: Vec<_> = irq.take(0xff).unwrap().iter().collect();
    assert_eq!(rest, [(7, u64::MAX)]);
    assert!(!s.irq_asserted());
    r.enable(1, false).unwrap();
    assert_eq!(r.enabled(), 1 << 7);
    s.with_device(|d, _| d.ring(1, 0));
    assert!(!s.irq_asserted());
    r.restore().unwrap();
    r.stop().unwrap();
    assert_eq!(r.enable(8, true), Err(Invalid::Channel(8).into()));
}
#[test]
fn removed_mailbox() {
    let s = world();
    let m = s.mmio();
    let mut r = Receiver::new(m.window(RX));
    s.with_device(|d, _| d.vanish());
    assert_eq!(r.start(), Err(Error::Gone));
    assert_eq!(Irq::new(m.window(RX)).take(0xff), Err(Error::Gone));
    let mut inbox = Inbox::new(m.window(EVENTS), 0x80);
    assert_eq!(inbox.take(&mut []), Err(Error::Gone));
}
#[test]
fn doorbells() {
    let s = world();
    let m = s.mmio();
    let bell = Sender::new(m.window(TX));
    bell.ring(2, log::switch(true)).unwrap();
    s.with_device(|d, _| assert_eq!(d.rings, [(2, 1)]));
    assert_eq!(bell.ring(8, 1), Err(Invalid::Channel(8).into()));
}
#[test]
fn events() {
    let s = world();
    let m = s.mmio();
    let mut inbox = Inbox::new(m.window(EVENTS), 0x80);
    let mut buf = [0; 8];
    assert_eq!(inbox.take(&mut buf), Ok(None));
    s.with_device(|d, _| d.notify(1, perf::PROTOCOL, 0, &[0, 1, 9, 2]));
    let Some(Notice { header, words }) = inbox.take(&mut buf).unwrap() else {
        panic!("no event");
    };
    assert_eq!((header.kind, words), (Kind::Notification, 4));
    assert_eq!(
        perf::Event::parse(header.message, &buf[..words]),
        Some(perf::Event::Limits {
            domain: 1,
            max: 9,
            min: 2
        })
    );
    // The memory went back.
    assert_eq!(inbox.take(&mut buf), Ok(None));
    // A longer event is cut, one longer than the memory is refused.
    s.with_device(|d, _| d.notify(1, perf::PROTOCOL, 1, &[1, 2, 3, 4]));
    let n = inbox.take(&mut buf[..2]).unwrap().unwrap();
    assert_eq!(
        (n.words, n.header),
        (
            2,
            Header {
                message: 1,
                ..header
            }
        )
    );
    s.with_device(|d, _| d.notify(1, perf::PROTOCOL, 1, &[0; 26]));
    assert_eq!(inbox.take(&mut buf), Err(Fault::Reply.into()));
    assert_eq!(inbox.take(&mut buf), Ok(None));
}
#[test]
fn text_logs() {
    let s = world();
    let m = s.mmio();
    let buffer = |n: usize| m.window(LOG + n * LOG_BYTES);
    let mut out = [0; 64];
    for (n, text) in [(0, &b"first half"[..]), (1, b"second")] {
        s.with_device(|d, _| d.log(n, text));
        let r = log::marker(&buffer(0), LOG_BYTES).unwrap();
        assert_eq!(r.buffer, n);
        let got = log::copy(&buffer(n), r, &mut out);
        assert_eq!(&out[..got], text);
    }
    for bad in [0, 3, 2 * LOG_BYTES as u32 + 1] {
        m.write(hw::Reg::<u32>::new(LOG), bad);
        assert_eq!(
            log::marker(&buffer(0), LOG_BYTES),
            Err(Fault::Log(bad).into())
        );
    }
    // PDP0 of the SM8850 has 64 KiB at 0x81f4a000.
    let base = 0x81f4_a000;
    let ring = |start: u32, blocks: u64| u64::from(start >> 8) << 32 | (blocks - 1) << 56;
    let place = |r| Region::from_ring(r, base, 0x1_0000);
    let r = place(ring(base + 0x300, 2)).unwrap();
    assert_eq!((r.offset, r.len), (0x300, 0x200));
    // Cut at the end, and nothing before or after the buffer.
    assert_eq!(place(ring(base + 0xff00, 9)).unwrap().len, 0x100);
    assert_eq!(place(ring(base + 0x1_0000, 1)), None);
    assert_eq!(place(ring(base - 0x100, 1)), None);
}
#[test]
fn migration_hints() {
    assert_eq!(hint(0x106), Some(6));
    assert_eq!(hint(0xff), None);
}
#[test]
fn send() {
    let agent = || Agent::new(ZeroMmio, Sender::new(ZeroMmio), Config::CANOE_PDP);
    let mut p = Perf::new(agent());
    let f = p.start(&NopHal);
    hw::testing::assert_send(&f);
    println!("perf start {}", size_of_val(&f));
    drop(f);
    let info = perf::Domain::parse(&[0; 8], scmi::Version(0)).unwrap();
    let d = qcom_cpucp::Domain { id: 0, info };
    let level = perf::Level::default();
    let f = p.set(&NopHal, &d, &level);
    hw::testing::assert_send(&f);
    println!("perf set {}", size_of_val(&f));
    drop(f);
    let f = p.levels(&NopHal, &d, &mut []);
    hw::testing::assert_send(&f);
    println!("perf levels {}", size_of_val(&f));
    let mut v = Vendor::new(agent());
    let f = v.memlat_stop(&NopHal);
    hw::testing::assert_send(&f);
    println!("vendor stop {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn events_of_any_length(words in prop::collection::vec(any::<u32>(), 0..25), room in 0usize..30) {
        let s = world();
        let m = s.mmio();
        let mut inbox = Inbox::new(m.window(EVENTS), 0x80);
        s.with_device(|d, _| d.notify(1, 0x13, 0, &words));
        let mut buf = vec![0; room];
        let n = run(&s, async { inbox.take(&mut buf) }).unwrap().unwrap().words;
        prop_assert_eq!(n, room.min(words.len()));
        prop_assert_eq!(&buf[..n], &words[..n]);
    }
}
