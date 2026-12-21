//! ACPM queue, handoff and service interaction.
use gs_acpm::{
    Config, Controller, Error, Fault, Invalid, Kind, State, Tag, Unsupported, Wait, framework,
    regs::{BUFFERS, ID, NEXT, Q_ELEM_SIZE, Q_LEN, RX_BASE, RX_REAR, TX_BASE, TX_REAR, TYPE},
};
use gs_acpm_model::{CONFIG, Echo, Firmware, TABLE, bind};
use hw::{Bound, time::us};
use ipc::{Rpc, StateTable};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
#[test]
fn state_arrays() {
    let mut fw = Firmware::new(Echo);
    fw.add(2, Kind::Buffer, 5, 3, true);
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    let mut table = ctl.table(2, &s).unwrap();
    assert_eq!(table.words(), 15);
    assert_eq!(table.stage(15, 1), Err(Error::Invalid(Invalid::Size)));
    assert_eq!(table.remote(u32::MAX), Err(Error::Invalid(Invalid::Size)));
    table.stage(0, 12).unwrap();
    table.stage(14, 1).unwrap();
    table.stage(14, u32::MAX).unwrap();
    assert_eq!(table.local(14), Ok(u32::MAX));
    assert_eq!(table.remote(14), Ok(0));
    table.publish().unwrap();
    assert_eq!(table.remote(14), Ok(u32::MAX));
    assert_eq!(table.remote(0), Ok(12));
    s.with_device(|fw, _| fw.vanish());
    assert_eq!(table.remote(14), Err(Error::Gone));
    assert_eq!(table.stage(0, 9), Err(Error::Gone));
    assert_eq!(table.publish(), Err(Error::Gone));
}
#[test]
fn table_direction() {
    let mut fw = Firmware::new(Echo);
    fw.add(5, Kind::Buffer, 1, 4, true);
    fw.set(TABLE, RX_BASE, 0);
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    assert!(matches!(
        ctl.table(5, &s),
        Err(Error::Unsupported(Unsupported::ReceiveOnly))
    ));
    let mut fw = Firmware::new(Echo);
    fw.add(2, Kind::Buffer, 5, 3, true);
    fw.set(TABLE, TX_BASE, fw.get(TABLE, RX_BASE) + 48);
    let s = Sim::new(fw, DMA_BASE);
    assert!(bind(s.mmio(), CONFIG).unwrap().start(&s).is_err());
}
#[test]
fn discovery() {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    assert_eq!(s.records(), [] as [probe::record::Stamped; 0]);
    assert_eq!(ctl.info(3), Err(Error::Invalid(Invalid::State)));
    assert_eq!(ctl.start(&s), Ok(0x88));
    assert_eq!(ctl.info(3).unwrap().entries, 8);
    assert_eq!(ctl.info(7).unwrap().kind, Kind::Buffer);
    assert!(matches!(
        ctl.channel::<8, _>(3, &s),
        Err(Error::Invalid(Invalid::Size))
    ));
    assert!(matches!(
        ctl.channel::<0, _>(7, &s),
        Err(Error::Invalid(Invalid::Size))
    ));
    assert!(matches!(
        ctl.channel::<4, _>(16, &s),
        Err(Error::Invalid(Invalid::Channel))
    ));
    let mut ch = ctl.channel::<4, _>(3, &s).unwrap();
    assert_eq!(
        ch.submit(&[1 << 16, 0, 0, 0]),
        Err(Error::Invalid(Invalid::Tag))
    );
    s.run(framework::ping(&mut ch, &s)).unwrap();
    assert_eq!(
        s.run(framework::priority(
            &mut ch,
            &s,
            framework::Output::Uart,
            Some(u64::MAX)
        )),
        Ok(u64::MAX)
    );
    ctl.stop(&s).unwrap();
    assert_eq!(ctl.state(), State::Stopped);
}
#[test]
fn reorder_and_backpressure() {
    let mut fw = Firmware::new(Echo);
    fw.add(4, Kind::Queue, 4, 4, true);
    fw.automatic = false;
    let s = Sim::new(fw, DMA_BASE);
    let mut c = bind(s.mmio(), CONFIG).unwrap();
    c.start(&s).unwrap();
    let mut q = c.channel::<4, _>(4, &s).unwrap();
    let tag = q.submit(&[23, 10, 0, 0]).unwrap().unwrap();
    let next = q.submit(&[42, 20, 0, 0]).unwrap().unwrap();
    assert_eq!(q.submit(&[55, 30, 0, 0]), Ok(None));
    assert_eq!(q.outstanding(), 2);
    assert_eq!(
        s.run(q.request(&s, [23; 4])),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Busy)));
    s.with_device(|fw, _| {
        let first = fw.pop(4).unwrap();
        let last = fw.pop(4).unwrap();
        assert_eq!(first[0], (1 << 16) + 23);
        assert!(fw.post(4, &last));
        assert!(fw.post(4, &first));
    });
    s.run(c.flush(&s, 4)).unwrap();
    let mut q = c.channel::<4, _>(4, &s).unwrap();
    assert_eq!(q.take().unwrap().unwrap().tag, Some(next));
    assert_eq!(q.take().unwrap().unwrap().tag, Some(tag));
    assert_eq!(q.take(), Ok(None));
    assert_eq!(q.outstanding(), 0);
    s.with_device(|fw, _| fw.automatic = true);
    for i in 0..130 {
        let m = [i, 1, 2, 3];
        assert_eq!(s.run(q.call(&s, m)), Ok(m));
    }
}
#[test]
fn delayed_after_timeout() {
    let mut cfg = CONFIG;
    cfg.timeouts.response = Bound::new(us(10), us(1));
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let mut c = bind(s.mmio(), cfg).unwrap();
    c.start(&s).unwrap();
    s.with_device(|d, _| d.automatic = false);
    let mut q = c.channel::<4, _>(3, &s).unwrap();
    assert!(matches!(
        s.run(q.call(&s, [8, 1, 2, 3])),
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert_eq!(q.outstanding(), 1);
    s.with_device(|fw, _| {
        fw.progress();
        fw.automatic = true;
    });
    assert_eq!(s.run(q.call(&s, [9, 4, 5, 6])), Ok([9, 4, 5, 6]));
    assert_eq!(q.outstanding(), 0);
}
#[test]
fn stale() {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CONFIG).unwrap();
    c.start(&s).unwrap();
    s.with_device(|d, _| assert!(d.post(3, &[0x0001_000a, 1, 2, 3])));
    let mut q = c.channel::<4, _>(3, &s).unwrap();
    assert_eq!(
        s.run(q.call(&s, [10, 0, 0, 0])),
        Err(Error::Device(Fault::Sequence(1)))
    );
    assert_eq!(q.outstanding(), 0);
    assert_eq!(s.run(q.call(&s, [10, 0, 0, 0])), Ok([10, 0, 0, 0]));
}
#[test]
fn coalescing_and_explicit_poll() {
    let s = Sim::new(Firmware::default(), DMA_BASE);
    let mut c = bind(s.mmio(), CONFIG).unwrap();
    c.start(&s).unwrap();
    let irq = c.irq_handle().unwrap();
    s.with_device(|fw, _| {
        assert!(fw.post(7, &[1; 4]));
        assert!(fw.post(7, &[u32::MAX; 4]));
        assert!(fw.post(3, &[55; 4]));
    });
    assert!(s.irq_asserted());
    assert_eq!(c.on_irq(irq.take_irq().unwrap()), Ok(128));
    assert!(!s.irq_asserted());
    let mut ch = c.channel::<4, _>(7, &s).unwrap();
    assert_eq!(ch.take().unwrap().unwrap().words, [u32::MAX; 4]);
    assert_eq!(ch.take(), Ok(None));
    assert_eq!(
        ch.submit(&[1; 4]),
        Err(Error::Unsupported(Unsupported::ReceiveOnly))
    );
    c.polling(3, false).unwrap();
    assert!(s.irq_asserted());
    assert_eq!(c.on_irq(irq.take_irq().unwrap()), Ok(8));
    assert_eq!(
        c.channel::<4, _>(3, &s)
            .unwrap()
            .take()
            .unwrap()
            .unwrap()
            .words,
        [55; 4]
    );
    c.polling(7, true).unwrap();
    s.with_device(|fw, _| assert!(fw.post(7, &[2, 3, 4, 5])));
    assert!(!s.irq_asserted());
    assert_eq!(
        c.channel::<4, _>(7, &s)
            .unwrap()
            .take()
            .unwrap()
            .unwrap()
            .words,
        [2, 3, 4, 5]
    );
    c.stop(&s).unwrap();
}

#[test]
fn directory_errors() {
    for (field, v) in [
        (ID, 16),
        (ID, 7),
        (Q_LEN, u32::MAX - 1),
        (RX_BASE, 0x10_0000),
        (RX_REAR, 0x100),
        (TX_BASE, 0x1000),
        (TYPE, 8),
        (Q_ELEM_SIZE, 3),
    ] {
        let mut d = Firmware::default();
        d.set(TABLE, field, v);
        let sim = Sim::new(d, DMA_BASE);
        let mut ctl = bind(sim.mmio(), CONFIG).unwrap();
        assert!(ctl.start(&sim).is_err(), "{field:?} {v}");
        assert_eq!(ctl.state(), State::Attached);
        assert!(!sim.irq_asserted());
    }
    let mut d = Firmware::default();
    let rear = d.get(TABLE, TX_REAR);
    d.set(rear as usize, hw::Reg::new(0), 8);
    let sim = Sim::new(d, DMA_BASE);
    let mut ctl = bind(sim.mmio(), CONFIG).unwrap();
    assert_eq!(ctl.start(&sim), Err(Error::Device(Fault::Cursor(8))));
}
#[test]
fn exports() {
    let mut fw = Firmware::default();
    fw.export(b"dvfs", &[1, u32::MAX, 3]);
    fw.export(b"power_stats", &[4, 5, 6, 7]);
    let s = Sim::new(fw, DMA_BASE);
    let mut c = bind(s.mmio(), CONFIG).unwrap();
    c.start(&s).unwrap();
    assert_eq!(c.find(b"dv"), Ok(None));
    let data = c.find(b"dvfs").unwrap().unwrap();
    assert_eq!(data.bytes(), 12);
    let mut pair = [0; 2];
    c.read(&s, data, 4, &mut pair).unwrap();
    assert_eq!(pair, [u32::MAX, 3]);
    assert!(c.read(&s, data, 8, &mut pair).is_err());
    assert!(c.read(&s, data, 1, &mut pair).is_err());
    s.with_device(|fw, _| {
        let head = fw.get(0x900, BUFFERS);
        fw.set(head as usize, NEXT, head);
    });
    assert_eq!(c.find(b"missing"), Err(Error::Device(Fault::LinkedList)));
    c.after_reset(&s);
    assert_eq!(c.find(b"dvfs"), Err(Error::Invalid(Invalid::State)));
}
#[test]
fn all_tags() {
    let mut fw = Firmware::new(Echo);
    fw.add(5, Kind::Queue, 128, 1, true);
    let s = Sim::new(fw, DMA_BASE);
    let mut c = bind(s.mmio(), CONFIG).unwrap();
    c.start(&s).unwrap();
    let mut q = c.channel::<1, _>(5, &s).unwrap();
    for i in 1..=63 {
        assert_eq!(q.submit(&[1]).unwrap().unwrap().number(), i);
    }
    assert_eq!(q.submit(&[9]), Ok(None));
    let first = q.take().unwrap().unwrap().tag;
    assert_eq!(q.submit(&[9]).unwrap(), first);
}
#[test]
fn futures() {
    use hw::testing::{PresetMmio, assert_send};

    let regs = Firmware::default().presets();
    let h = hw::NopHal;
    let mut ctl = bind(PresetMmio(&regs), CONFIG).unwrap();
    ctl.start(&h).unwrap();
    {
        let f = ctl.flush(&h, 3);
        assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    let mut q = ctl.channel::<4, _>(3, &h).unwrap();
    let f = q.request(&h, [0; 4]);
    assert_send(&f);
    println!("request {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn bits(header in any::<u32>()){
        let n=Tag::parse(header).map_or(0,Tag::number);
        prop_assert_eq!(u32::from(n),(header>>16)&63);
    }
    #[test]
    fn geometry(start in any::<u32>(),limit in any::<u32>()){
        let r=Controller::new(hw::testing::ZeroMmio,hw::testing::ZeroMmio,Config::new(start,limit));
        if r.is_ok(){prop_assert!(u64::from(start)+188<=u64::from(limit));}
    }
}
