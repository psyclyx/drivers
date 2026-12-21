//! Host cursors, wrap, shared strides, text bounds and unstable producers.
use gs_acpm::{
    Error, Fault, Invalid,
    log::{Cursor, Record, Source},
    regs,
};
use gs_acpm_model::{CONFIG, Firmware, Injection, bind};
use hw::Reg;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

const INIT: usize = CONFIG.init as usize;

#[test]
fn independent_logs() {
    let mut fw = Firmware::default();
    fw.add_log(Source::Normal, 4, 24);
    fw.add_log(Source::Preempt, 3, 24);
    let normal = |n| Record([n, 4, 5, 6]);
    let raw = Record([u32::MAX; 4]);
    fw.log(Source::Preempt, raw);
    let rear = fw.get(INIT, regs::LOG_BUF_REAR) as usize;
    fw.set(rear, Reg::new(0), 1);
    for n in 0..3 {
        fw.log(Source::Normal, normal(n));
    }
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    let mut p = Cursor::new(Source::Preempt);
    let mut q = Cursor::new(Source::Normal);
    let mut out = [Record::default(); 5];
    assert_eq!(
        ctl.read_log(&s, &mut p, &mut out),
        Err(Error::Invalid(Invalid::State))
    );
    ctl.start(&s).unwrap();
    assert_eq!(ctl.read_log(&s, &mut q, &mut out[..2]), Ok(Some(2)));
    assert_eq!(out[..2], [normal(0), normal(1)]);
    assert_eq!(q.position(), 2);
    assert_eq!(ctl.read_log(&s, &mut p, &mut out), Ok(Some(1)));
    assert_eq!(out[0], raw);
    assert!(out[0].raw() && out[0].error());
    assert_eq!(ctl.log_text(&s, out[0], &mut []), Ok(None));
    assert_eq!(ctl.read_log(&s, &mut p, &mut out), Ok(Some(0)));
    s.with_device(|d, _| {
        assert_eq!(d.get(rear, Reg::new(0)), 1);
        d.log(Source::Normal, normal(3));
        d.log(Source::Normal, normal(4));
    });
    assert_eq!(ctl.read_log(&s, &mut q, &mut out), Ok(Some(3)));
    assert_eq!(out[..3], [normal(2), normal(3), normal(4)]);
    assert_eq!(q.position(), 1);
    assert_eq!(p.position(), 1);
}

#[test]
fn unaligned_text_and_dump() {
    let mut fw = Firmware::default();
    let end = CONFIG.bytes as usize - 8;
    let words = [u32::from_le_bytes(*b"---A"), u32::from_le_bytes(*b"BC%\0")];
    for (i, v) in words.into_iter().enumerate() {
        fw.set(end, Reg::new(4 * i), v);
    }
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    let record = Record([0x3400_0031, 7, 0xca00_fffb, 1]);
    let mut out = [0; 3];
    assert_eq!(record.id(), 3);
    assert!(record.error() && !record.raw());
    assert_eq!(
        ctl.log_text(&s, record, &mut out),
        Err(Error::Invalid(Invalid::Size))
    );
    let mut full = [0; 4];
    assert_eq!(
        ctl.log_text(&s, record, &mut full),
        Ok(Some(b"ABC%".as_slice()))
    );
    let mut dump = [0; 2];
    ctl.ramdump(&s, end as u32, &mut dump).unwrap();
    assert_eq!(dump, words);
    for start in [CONFIG.bytes - 4, 1, u32::MAX - 3] {
        assert_eq!(
            ctl.ramdump(&s, start, &mut dump),
            Err(Error::Device(Fault::Region))
        );
    }
    s.with_device(|d, _| d.set(end, Reg::new(4), u32::MAX));
    assert_eq!(
        ctl.log_text(&s, record, &mut [0; 9]),
        Err(Error::Device(Fault::Region))
    );
}

#[test]
fn malformed_directory_and_producer_lap() {
    let mut fw = Firmware::default();
    fw.add_log(Source::Preempt, 4, 16);
    let front = fw.get(INIT, regs::PREEMPT_LOG_BUF_FRONT) as usize;
    for n in 0..3 {
        fw.log(Source::Preempt, Record([n; 4]));
    }
    let s = Sim::new(fw, DMA_BASE);
    let mut ctl = bind(s.mmio(), CONFIG).unwrap();
    ctl.start(&s).unwrap();
    let mut p = Cursor::new(Source::Preempt);
    let mut out = [Record::default(); 3];
    assert_eq!(
        ctl.read_log(&s, &mut Cursor::new(Source::Normal), &mut out),
        Ok(None)
    );
    assert_eq!(ctl.read_log(&s, &mut p, &mut out[..2]), Ok(Some(2)));
    s.with_device(|d, _| {
        d.log(Source::Preempt, Record([3; 4]));
        d.log(Source::Preempt, Record([4; 4]));
        d.inject(Some(Injection::Mutate {
            offset: front,
            remaining: 1,
        }));
    });
    assert_eq!(
        ctl.read_log(&s, &mut p, &mut out),
        Err(Error::Device(Fault::Unstable))
    );
    assert_eq!(p.position(), 2);
    s.with_device(|d, _| d.set(front, Reg::new(0), 4));
    assert_eq!(
        ctl.read_log(&s, &mut p, &mut out),
        Err(Error::Device(Fault::Cursor(4)))
    );
    for (reg, value, err) in [
        (regs::LOG_ENTRY_SIZE, 14, Fault::Directory),
        (regs::LOG_ENTRY_SIZE, 1 << 31, Fault::Region),
        (regs::LOG_ENTRY_SIZE, 18, Fault::Directory),
        (regs::PREEMPT_LOG_DATA, CONFIG.init, Fault::Directory),
        (regs::PREEMPT_LOG_DATA, front as u32, Fault::Directory),
        (regs::PREEMPT_LOG_DATA, CONFIG.bytes - 4, Fault::Region),
    ] {
        s.with_device(|d, _| {
            d.set(INIT, regs::LOG_ENTRY_SIZE, 16);
            d.set(INIT, reg, value);
        });
        assert_eq!(ctl.read_log(&s, &mut p, &mut out), Err(Error::Device(err)));
    }
}

proptest! {
    #[test]
    fn full_tick_range(t in 0..(1u64<<56)) {
        let record=Record([t as u32 & 0xff_ffff,(t>>24) as u32,0,0]);
        prop_assert_eq!(record.ticks(),Some(t));
        prop_assert_eq!(record.nanos(),Some((u128::from(t)*20_345/1000) as u64));
    }
}
