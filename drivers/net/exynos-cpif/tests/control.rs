//! Offset arithmetic, indirect tables, time and notifications.
mod common;
use common::*;
use cpif::{Command, Flags, Interrupt, Mode};
use exynos_cpif::{
    Buffers, Controller, Error, Event, Fault, Field, Invalid, Region, Signal, Source, TimeWords,
    status::HANDOVER,
};
use hw::{Field as Bits, time::ms};
use proptest::prelude::*;

#[test]
fn bad_layout_precedes_memory_writes() {
    let (s, c) = standard();
    let mut cfg = *c.config();
    assert_eq!(s.records().len(), 0);
    cfg.map.raw.cursors = cfg.map.fmt.cursors + 8;
    assert_eq!(
        Controller::new(c.into_buffers(), cfg).err(),
        Some(Invalid::Layout.into())
    );
    assert_eq!(s.records().len(), 0);
    for k in 0..12 {
        let mut cfg = config();
        match k {
            0 => cfg.map.fmt.tx = 0,
            1 => cfg.map.raw.tx = u32::MAX,
            2 => cfg.map.words.ap_status = cfg.map.words.ap_message,
            3 => cfg.map.words.table.base = 3,
            4 => cfg.map.words.handover = Some(u32::MAX),
            5 => cfg.map.srinfo.as_mut().unwrap().1 = BYTES,
            6 => cfg.map.capabilities.as_mut().unwrap().base = cfg.map.fmt.buffers,
            7 => cfg.map.priority.as_mut().unwrap().buffers = BYTES - 4,
            8 => {
                cfg.map.words.time = TimeWords::Split {
                    seconds: 80,
                    micros: 80,
                }
            }
            9 => cfg.map.indicator = Some(0),
            10 => cfg.map.log.as_mut().unwrap().bytes = 4,
            _ => cfg.map.raw.rx = u32::MAX,
        }
        assert!(cfg.validate(BYTES).is_err(), "case {k}");
    }
}
#[test]
fn dma_alignment_and_aliases() {
    use hw::{BusAddr, dma::HostDma};
    let cfg = config();
    for addr in [0, 4, 65536, 1, 5, u64::MAX - 3] {
        let mut a = vec![0; BYTES as usize];
        let mut b = [0; 256];
        let mem = Buffers {
            ipc: HostDma::new(&mut a[..], BusAddr(0)),
            msi: Some(HostDma::new(&mut b[..], BusAddr(addr))),
            gnss: None,
        };
        assert_eq!(
            Controller::new(mem, cfg).err(),
            Some(Invalid::Window.into())
        );
    }
    let mut huge = cfg;
    huge.map.raw.buffers = u32::MAX - 1024;
    assert!(huge.map.image(u32::MAX, 1).is_err());
    assert!(cfg.map.image(BYTES, 33 * 1024).is_err());
    huge = cfg;
    huge.map.srinfo.as_mut().unwrap().0.base = 65536;
    huge.validate(BYTES).unwrap();
    assert!(huge.map.image(BYTES, 1).is_err());
}
#[test]
fn fields_and_timing_validation() {
    let mut cfg = config();
    cfg.ap.crash = cfg.ap.host;
    assert_eq!(cfg.validate(BYTES), Err(Invalid::Field.into()));
    cfg = config();
    cfg.cp.modem.as_mut().unwrap().width = u32::MAX;
    assert_eq!(cfg.validate(BYTES), Err(Invalid::Field.into()));
    cfg = config();
    cfg.map.words.time = TimeWords::Packed {
        word: 40,
        seconds: Bits::new(0, 11),
        micros: Bits::new(12, 20),
    };
    assert_eq!(cfg.validate(BYTES), Err(Invalid::Field.into()));
    cfg = config();
    cfg.map.capabilities = None;
    cfg.caps = [1, 0];
    assert_eq!(cfg.validate(BYTES), Err(Invalid::Missing.into()));
    cfg = config();
    cfg.retries.diagnostic = 6;
    assert_eq!(cfg.validate(BYTES), Err(Invalid::Timing.into()));
    cfg = config();
    cfg.timeouts.image.poll = ms(0);
    assert_eq!(cfg.validate(BYTES), Err(Invalid::Timing.into()));
}
#[test]
fn indirect_tables_handover_and_status() {
    let (s, mut c) = standard();
    assert_eq!(c.prepare(&s, Mode::Boot, 4), Err(Invalid::Field.into()));
    assert_eq!(c.prepare(&s, Mode::Ipc, 1), Err(Invalid::State.into()));
    c.prepare(&s, Mode::Boot, 3).unwrap();
    let info = core::array::from_fn::<_, HANDOVER, _>(|i| (i as u8).wrapping_mul(3));
    c.handover(&s, &info).unwrap();
    c.update(&s, Field::Display, 1).unwrap();
    c.update(&s, Field::Host, 9).unwrap();
    let host = 3 << 6 | 1 << 18 | 9;
    assert_eq!(c.host_status(), host);
    assert_eq!(c.update(&s, Field::Display, 2), Err(Invalid::Field.into()));
    s.with_bus(|b| {
        assert_eq!(b.read_u32_le(BASE.offset(88)), 256);
        assert_eq!(b.read_u32_le(BASE.offset(96)), 128);
        assert_eq!(b.read_u32_le(BASE.offset(104)), 2048);
        assert_eq!(b.read_u32_le(BASE.offset(280)), host);
        let mut buf = [0; HANDOVER];
        b.read(BASE.offset(320), &mut buf);
        assert_eq!(info, buf);
        b.write_u32_le(BASE.offset(108), 29);
        b.write_u32_le(BASE.offset(104), 0x2000);
    });
    assert_eq!(c.indicator(&s), Some(29));
    assert_eq!(c.start(&s), Err(Fault::Control(104).into()));
    s.with_bus(|b| b.write_u32_le(BASE.offset(104), u32::MAX));
    assert_eq!(c.check_tables(&s), Err(Error::Gone));
    s.with_bus(|b| b.write_u32_le(BASE.offset(104), 2048));
    c.start(&s).unwrap();
    assert!(c.handover(&s, &info).is_err());
}
#[test]
fn both_time_layouts() {
    for split in [false, true] {
        let mut cfg = config();
        if split {
            cfg.map.words.time = TimeWords::Split {
                seconds: 40,
                micros: 44,
            };
        }
        let (s, mut c) = up_with(&cfg);
        c.set_time(&s, 7199, 999_999).unwrap();
        assert_eq!(c.set_time(&s, 0, 1_000_000), Err(Invalid::Field.into()));
        s.with_bus(|b| {
            let expected = if split { 3599 } else { 3599 + (999_999 << 12) };
            assert_eq!(b.read_u32_le(BASE.offset(296)), expected);
            if split {
                assert_eq!(b.read_u32_le(BASE.offset(300)), 999_999);
            }
        });
    }
}
#[test]
fn gnss_srinfo_and_log_ranges() {
    let (s, mut c) = standard();
    c.write_srinfo(&s, 510, b"ok").unwrap();
    assert_eq!(
        c.write_srinfo(&s, 511, b"no"),
        Err(Invalid::Length(2).into())
    );
    assert!(c.read_srinfo(&s, u32::MAX, &mut [0; 2]).is_err());
    c.load_gnss(&s, 1020, b"GNSS").unwrap();
    assert!(c.load_gnss(&s, 1021, b"lost").is_err());
    assert!(c.load_gnss(&s, 0, &[]).is_err());
    assert!(c.read_gnss(&s, u32::MAX, &mut [0]).is_err());
    let mut dst = [0; 4];
    c.read_srinfo(&s, 510, &mut dst[..2]).unwrap();
    assert_eq!(&dst[..2], b"ok");
    c.read_gnss(&s, 1020, &mut dst).unwrap();
    assert_eq!(&dst, b"GNSS");
    s.with_bus(|b| {
        b.write_u32_le(BASE.offset(768), 4);
        b.write(BASE.offset(772), b"log!");
    });
    assert_eq!(
        c.boot_log(&s, &mut dst[..3]),
        Err(Invalid::Buffer(4).into())
    );
    assert_eq!(c.boot_log(&s, &mut dst), Ok(4));
    assert_eq!(&dst, b"log!");
    s.with_bus(|b| b.write_u32_le(BASE.offset(768), 253));
    assert_eq!(c.boot_log(&s, &mut dst), Err(Fault::Log(253).into()));
    c.clear_log(&s).unwrap();
    assert_eq!(c.boot_log(&s, &mut dst), Ok(0));
}
#[test]
fn irq_capture_before_redelivery() {
    let (s, mut c) = up();
    let raw = 2 << 12 | 1 << 9 | 1 << 5 | 4;
    s.with_device(|m, cx| m.status(cx, raw)).unwrap();
    assert_eq!(s.asserted_vectors(), [1]);
    let sample = c.take_irq(&s, Source::Status).unwrap();
    assert_eq!(sample.source(), Source::Status);
    assert_eq!(sample.raw(), raw);
    s.with_device(|m, cx| m.status(cx, 0)).unwrap();
    let Event::Status(Source::Status, status) = c.on_irq(&s, sample).unwrap() else {
        panic!()
    };
    assert_eq!(status.modem, Some(4));
    assert_eq!(status.rat, Some(2));
    assert_eq!(status.wake, Some(1));
    assert_eq!(status.active, Some(1));
    assert!(c.paused());
    assert!(!c.status(&s).unwrap().paused);
    assert!(!c.send(&s, 1, b"paused").unwrap());
    assert!(c.send_with(&s, 1, b"ack", true, None).unwrap());
    assert!(c.send(&s, 245, b"control").unwrap());
    irq(&s, &mut c, Source::Status).unwrap();
    assert!(!c.paused());
    assert!(c.send(&s, 1, b"resumed").unwrap());
    s.with_device(|m, cx| m.status(cx, u32::MAX)).unwrap();
    assert_eq!(c.take_irq(&s, Source::Wake), Err(Error::Gone));
    assert_eq!(c.status(&s), Err(Error::Gone));
}
#[test]
fn deferred_notifications_do_not_overwrite_prior_batches() {
    let (s, mut c) = up();
    c.notify(Flags::SEND_RAW).unwrap();
    c.signal(Signal::LinkAck).unwrap();
    c.signal(Signal::Wake).unwrap();
    let n = c.publish(&s).unwrap().unwrap();
    assert_eq!(n.message(), Some(Interrupt::Data(Flags::SEND_RAW)));
    c.notify(Flags::SEND_RAW).unwrap();
    c.notify(Flags::SEND_FMT).unwrap();
    assert_eq!(c.publish(&s), Ok(Some(n)));
    assert_eq!(bell(&s, &mut c), n);
    let m = bell(&s, &mut c);
    assert_eq!(
        m.message(),
        Some(Interrupt::Data(Flags::SEND_RAW | Flags::SEND_FMT))
    );
    assert_eq!(c.notified(&s, n), Err(Invalid::Stale.into()));
    assert_eq!(bell(&s, &mut c).signal(), Signal::Wake);
    assert_eq!(bell(&s, &mut c).signal(), Signal::LinkAck);
    assert!(!c.pending());
    assert_eq!(c.publish(&s), Ok(None));
    assert!(c.signal(Signal::Message).is_err());
    assert!(c.notify(Flags(0x80)).is_err());
}
#[test]
fn malformed_mailbox_and_removal() {
    let (s, mut c) = up();
    let at = BASE.offset(272);
    s.with_bus(|b| b.write_u32_le(at, 0x21));
    assert_eq!(
        irq(&s, &mut c, Source::Message),
        Err(Fault::Mailbox(0x21).into())
    );
    s.with_bus(|b| b.write_u32_le(at, u32::MAX));
    assert_eq!(c.take_irq(&s, Source::Message), Err(Error::Gone));
    command(&s, Command::RequestTime);
    assert_eq!(msg(&s, &mut c), Event::Command(Command::RequestTime));
    command(&s, Command::InitStart);
    assert_eq!(
        irq(&s, &mut c, Source::Message),
        Err(Fault::Command(Command::InitStart).into())
    );
    s.with_device(|m, cx| {
        m.vanish();
        assert_eq!(
            m.bell(cx, Signal::Message),
            Err(exynos_cpif_model::Error::Gone)
        );
    });
    c.lost(&s);
    assert!(c.publish(&s).is_err());
    assert!(c.send(&s, 245, b"stale").is_err());
}
proptest! {
    #[test]
    fn checked_subregions_do_not_wrap(offset in any::<u32>(),bytes in any::<u32>(),index in any::<u32>(),len in any::<u32>()){
        let r=Region{offset,bytes};
        if let Ok(at)=r.check(index,len as usize){
            prop_assert!(len>0);
            prop_assert_eq!(at as u64,u64::from(offset)+u64::from(index));
            prop_assert!(at as u64+u64::from(len)<=u64::from(offset)+u64::from(bytes));
            prop_assert!(offset.checked_add(bytes).is_some());
        }
    }
}
