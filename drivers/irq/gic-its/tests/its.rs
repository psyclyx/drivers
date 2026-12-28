//! Messages of devices through the tables in memory.
mod common;
use common::*;
use gic_its::{
    Config, Error, Event, Fault, Invalid, Lpis, Place, Properties, State, Unsupported, Wait,
};
use gic_its_model::{ItsModel, PHYS, Parts};
use hw::time::{ms, us};
use proptest::prelude::*;

/// The PCIe root port of the phone: `msi-map` gives the numbers 0x1400
/// and 0x1401.
#[test]
fn messages_arrive() {
    let sim = sim(Parts::default());
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    assert_eq!(w.its.state(), State::Running);
    assert!(w.its.shareable());
    let d = w.device(&sim, 0x1400, 5).unwrap();
    assert_eq!((d.id(), d.events()), (0x1400, 8));
    // Its neighbour uses the same page.
    assert_eq!(w.its.place(0x1401), Place::Ready);
    let e = w.event(&sim, &d, 3, 1).unwrap();
    assert_eq!(e.cpu(), Some(1));
    let m = w.its.message(&e);
    assert_eq!((m.address, m.data), (PHYS + 0x1_0040, 3));
    message(&sim, 0x1400, 3);
    assert_eq!(pending(&sim, 1), [8195]);
    assert_eq!(pending(&sim, 0), []);
    assert_eq!(faults(&sim).len(), 0);
}
#[test]
fn moves_masks_and_clears() {
    let sim = sim(Parts {
        by_address: true,
        ..Parts::default()
    });
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    let d = w.device(&sim, 0x60, 1).unwrap();
    let mut e = w.event(&sim, &d, 1, 0).unwrap();
    run(&sim, w.its.set_pending(&sim, &e, true)).unwrap();
    assert_eq!(pending(&sim, 0), [8193]);
    // It takes its pending state along.
    run(&sim, w.its.move_event(&sim, &mut e, 1)).unwrap();
    assert_eq!((pending(&sim, 0), pending(&sim, 1)), (vec![], vec![8193]));
    // The redistributor sees a mask only once it is told.
    w.properties.set(&sim, 8193, false).unwrap();
    assert_eq!(pending(&sim, 1), [8193]);
    run(&sim, w.its.invalidate(&sim, &e)).unwrap();
    assert_eq!(pending(&sim, 1), []);
    // The same without the ITS.
    w.properties.set(&sim, 8193, true).unwrap();
    let lpis = lpis(&mmio, Config::new(PHYS), 1).unwrap();
    run(&sim, lpis.invalidate(&sim, 8193)).unwrap();
    assert_eq!(pending(&sim, 1), [8193]);
    run(&sim, w.its.set_pending(&sim, &e, false)).unwrap();
    assert_eq!(pending(&sim, 1), []);
    run(&sim, w.its.unmap_event(&sim, &mut e)).unwrap();
    assert_eq!(e.cpu(), None);
    assert_eq!(faults(&sim).len(), 0);
    message(&sim, 0x60, 1);
    assert_eq!(faults(&sim).len(), 1);
}
#[test]
fn tables_of_all_kinds() {
    for page in 0..3 {
        for two_levels in [false, true] {
            for shareable in [false, true] {
                let sim = sim(Parts {
                    page,
                    two_levels,
                    shareable,
                    ..Parts::default()
                });
                let mmio = sim.mmio();
                let mut w = up(&sim, &mmio).unwrap();
                assert_eq!(w.its.shareable(), shareable);
                let id = 0xffff;
                // 256 pages of 4 KiB hold 2^17 entries of 8 bytes.
                assert!(w.its.place(id) != Place::OutOfRange, "page {page}");
                let paged = w.its.place(id) != Place::Ready;
                assert_eq!(paged, two_levels, "page {page}");
                let d = w.device(&sim, id, 32).unwrap();
                w.event(&sim, &d, 31, 0).unwrap();
                message(&sim, id, 31);
                assert_eq!(pending(&sim, 0), [8223]);
                assert_eq!(faults(&sim).len(), 0);
            }
        }
    }
}
#[test]
fn large_flat_table_holds_fewer_devices() {
    let sim = sim(Parts {
        page: 0,
        two_levels: false,
        device_bits: 20,
        ..Parts::default()
    });
    let mmio = sim.mmio();
    let w = up(&sim, &mmio).unwrap();
    assert_eq!(w.its.place((1 << 17) - 1), Place::Ready);
    assert_eq!(w.its.place(1 << 17), Place::OutOfRange);
}
#[test]
fn not_coherent_by_request() {
    let sim = sim(Parts::default());
    let mmio = sim.mmio();
    let cfg = Config {
        coherent: false,
        ..Config::new(PHYS)
    };
    let w = up_with(&sim, &mmio, cfg).unwrap();
    assert!(!w.its.shareable());
    assert_eq!(faults(&sim).len(), 0);
}
#[test]
fn suspend_keeps_mappings() {
    for inside in [0, 2] {
        let sim = sim(Parts {
            inside,
            ..Parts::default()
        });
        let mmio = sim.mmio();
        let mut w = up(&sim, &mmio).unwrap();
        let d = w.device(&sim, 7, 4).unwrap();
        let e = w.event(&sim, &d, 2, 1).unwrap();
        run(&sim, w.its.suspend(&sim)).unwrap();
        assert_eq!(w.its.state(), State::Suspended);
        let r = run(&sim, w.its.invalidate(&sim, &e));
        assert_eq!(r, Err(Invalid::State.into()));
        // The power goes: registers and what the ITS kept inside.
        sim.with_device(|m, _| {
            let fresh = ItsModel::new(m.parts);
            let rds = core::mem::replace(m, fresh);
            m.take_redistributors(rds);
        });
        run(&sim, w.its.resume(&sim)).unwrap();
        message(&sim, 7, 2);
        assert_eq!(pending(&sim, 1), [8194], "{inside}");
        assert_eq!(faults(&sim).len(), 0);
    }
}
#[test]
fn stop_gives_the_memory_back() {
    let sim = sim(Parts::default());
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    let mut d = w.device(&sim, 7, 4).unwrap();
    let mut e = w.event(&sim, &d, 2, 1).unwrap();
    d = d.into_buffer().err().unwrap();
    let r = run(&sim, w.its.map_device(&sim, &mut d));
    assert_eq!(r, Err(Invalid::Mapping.into()));
    run(&sim, w.its.stop(&sim)).unwrap();
    assert_eq!(w.its.state(), State::Quiet);
    run(&sim, w.its.unmap_event(&sim, &mut e)).unwrap();
    run(&sim, w.its.unmap_device(&sim, &mut d)).unwrap();
    assert!(d.into_buffer().is_ok());
    let all = w.its.into_buffers();
    assert!(all.queue.is_some() && all.pages[0].is_some());
    assert_eq!(all.tables.iter().flatten().count(), 2);
    assert_eq!(faults(&sim).len(), 0);
}
#[test]
fn unmapped_devices_free_their_table() {
    let sim = sim(Parts::default());
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    let mut d = w.device(&sim, 7, 4).unwrap();
    run(&sim, w.its.unmap_device(&sim, &mut d)).unwrap();
    let r = run(&sim, w.its.unmap_device(&sim, &mut d));
    assert_eq!(r, Err(Invalid::Mapping.into()));
    let mut e = Event::new(0, 8192);
    let r = run(&sim, w.its.map_event(&sim, &d, &mut e, 0));
    assert_eq!(r, Err(Invalid::Mapping.into()));
    // And can come back.
    run(&sim, w.its.map_device(&sim, &mut d)).unwrap();
    assert_eq!(faults(&sim).len(), 0);
}
/// A dropped command leaves the table with the ITS until it is unmapped.
#[test]
fn a_dropped_map_keeps_the_table() {
    let sim = sim(Parts {
        delay: us(50),
        ..Parts::default()
    });
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    let d = w.device(&sim, 7, 4).unwrap();
    let (_, bytes) = w.its.table_for(4);
    let mut other = w.its.device(8, 4, sim.alloc(bytes, 256)).ok().unwrap();
    let r = sim.run_within(us(10), w.its.map_device(&sim, &mut other));
    assert!(r.is_none());
    other = other.into_buffer().err().unwrap();
    let mut e = Event::new(1, 8200);
    let r = sim.run_within(us(20), w.its.map_event(&sim, &d, &mut e, 0));
    assert!(r.is_none());
    assert_eq!(e.cpu(), None);
    let r = run(&sim, w.its.move_event(&sim, &mut e, 1));
    assert_eq!(r, Err(Invalid::Mapping.into()));
    run(&sim, w.its.unmap_event(&sim, &mut e)).unwrap();
    run(&sim, w.its.unmap_device(&sim, &mut other)).unwrap();
    assert!(other.into_buffer().is_ok());
    assert_eq!(faults(&sim).len(), 0);
}
#[test]
fn the_queue_wraps() {
    let sim = sim(Parts::default());
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    let d = w.device(&sim, 7, 4).unwrap();
    let e = w.event(&sim, &d, 2, 1).unwrap();
    // Two commands each, 2048 entries.
    for _ in 0..1100 {
        run(&sim, w.its.invalidate(&sim, &e)).unwrap();
        sim.clear_trace();
    }
    message(&sim, 7, 2);
    assert_eq!(pending(&sim, 1), [8194]);
    assert_eq!(faults(&sim).len(), 0);
}
#[test]
fn hardware_that_does_not_answer() {
    let fails = |parts: Parts| {
        let sim = sim(parts);
        let mmio = sim.mmio();
        up(&sim, &mmio).err()
    };
    let timeout = |e: Option<Error>, w: Wait| match e {
        Some(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, w),
        e => panic!("{e:?}"),
    };
    let ok = Parts::default();
    timeout(fails(Parts { stuck: true, ..ok }), Wait::Commands);
    timeout(fails(Parts { busy: true, ..ok }), Wait::Quiescent);
    let e = fails(Parts {
        forgets: Some(1),
        ..ok
    });
    assert_eq!(e, Some(Fault::Table { index: 1 }.into()));
    let iidr = 0xa100_134c;
    let e = fails(Parts { iidr, ..ok });
    assert_eq!(e, Some(Unsupported::Erratum { iidr }.into()));
    // LPIs left on by a boot loader.
    let on = |off| Parts {
        lpis_on: Some(off),
        ..ok
    };
    assert_eq!(fails(on(true)), None);
    assert_eq!(fails(on(false)), Some(Fault::LpisStuck.into()));
}
#[test]
fn a_suspend_that_fails_goes_on() {
    let sim = sim(Parts::default());
    let mmio = sim.mmio();
    let mut w = up(&sim, &mmio).unwrap();
    let d = w.device(&sim, 7, 4).unwrap();
    let e = w.event(&sim, &d, 0, 0).unwrap();
    sim.with_device(|m, _| m.parts.busy = true);
    assert!(run(&sim, w.its.suspend(&sim)).is_err());
    assert_eq!(w.its.state(), State::Running);
    run(&sim, w.its.invalidate(&sim, &e)).unwrap();
    // Commands that never finish end in a timeout too, also for space.
    sim.with_device(|m, _| m.parts.stuck = true);
    for _ in 0..2 {
        let from = sim.now();
        let r = run(&sim, w.its.invalidate(&sim, &e));
        assert!(matches!(r, Err(Error::Timeout { .. })));
        assert!(sim.now().since(from) < ms(1001));
    }
}
#[test]
fn bad_requests() {
    let sim = sim(Parts {
        direct: false,
        ..Parts::default()
    });
    let mmio = sim.mmio();
    let state = Err(Invalid::State.into());
    let mut its = Unit::new(&mmio, Config::new(PHYS));
    assert_eq!(run(&sim, its.stop(&sim)), state);
    assert_eq!(run(&sim, its.resume(&sim)), state);
    let small = |align| sim.alloc(0x800, align);
    let r = its.start(&sim, small(8), [const { None }; 8]);
    assert_eq!(r, state);
    let mut w = up(&sim, &mmio).unwrap();
    assert!(run(&sim, w.its.probe(&sim)).is_err());
    let cpu = Err(Invalid::Cpu { cpu: 2 }.into());
    let r = run(&sim, w.its.map_collection(&sim, 2, ItsModel::target(0)));
    assert_eq!(r, cpu);
    assert_eq!(w.its.place(0x1_0000), Place::OutOfRange);
    let r = w.its.add_page(&sim, 0x1400, small(8)).unwrap_err();
    assert_eq!(r.0, Invalid::Buffer.into());
    let mut d = w.its.device(0x1400, 1, small(256)).ok().unwrap();
    let page = Err(Invalid::Page { device: 0x1400 }.into());
    assert_eq!(run(&sim, w.its.map_device(&sim, &mut d)), page);
    let r = w.its.device(1, 1 << 16, small(256)).err().map(|e| e.0);
    assert_eq!(r, Some(Invalid::Buffer.into()));
    let d = w.device(&sim, 1, 3).unwrap();
    let mut e = Event::new(4, 8192);
    let r = run(&sim, w.its.map_event(&sim, &d, &mut e, 0));
    assert_eq!(r, Err(Invalid::Event { event: 4 }.into()));
    let mut e = Event::new(0, 40);
    let r = run(&sim, w.its.map_event(&sim, &d, &mut e, 0));
    assert_eq!(r, Err(Invalid::Lpi { lpi: 40 }.into()));
    let mut e = Event::new(0, 8192);
    assert_eq!(run(&sim, w.its.map_event(&sim, &d, &mut e, 2)), cpu);
    let mapping = Err(Invalid::Mapping.into());
    assert_eq!(run(&sim, w.its.unmap_event(&sim, &mut e)), mapping);
    assert_eq!(run(&sim, w.its.invalidate(&sim, &e)), mapping);
    let lpi = 1 << 16;
    let r = w.properties.set(&sim, lpi, true);
    assert_eq!(r, Err(Invalid::Lpi { lpi }.into()));
    let big = || sim.alloc(0x1_0000, 0x1_0000);
    let new = |buf, bits, priority| Properties::new(buf, bits, priority).err().map(|e| e.0);
    assert_eq!(new(big(), 16, 0xa1), Some(Invalid::Priority.into()));
    assert_eq!(new(big(), 13, 0xa0), Some(Unsupported::Lpis.into()));
    assert_eq!(new(small(64), 16, 0xa0), Some(Invalid::Buffer.into()));
    let lpis: Lpis<_, Buf> = lpis(&mmio, Config::new(PHYS), 0).unwrap();
    let r = run(&sim, lpis.invalidate(&sim, 8192));
    assert_eq!(r, Err(Unsupported::Direct.into()));
    assert_eq!(faults(&sim).len(), 0);
}
proptest! {
    // After any calls every event arrives exactly where it was sent.
    #[test]
    fn events_go_where_they_were_sent(steps in prop::collection::vec((0u8..5, 0usize..6, 0u16..2), 1..40)) {
        let sim = sim(Parts::default());
        let mmio = sim.mmio();
        let mut w = up(&sim, &mmio).unwrap();
        let devices = [w.device(&sim, 0x1400, 2).unwrap(), w.device(&sim, 0x60, 4).unwrap()];
        let place = |i: usize| if i < 2 { (0, i as u32) } else { (1, i as u32 - 2) };
        let mut events: Vec<Event> = (0..6).map(|i| Event::new(place(i).1, 9000 + i as u32)).collect();
        let mut want = [None; 6];
        for (what, i, cpu) in steps {
            let (d, e) = (&devices[place(i).0], &mut events[i]);
            let was = want[i].is_some();
            let r = match what {
                0 | 1 => {
                    let r = run(&sim, w.its.map_event(&sim, d, e, cpu));
                    prop_assert_eq!(r.is_ok(), !was);
                    if r.is_ok() {
                        w.properties.set(&sim, e.lpi(), true).unwrap();
                        run(&sim, w.its.invalidate(&sim, e)).unwrap();
                        want[i] = Some(cpu);
                    }
                    continue;
                }
                2 | 3 => {
                    let r = run(&sim, w.its.move_event(&sim, e, cpu));
                    if was { want[i] = Some(cpu); }
                    r
                }
                _ => {
                    want[i] = None;
                    run(&sim, w.its.unmap_event(&sim, e))
                }
            };
            prop_assert_eq!(r.is_ok(), was);
        }
        for (i, cpu) in want.into_iter().enumerate() {
            prop_assert_eq!(events[i].cpu(), cpu);
            if cpu.is_some() {
                message(&sim, devices[place(i).0].id(), place(i).1);
            }
        }
        for cpu in 0..2u16 {
            let all: Vec<u32> = (0..6).filter(|&i| want[i] == Some(cpu)).map(|i| 9000 + i as u32).collect();
            prop_assert_eq!(pending(&sim, cpu.into()), all);
        }
        prop_assert_eq!(faults(&sim).len(), 0);
    }
}
