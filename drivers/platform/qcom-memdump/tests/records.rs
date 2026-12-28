//! Reservation, handoff, terminal states and word-command encoding.
mod common;
use common::{CFG, RECORDS, region};
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, testing::ZeroMmio, time::ms};
use proptest::prelude::*;
use qcom_memdump::{
    Controller, Error, Fault, Invalid, Record, Request, State,
    cpu::{Bank, Command, Plan, special},
    regs, wire,
};
use qcom_memdump_model::{Injection, Model, ModelConfig, provider};
use sim::{DMA_BASE, Interruption, Sim, SimDma};

fn attach(s: &Sim<Model>) -> Controller<'static, sim::SimMmio<Model>, SimDma<Model>> {
    Controller::new(s.mmio(), region(s), CFG)
        .map_err(|e| e.0)
        .unwrap()
}
#[test]
fn geometry() {
    assert_eq!(
        (wire::ENTRY, wire::TABLE, wire::HEADER, wire::FIRST),
        (48, 16_136, 64, 32_272)
    );
    assert_eq!(wire::required(&RECORDS), Ok(36_864));
    assert_eq!(wire::required(&[]), Ok(32_768));
    let bad = |r: Record<'_>, e: Invalid| assert_eq!(wire::required(&[r]), Err(e.into()));
    for bytes in [0, 1, 3, 5, u32::MAX] {
        bad(
            Record {
                bytes,
                ..RECORDS[0]
            },
            Invalid::Size,
        );
    }
    for name in ["bad\0name", "12345678901234567890123456789012"] {
        bad(Record { name, ..RECORDS[0] }, Invalid::Name);
    }
    assert!(wire::required(&[RECORDS[0]; wire::MAX_ENTRIES]).is_ok());
    assert_eq!(
        wire::required(&[RECORDS[0]; wire::MAX_ENTRIES + 1]),
        Err(Invalid::Capacity.into())
    );
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = CFG;
    cfg.imem_bytes = regs::WINDOW - 1;
    let (e, buf) = Controller::new(s.mmio(), region(&s), cfg).err().unwrap();
    assert_eq!(e, Invalid::Window.into());
    assert_eq!(s.records().len(), 0);
    for addr in [0, 0x1001, u64::MAX - 4095] {
        let b = HostDma::new(vec![0; buf.len()], BusAddr(addr));
        assert_eq!(
            Controller::new(s.mmio(), b, CFG).err().unwrap().0,
            Invalid::Address.into()
        );
    }
    let b = s.alloc(4096, 4096);
    assert_eq!(
        Controller::new(s.mmio(), b, CFG).err().unwrap().0,
        Invalid::Capacity.into()
    );
}
#[test]
fn registration_and_output() {
    let s = Sim::new(Model::default(), BusAddr(0x0003_0000_0000));
    let mut c = attach(&s);
    let mut op = provider(&s);
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.payload(0).err(), Some(Invalid::State.into()));
    assert_eq!(s.run(c.start(&s, &mut op)), Err(Invalid::State.into()));
    c.prepare(&s).unwrap();
    let a = c.slot(0).unwrap();
    let b = c.slot(1).unwrap();
    assert_eq!(a.offset, wire::FIRST + 64);
    assert_eq!(a.payload.end() + 64, b.payload.addr.0);
    assert_eq!(c.slot(2), Err(Invalid::Index.into()));
    s.run(c.start(&s, &mut op)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.payload(1).err(), Some(Invalid::State.into()));
    let mut c = c.into_buffer().err().unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.window(), (c.region().base, c.region().size));
        assert_eq!(m.lease(), Some(c.region()));
        assert_eq!(m.records()[0].id, 0x160);
        assert_eq!(&m.records()[0].name[..7], b"sample\0");
        assert_eq!(m.records()[1].payload.base, b.payload.addr.0);
        assert!(!m.capture(cx, 2, &[0; 4]));
        assert!(!m.capture(cx, 0, &[0; 65]));
        assert!(m.capture(cx, 0, b"DONE"));
    });
    s.run(c.stop(&s, &mut op)).unwrap();
    s.run(c.stop(&s, &mut op)).unwrap();
    s.with_device(|m, _| {
        assert!(m.valid() && m.lease().is_none());
        assert_eq!(m.window(), (0, 0));
        assert_eq!(m.requests().len(), 2);
    });
    let buf = c.into_buffer().ok().unwrap();
    assert_eq!(buf.read_u32_le(a.offset), u32::from_le_bytes(*b"DONE"));
    assert_eq!(buf.read_u32_le(b.offset), 0);
}
#[test]
fn cpu_recipe() {
    let bank = Bank::new(0x80, 0x100).unwrap();
    let per_cpu = [bank.read(4, 4).unwrap(), bank.read(8, 12).unwrap()];
    let system = [
        bank.repeat(0, 6).unwrap(),
        Command::delay(9).unwrap(),
        bank.write(16, 0x1234).unwrap(),
    ];
    let plan = Plan {
        cpus: 4,
        slots: 3,
        per_cpu: &per_cpu,
        system: &system,
    };
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = attach(&s);
    c.prepare(&s).unwrap();
    let mut view = c.payload(1).unwrap();
    let layout = plan.encode(&mut view).unwrap();
    assert_eq!(layout.system_word, 11);
    assert_eq!(layout.output, 72);
    assert_eq!(layout.end, 168);
    let words = [
        0x00c0_ffee,
        2,
        11,
        72,
        0x85,
        0x88,
        12,
        0,
        0,
        0,
        0,
        0x83,
        0x0200_0006,
        3,
        0x0100_0009,
        0x92,
        0x1234,
        0,
    ];
    for (i, w) in words.into_iter().enumerate() {
        assert_eq!(view.read_u32_le(i * 4), w);
    }
    assert_eq!(view.read_u32_le(layout.output as usize), 0xdede_dede);
    assert_eq!(view.read_u32_le(508), 0xdede_dede);
}
#[test]
fn bad_recipes_are_atomic() {
    let b = Bank::new(0, 16).unwrap();
    assert!(Bank::new(0, 0).is_err());
    assert!(Bank::new(u32::MAX - 3, 8).is_err());
    for (off, size) in [(0, 0), (0, 8), (3, 4), (4, 6), (16, 4), (4, u32::MAX - 3)] {
        assert_eq!(b.read(off, size), Err(Invalid::Command.into()));
    }
    assert!(b.repeat(4, 0).is_err());
    assert!(b.repeat(4, 1 << 24).is_err());
    assert!(Command::delay(1 << 24).is_err());
    let mut img = HostDma::new([0x77; 32], DMA_BASE);
    let ops = [b.repeat(0, 4).unwrap()];
    let valid = Plan {
        slots: 1,
        cpus: 1,
        per_cpu: &ops,
        system: &[],
    };
    for plan in [
        valid,
        Plan { cpus: 0, ..valid },
        Plan { slots: 0, ..valid },
        Plan {
            cpus: u32::MAX,
            ..valid
        },
        Plan {
            slots: u32::MAX,
            ..valid
        },
    ] {
        assert!(plan.encode(&mut img).is_err());
        assert_eq!(img.bytes(), [0x77; 32]);
    }
}
#[test]
fn occupied_and_replaced() {
    let cfg = ModelConfig {
        pointer: 0x1000,
        size: 0x1000,
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = attach(&s);
    assert_eq!(c.prepare(&s), Err(Fault::Busy.into()));
    s.with_device(|d, _| d.reset());
    c.prepare(&s).unwrap();
    s.run(c.start(&s, &mut provider(&s))).unwrap();
    s.with_device(|d, _| d.inject(Injection::Replace(0x2000)));
    assert_eq!(
        s.run(c.stop(&s, &mut provider(&s))),
        Err(Fault::Changed.into())
    );
    s.with_device(|m, _| {
        assert_eq!(m.window().0, 0x2000);
        assert!(m.lease().is_some());
        m.reset();
    });
    c.after_reset(&s);
    assert!(c.into_buffer().is_ok());
}
#[test]
fn publication_failure_and_recovery() {
    for damage in [
        Injection::IgnorePointer(true),
        Injection::IgnoreSize(true),
        Injection::Refuse(Kind::Timeout),
    ] {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = attach(&s);
        c.prepare(&s).unwrap();
        s.with_device(|m, _| m.inject(damage));
        let e = s.run(c.start(&s, &mut provider(&s))).unwrap_err();
        if matches!(damage, Injection::Refuse(_)) {
            assert_eq!(e, Fault::Bridge(Kind::Timeout).into());
        } else {
            assert_eq!(e, Fault::Readback.into());
        }
        let mut c = c.into_buffer().err().unwrap();
        s.with_device(|m, _| {
            m.inject(Injection::IgnorePointer(false));
            m.inject(Injection::IgnoreSize(false));
            m.inject(Injection::Refuse(Kind::Gone));
        });
        assert_eq!(s.run(c.stop(&s, &mut provider(&s))), Err(Error::Gone));
        assert_eq!(c.state(), State::Retiring);
        s.run(c.stop(&s, &mut provider(&s))).unwrap();
        s.with_device(|d, _| assert!(d.valid() && d.lease().is_none()));
    }
}
#[test]
fn interrupted_bridge() {
    for at in 1..=4 {
        let mut cut = Interruption::new(at);
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = attach(&s);
        c.prepare(&s).unwrap();
        let mut op = async |r: Request| cut.around(|| s.with_device(|m, _| m.apply(r))).await;
        assert!(
            s.run_within(ms(5), async {
                c.start(&s, &mut op).await.unwrap();
                c.stop(&s, &mut op).await.unwrap();
            })
            .is_none()
        );
        assert!(cut.hit());
        let mut c = c.into_buffer().err().unwrap();
        s.run(c.stop(&s, &mut provider(&s))).unwrap();
        s.with_device(|d, _| assert!(d.valid() && d.lease().is_none() && d.window() == (0, 0)));
    }
}
#[test]
fn send() {
    let buf = HostDma::new(vec![0; wire::required(&RECORDS).unwrap()], DMA_BASE);
    let mut c = Controller::new(ZeroMmio, buf, CFG)
        .map_err(|e| e.0)
        .unwrap();
    let mut op = async |_: Request| Ok(());
    let h = NopHal::new();
    {
        let f = c.start(&h, &mut op);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h, &mut op);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn table_size(sizes in prop::collection::vec(1u32..=4096,0..33)){
        let records:Vec<_>=sizes.iter().map(|&n|Record{id:n,name:"slot",bytes:n*4}).collect();
        let raw=wire::FIRST+wire::HEADER*records.len()+sizes.iter().sum::<u32>()as usize*4;
        let n=wire::required(&records).unwrap();
        prop_assert_eq!(n%4096,0);
        prop_assert!((raw..raw+4096).contains(&n));
    }
}
#[test]
fn special_registers() {
    let mut img = HostDma::new([0x77; 64], DMA_BASE);
    for (list, e) in [
        (&[1, 0][..], Invalid::Command),
        (&[1; 4], Invalid::Capacity),
    ] {
        assert_eq!(special(&mut img, list), Err(e.into()));
        assert_eq!(img.bytes(), [0x77; 64]);
    }
    assert_eq!(special(&mut img, &[]), Ok(24));
    let words = |d: &HostDma<[u8; 64]>| (0..16).map(|i| d.read_u32_le(i * 4)).collect::<Vec<_>>();
    assert_eq!(words(&img)[..7], [0x00c0_ffee, 1, 5, 24, 0, 0, 0xdede_dede]);
    assert_eq!(special(&mut img, &[0xc220, 9, 7]), Ok(36));
    assert_eq!(
        words(&img)[..10],
        [0x00c0_ffee, 1, 5, 36, 0, 0xc220, 9, 7, 0, 0xdede_dede]
    );
    assert_eq!(words(&img)[15], 0xdede_dede);
}
