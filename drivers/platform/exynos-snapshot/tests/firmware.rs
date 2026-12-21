//! Reset handoff, typed event placement and previous-boot retention.
mod common;
use common::{CONFIG, world};
use exynos_snapshot::{
    Config, Controller, Error, Event, Exit, Fault, Format, Invalid, Item, Kind, Mode, Region,
    State, Unsupported,
    events::{ALL, KINDS},
    quick, wire as w,
};
use exynos_snapshot_model::{Boot, Injection, Model};
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma};
use sim::{DMA_BASE, Sim};

fn policy(mode: Mode) -> Config {
    Config {
        cpus: 9,
        mode,
        events: None,
    }
}
fn reservation(item: Item, addr: u64, n: usize) -> Region<HostDma<Vec<u8>>> {
    Region {
        item,
        virt: addr + 0x10_0000,
        memory: HostDma::new(vec![0xa5; n], BusAddr(addr)),
    }
}
#[test]
fn reboot_and_context() {
    let (sim, mut regions) = world();
    let mut controller = Controller::new(&mut regions, CONFIG).unwrap();
    assert_eq!(
        controller.finish(&sim, Exit::Normal),
        Err(Error::Invalid(Invalid::State))
    );
    controller.start(&sim).unwrap();
    assert!(controller.start(&sim).is_err());
    assert!(controller.previous(&sim).is_err());
    assert!(controller.context(&sim, 8, &[], &[1]).is_err());
    assert!(controller.context(&sim, 1, &[0; 513], &[]).is_err());
    assert!(controller.context(&sim, 1, &[], &[]).is_err());
    assert!(
        controller
            .context(&sim, 7, &[0x42; 512], &[0x81; 512])
            .unwrap()
    );
    assert!(!controller.context(&sim, 7, &[9], &[8]).unwrap());
    controller.watchdog(&sim, 0x1234_5678_9abc_def0).unwrap();
    for (online, message) in [(0x100, "test"), (1, "no\0"), (2, &"m".repeat(1024)[..])] {
        assert!(
            controller
                .finish(&sim, Exit::Panic { online, message })
                .is_err()
        );
        assert_eq!(controller.state(), State::Running);
    }
    controller
        .finish(
            &sim,
            Exit::Panic {
                online: 0x81,
                message: "kernel error",
            },
        )
        .unwrap();
    assert!(controller.finish(&sim, Exit::Normal).is_err());
    assert!(controller.context(&sim, 0, &[], &[1]).is_err());
    let m = controller.into_buffers().ok().unwrap();
    let buffer = &m[0].memory;
    assert_eq!(buffer.read_u32_le(w::POWER + 4), w::DEAD);
    assert_eq!(buffer.read_u32_le(w::POWER + 7 * 4), w::ALIVE);
    assert_eq!(buffer.read_u64_le(w::WDT_CALLER), 0x1234_5678_9abc_def0);
    assert_eq!(buffer.read_u8(w::SYSTEM + 7 * 512), 0x42);
    assert_eq!(buffer.read_u8(w::CORE + 8 * 512 - 1), 0x81);
    assert_eq!(buffer.read_u8(w::CORE + 8 * 512), 0);
    let mut msg = [0; 13];
    buffer.read_bytes(w::STRING, &mut msg);
    assert_eq!(&msg, b"kernel error\0");
    let mut next = Controller::new(m, CONFIG).unwrap();
    let prior = next.previous(&sim).unwrap().unwrap();
    assert_eq!(prior.saved, 0x80);
    assert_eq!(prior.reason, w::SAVED);
    assert!(prior.scratch);
    next.start(&sim).unwrap();
    next.stop(&sim).unwrap();
    let buffer = &next.into_buffers().ok().unwrap()[0].memory;
    assert_eq!(buffer.read_u64_le(w::WDT_CALLER), 0);
    assert_eq!(buffer.read_u8(w::SYSTEM + 7 * 512), 0);
    assert_eq!(buffer.read_u32_le(w::PANIC + 7 * 4), 0);
}
#[test]
fn nonpanic_paths_and_persistence() {
    let mut regions = [
        reservation(Item::Bcm, 0x2000, 4096),
        reservation(Item::S2d, 0x3000, 4096),
        reservation(Item::ArrayPanic, 0x4000, 4096),
        reservation(Item::ArrayReset, 0x5000, 4096),
        reservation(Item::Slc, 0x6000, 4096),
        reservation(Item::PreSlc, 0x7000, 4096),
        reservation(Item::Header, 0x10000, w::HEADER),
    ];
    for (exit, reason) in [
        (Exit::Warm, w::WARM),
        (Exit::Normal, w::NORMAL),
        (Exit::Emergency, w::EMERGENCY),
    ] {
        let mut controller = Controller::new(&mut regions, policy(Mode::Full)).unwrap();
        controller.start(&NopHal).unwrap();
        controller.context(&NopHal, 8, &[1], &[2]).unwrap();
        controller.finish(&NopHal, exit).unwrap();
        for region in &regions[..6] {
            let expected = if region.item.persistent() { 0xa5 } else { 0 };
            assert!(region.memory.bytes().iter().all(|&x| x == expected));
        }
        let buffer = &regions[6].memory;
        assert_eq!(buffer.read_u64_le(w::SIZE), 0x1_6000);
        assert_eq!(buffer.read_u64_le(w::PARAM), 0);
        assert_eq!(buffer.read_u32_le(w::REASON), reason);
        assert_eq!(buffer.read_u32_le(w::SLC_MAGIC), w::SLC_SIGN);
        assert_eq!(buffer.read_u32_le(w::SLC_BASE), 0x6000);
        assert_eq!(buffer.read_u32_le(w::PRE_SLC_BASE), 0x7000);
        assert_eq!(buffer.read_u32_le(w::SCRATCH), 0);
        assert_eq!(buffer.read_u32_le(w::PANIC + 8 * 4), 0);
        assert_eq!(buffer.read_u32_le(w::PMIC), 0xa5a5_a5a5);
        assert_eq!(buffer.read_u8(w::KEEP - 1), 0xa5);
        assert_eq!(buffer.read_u32_le(w::ABL_STATUS), 0);
    }
}
#[test]
fn directory_and_stale_publications() {
    let (sim, mut regions) = world();
    let total =
        (regions[0].memory.len() + regions[2].memory.len() + regions[3].memory.len()) as u64;
    let mut controller = Controller::new(&mut regions, CONFIG).unwrap();
    controller.start(&sim).unwrap();
    assert_eq!(
        sim.with_device(|buffer, cx| buffer.boot(cx)),
        Some(Boot {
            bytes: total,
            reason: w::UNKNOWN,
            requested: true,
            entries: 16
        })
    );
    controller.finish(&sim, Exit::Normal).unwrap();
    let regions = controller.into_buffers().ok().unwrap();
    let dir = &regions[1].memory;
    for (i, k) in KINDS.into_iter().enumerate() {
        let at = (i + 2) * quick::ENTRY;
        let a = Format::ZUMA.array(k);
        let mut name = [0; 16];
        dir.read_bytes(at, &mut name);
        assert_eq!(&name[..k.name().len()], k.name().as_bytes());
        assert_eq!(name[k.name().len()], 0);
        assert_eq!(dir.read_u64_le(at + 32), regions[3].virt + a.offset as u64);
        assert_eq!(
            dir.read_u64_le(at + 40),
            regions[3].memory.bus_addr().0 + a.offset as u64
        );
        assert_eq!(dir.read_u64_le(at + 48), a.bytes() as u64);
        assert_eq!(dir.read_u32_le(at + 56), quick::STRUCT);
        assert_eq!(dir.read_u32_le(at + 60), w::MAGIC | (i as u32 + 2));
    }
    sim.with_device(|buffer, cx| {
        buffer.inject(cx, Injection::Quick(BusAddr(u64::MAX)));
        assert!(buffer.boot(cx).is_none());
        buffer.inject(cx, Injection::Enabled(2));
    });
    let mut controller = Controller::new(regions, CONFIG).unwrap();
    assert_eq!(controller.previous(&sim), Err(Error::Device(Fault::Header)));
    controller.start(&sim).unwrap();
    controller.stop(&sim).unwrap();
    assert_eq!(controller.state(), State::Stopped);
    assert!(sim.with_device(|buffer, cx| buffer.boot(cx)).is_none());
    assert_eq!(
        controller.into_buffers().ok().unwrap()[0]
            .memory
            .read_u64_le(w::QD_ENTRY),
        0
    );
}
#[test]
fn authorization_is_read_only() {
    for (mode, mark) in [(Mode::Full, w::MAGIC | 1), (Mode::Off, 0)] {
        let mut regions = [reservation(Item::Header, 0x1000, w::HEADER)];
        regions[0].memory.write_u32_le(w::DPM_NONE, mark);
        let prior = regions[0].memory.bytes().to_vec();
        let mut controller = Controller::new(&mut regions, policy(mode)).unwrap();
        assert_eq!(
            controller.start(&NopHal),
            Err(Error::Unsupported(Unsupported::Disabled))
        );
        assert_eq!(controller.state(), State::Attached);
        assert_eq!(regions[0].memory.bytes(), prior);
    }
}
#[test]
fn interconnect_errors() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let mut regions = [
        Region {
            item: Item::Header,
            virt: 0x8000_0000,
            memory: sim.alloc(w::HEADER, 4096),
        },
        Region {
            item: Item::Itmon,
            virt: 0x9000_0000,
            memory: sim.alloc(w::ITMON_SIZE, 4096),
        },
    ];
    let mut controller = Controller::new(&mut regions, policy(Mode::Full)).unwrap();
    controller.start(&sim).unwrap();
    assert!(controller.interconnect(&sim, "a\0b").is_err());
    controller.interconnect(&sim, "first").unwrap();
    controller.interconnect(&sim, "second").unwrap();
    controller
        .interconnect(&sim, &"x".repeat(w::ITMON_SIZE - 19))
        .unwrap();
    assert_eq!(
        controller.interconnect(&sim, "last"),
        Err(Error::Device(Fault::Full))
    );
    let data = &regions[1].memory;
    assert_eq!(data.read_u32_le(0), w::ITMON_IRQ);
    let mut msg = [0; 13];
    data.read_bytes(4, &mut msg);
    assert_eq!(&msg, b"first\0second\0");
    assert_eq!(data.read_u8(w::ITMON_SIZE - 2), 0);
}
#[test]
fn independent_event_cursors_and_disabled_arrays() {
    let (sim, mut regions) = world();
    let f = Format::new(257, 4, ALL & !Kind::Clock.bit()).unwrap();
    let mut controller = Controller::new(
        &mut regions,
        Config {
            events: Some(f),
            ..CONFIG
        },
    )
    .unwrap();
    controller.start(&sim).unwrap();
    assert_eq!(
        sim.with_device(|buffer, cx| buffer.boot(cx))
            .unwrap()
            .entries,
        15
    );
    assert!(
        controller
            .record(
                &sim,
                0,
                1,
                Event::Clock {
                    clock: 0,
                    function: 0,
                    mode: 0,
                    argument: 1
                }
            )
            .is_err()
    );
    let freq = |domain| Event::Frequency {
        domain,
        name: 0x1000,
        old: 100,
        target: 300,
        flag: 1,
    };
    assert_eq!(
        controller.record(&sim, 2, 2, freq(4)),
        Err(Error::Invalid(Invalid::Domain))
    );
    let a = f.array(Kind::Frequency);
    assert_eq!(a.depth, 128);
    let mut at = 0;
    for i in 0..=128u16 {
        at = controller.record(&sim, 3, i as u64 + 20, freq(1)).unwrap();
        assert_eq!(Some(at), a.address(1, i % 128));
    }
    assert_eq!(
        Some(controller.record(&sim, 2, 40, freq(0)).unwrap()),
        a.address(0, 0)
    );
    let task = Event::Task {
        task: 3,
        name: "0123456789abcdefghij",
        exec: 7,
        pid: -1,
    };
    let t = f.array(Kind::Task);
    for i in [0, 4, 1] {
        assert_eq!(
            Some(controller.record(&sim, i, 2, task).unwrap()),
            t.address(i, 0)
        );
    }
    let mem = &regions[3].memory;
    assert_eq!(mem.read_u64_le(at), 148);
    assert_eq!(mem.read_u32_le(at + 8), 3);
    assert_eq!(mem.read_u64_le(at + 32), 300);
    let mut key = [0; 16];
    mem.read_bytes(16, &mut key);
    assert_eq!(&key, b"0123456789abcde\0");
}
