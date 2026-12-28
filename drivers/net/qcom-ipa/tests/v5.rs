//! IPA 5.5 with the endpoints and local memory of the SM8850.
mod common;
use common::{Command, Lan, stop};
use hw::{Mmio, Reg, Window, time::us};
use qcom_gsi::{Slot, regs::v5 as dma};
use qcom_ipa::{
    Area, Buffer, Bus, Config, Controller, Data, Endpoint, Error, Fault, Invalid, Pipe, Resources,
    State, Unsupported, Version,
    regs::{
        Causes,
        v5::{self, STRIDE},
    },
    sm8850::{
        self as soc, COMMAND, CONTROL_DOWN, CONTROL_UP, LAN, MODEM_UPLINK, URGENT_DOWN, URGENT_UP,
        WAN_COALESCED, WAN_DOWN, WAN_UP,
    },
};
use qcom_ipa_model::{
    GSI, RESERVED, SRAM,
    fixture::{
        self, Core, Dma, Engine, Map, System,
        v5::{self as f, BUFFER},
    },
};
#[path = "v5/audit.rs"]
mod audit;
#[path = "v5/data.rs"]
mod data;
#[path = "v5/modem.rs"]
mod modem;
#[path = "v5/power.rs"]
mod power;
#[path = "v5/tables.rs"]
mod tables;

type Queue<'q, 'b, const N: usize = 1> = Data<'q, 'b, Window<Map>, Dma, N>;
/// All running local queues of a data call, except the MAP command pair.
struct Paths<'q, 'b> {
    cmd: Command<'q>,
    lan: Lan<'q, 'b>,
    up: Queue<'q, 'b>,
    down: Queue<'q, 'b, 2>,
    fast_up: Queue<'q, 'b>,
    fast_down: Queue<'q, 'b>,
}
fn pool<const N: usize>(s: &System, bytes: usize) -> [Buffer<Dma>; N] {
    core::array::from_fn(|_| Buffer::new(s.alloc(bytes, 64)))
}
fn exercise(scenario: impl FnOnce(&System, &mut Core<'_>, &mut Engine, &mut Paths<'_, '_>)) {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [[Slot::new(); 16]; 7];
    let [commands, local, tx, rx, merged, fast_tx, fast_rx] = &mut slots;
    let cmd = f::initialize(&s, &mut c, &mut g, commands);
    let mut buffers = pool::<1>(&s, 512);
    let lan = f::start(&s, &mut c, &mut g, local, &mut buffers);
    let pipe = |row: soc::Row| c.config().pipe(row.id).unwrap();

    let mut up = f::group(&s, s.mmio(), 4, [f::ring(&s, WAN_UP, tx)]);
    let mut down = f::group(
        &s,
        s.mmio(),
        5,
        [
            f::ring(&s, WAN_DOWN, rx),
            f::ring(&s, WAN_COALESCED, merged),
        ],
    );
    let mut fast_up = f::group(&s, s.mmio(), 6, [f::ring(&s, URGENT_UP, fast_tx)]);
    let mut fast_down = f::group(&s, s.mmio(), 7, [f::ring(&s, URGENT_DOWN, fast_rx)]);
    fast_up.low_latency(0).unwrap();
    fast_down.low_latency(0).unwrap();
    s.run(g.setup(&s, &mut down)).unwrap();
    s.run(g.start(&s, &mut down)).unwrap();
    for q in [&mut up, &mut fast_up, &mut fast_down] {
        s.run(g.setup(&s, q)).unwrap();
        s.run(g.start(&s, q)).unwrap();
    }
    let mut pools = [pool::<2>(&s, 256), pool(&s, 256)];
    let [tx, fast_tx] = &mut pools;
    let mut receive = [pool::<2>(&s, BUFFER), pool(&s, BUFFER)];
    let [rx, fast_rx] = &mut receive;
    let up = Data::new(up, [pipe(WAN_UP)], tx).unwrap();
    let mut down = Data::new(down, [pipe(WAN_DOWN), pipe(WAN_COALESCED)], rx).unwrap();
    let fast_up = Data::new(fast_up, [pipe(URGENT_UP)], fast_tx).unwrap();
    let mut fast_down = Data::new(fast_down, [pipe(URGENT_DOWN)], fast_rx).unwrap();
    down.post(&s, 0, 0).unwrap();
    down.post(&s, 1, 1).unwrap();
    fast_down.post(&s, 0, 0).unwrap();
    let mut paths = Paths {
        cmd,
        lan,
        up,
        down,
        fast_up,
        fast_down,
    };
    scenario(&s, &mut c, &mut g, &mut paths);
    s.run(g.release(&s, paths.down.queue_mut())).unwrap();
    while paths.down.cancelled().unwrap().is_some() {}
    for q in [&mut paths.up, &mut paths.fast_up, &mut paths.fast_down] {
        s.run(g.release(&s, q.queue_mut())).unwrap();
        while q.cancelled().unwrap().is_some() {}
    }
    stop(&s, &mut c, &mut g, &mut paths.cmd, &mut paths.lan);
    let trace = s.records();
    assert_eq!(probe::audit::fences(&trace, fixture::MAP5).next(), None);
    assert_eq!(probe::audit::sync(&trace, fixture::MAP5).next(), None);
}
fn at(reg: Reg<u32>, id: u8) -> Reg<u32> {
    reg.at(usize::from(id), STRIDE)
}
fn high(id: u8) -> u64 {
    1 << id
}

#[test]
fn bring_up_programs_the_documented_words() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let caps = c.detected().unwrap();
    assert_eq!((caps.tx, caps.rx, caps.rx_high), (0xffff, 0xffff_0000, 0xf));
    assert_eq!(
        (caps.base, caps.bytes),
        (RESERVED as u16, u32::from(f::MEMORY))
    );
    assert_eq!(c.version(), Version::V5_5);
    let m = s.mmio();
    for (reg, value) in [
        (v5::COMP_CFG, 3 << 7),
        (v5::QSB_MAX_WRITES, 0),
        (v5::QSB_MAX_READS, 0x8c),
        (v5::TIMERS_XO_CLK_DIV_CFG, 0x8000_00bf),
        (v5::QTIME_TIMESTAMP_CFG, 14 << 8 | 24 << 16),
        (v5::TIMERS_PULSE_GRAN_CFG, 3 | 4 << 3 | 5 << 6 | 5 << 9),
        (v5::COAL_MASTER_CFG, v5::COAL_IGNORE_ID),
        // Uplink holds 3 to 9 packet contexts, downlink 4 to 10.
        (v5::SRC_RSRC_GRP_01_RSRC_TYPE, 0x0a04_0903),
        (v5::SRC_RSRC_GRP_45_RSRC_TYPE, 0x3f00_3f01),
        (v5::SRC_RSRC_GRP_01_RSRC_TYPE.at(4, 32), 0x1010_1616),
        (v5::DST_RSRC_GRP_67_RSRC_TYPE, 0x2727),
        (v5::DST_RSRC_GRP_01_RSRC_TYPE.at(2, 32), 0x3f00_3f00),
    ] {
        assert_eq!(m.read(reg), value, "{:#x}", reg.offset);
    }
    s.with_device(|m, _| {
        assert_eq!(m.sram[RESERVED..RESERVED + 4], 0xabcd_ef01u32.to_le_bytes());
    });
    // Consumers above 31 have a complete register block and the downlink
    // transmitter. The exception pipe uses the uplink one.
    for (row, transmitter, group) in [
        (LAN, 0, 0),
        (WAN_DOWN, 1, 1),
        (WAN_COALESCED, 1, 1),
        (CONTROL_DOWN, 1, 1),
        (URGENT_DOWN, 1, 1),
    ] {
        assert_eq!(m.read(at(v5::ENDP_INIT_PROD_CFG, row.id)), transmitter);
        assert_eq!(m.read(at(v5::ENDP_INIT_RSRC_GRP, row.id)), group);
    }
    for row in [WAN_UP, CONTROL_UP, URGENT_UP] {
        // Exceptions only, to the modem.
        let status = 1 | u32::from(MODEM_UPLINK) << 1 | 1 << 9;
        assert_eq!(m.read(at(v5::ENDP_STATUS, row.id)), status);
        assert_eq!(m.read(at(v5::ENDP_INIT_MODE, row.id)), 0);
        assert_eq!(m.read(at(v5::ENDP_INIT_SEQ, row.id)), 4);
    }
    // 6 KiB or 500 us, generic framing.
    let aggregation = 1 | 4 << 2 | 6 << 5 | 5 << 12;
    for row in [WAN_DOWN, URGENT_DOWN] {
        assert_eq!(m.read(at(v5::ENDP_INIT_AGGR, row.id)), aggregation);
    }
    let mode = m.read(at(v5::ENDP_INIT_MODE, COMMAND.id));
    assert_eq!(mode, 3 | u32::from(LAN.id) << 4);

    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut buffers = pool::<1>(&s, 512);
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut buffers);
    assert_eq!(c.state(), State::Running);
    let id = u32::from(LAN.id);
    assert_eq!(m.read(v5::ROUTE), id | id << 8 | 1 << 26 | 1 << 27);
    s.with_device(|m, _| {
        // Bit zero of the filter bitmap is endpoint zero.
        let at = usize::from(c.local(Area::Plain(tables::FILTER4), 0, 8).unwrap());
        let mask = u64::from_le_bytes(m.sram[at..at + 8].try_into().unwrap());
        assert_eq!(mask, 1 << 2 | 1 << 5 | 1 << 10 | 1 << 12 | 1 << 15);
    });
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn both_interrupt_banks_wake_drop_and_fault() {
    exercise(|s, c, _, _| {
        let wake = high(LAN.id) | high(URGENT_DOWN.id) | high(CONTROL_DOWN.id);
        let drop = high(WAN_DOWN.id) | high(URGENT_DOWN.id);
        c.interrupts_wide(wake, drop).unwrap();
        assert_eq!(
            s.mmio().read(v5::IRQ_SUSPEND_EN.at(1, 4)),
            0b11,
            "bank one starts at endpoint 32"
        );
        let handler = c.irq_handle().unwrap();
        s.with_device(|m, _| m.activity_wide(high(URGENT_DOWN.id), 0));
        let irq = handler.take_irq(s).unwrap();
        assert_eq!((irq.suspended, irq.suspended_high), (0, 0b10));
        c.on_irq(irq).unwrap();
        s.with_device(|m, _| m.activity_wide(high(LAN.id), high(URGENT_DOWN.id)));
        c.service(s).unwrap();
        assert_eq!(c.waking(), Ok(high(LAN.id) | high(URGENT_DOWN.id)));
        let seen = c.notifications();
        assert_eq!(
            (
                seen.suspended,
                seen.suspended_high,
                seen.dropped,
                seen.dropped_high
            ),
            (1 << LAN.id, 0b10, 0, 0b10)
        );
        assert_eq!(c.waking(), Ok(0));
        assert!(!s.irq_asserted());
        // A producer and an unassigned endpoint cannot wake the host.
        for bad in [high(WAN_UP.id), high(34)] {
            assert_eq!(c.interrupts_wide(bad, 0), Err(Invalid::Direction.into()));
        }
        // A recoverable error is not enabled, a fatal one stops the driver.
        assert_eq!(s.mmio().read(v5::IPA_IRQ_EN) & Causes::NON_FATAL.0, 0);
    });
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, _) = f::boot(&s, &pipes);
    s.with_device(|m, _| m.raise(Causes::FATAL));
    assert_eq!(c.service(&s), Err(Fault::Control(Causes::FATAL.0).into()));
}

#[test]
fn reject_what_the_generation_lacks_before_any_access() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let new = |config: &Config<'_>, version| {
        let sram = Window::new(s.mmio(), SRAM);
        Controller::versioned(s.mmio(), sram, *config, version).map(|_| ())
    };
    assert_eq!(new(&f::config(&pipes), Version::V5_5), Ok(()));
    assert!(new(&f::config(&pipes), Version::V4_11).is_err());
    let mut custom = f::config(&pipes);
    custom.fabric.resources = Resources {
        destination: [[qcom_ipa::Limit::fixed(1); 3]; 2],
        ..Resources::default()
    };
    assert_eq!(new(&custom, Version::V5_5), Err(Invalid::Resource.into()));
    let mut wide = f::config(&pipes);
    wide.fabric.masters[0] = Bus {
        writes: 16,
        reads: 1,
        beats: 0,
    };
    assert_eq!(new(&wide, Version::V5_5), Err(Invalid::Clock.into()));
    let change = |i: usize, pipe: Pipe| {
        let mut list = f::pipes();
        list[i] = pipe;
        new(&f::config(&list), Version::V5_5)
    };
    let down = |group| Endpoint::downlink(group, true, None);
    assert_eq!(change(8, Pipe::ap(35, 10, down(6))), Ok(()));
    for pipe in [
        Pipe::ap(36, 10, down(1)),
        Pipe::ap(33, 10, down(7)),
        Pipe::ap(33, 10, Endpoint::uplink(1, true, None)),
        Pipe::ap(33, 10, Endpoint::uplink(1, true, Some(36))),
    ] {
        assert!(change(8, pipe).is_err(), "{pipe:?}");
    }
    assert_eq!(
        change(8, Pipe::bridge(33, 10, 1, false)),
        Err(Unsupported::Version.into())
    );
    s.with_device(|m, _| assert_eq!(m.writes.len(), 0));
}

#[test]
fn a_dma_engine_of_another_generation_is_refused() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let sram = Window::new(s.mmio(), SRAM);
    let mut c = Controller::versioned(s.mmio(), sram, f::config(&pipes), Version::V5_5).unwrap();
    c.configure(&s).unwrap();
    s.run(c.wait_uc(&s)).unwrap();
    let old = qcom_gsi::Controller::new(Window::new(s.mmio(), GSI), qcom_gsi::Config::LINUX);
    assert_eq!(c.handoff(&s, &old), Err(Unsupported::Gsi.into()));
    // Endpoint 33 does not exist for a queue of the older engine.
    let mut slots = [Slot::new(); 8];
    let queue = fixture::group(&s, s.mmio(), 7, [f::ring(&s, URGENT_DOWN, &mut slots)]);
    let mut buffers = pool::<1>(&s, 256);
    let pipe = c.config().pipe(URGENT_DOWN.id).unwrap();
    assert!(Data::new(queue, [pipe], &mut buffers).is_err());
    const { assert!(dma::BYTES > qcom_gsi::regs::BYTES) };
    assert_eq!(s.run_within(us(1), async { c.active_wide() }), Some(Ok(0)));
    assert_ne!(c.state(), State::Running);
}
