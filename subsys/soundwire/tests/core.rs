//! Framing, scheduling, SCP transfers and paged access.
use hw::Kind;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{
    Address, Bank, Client, Direction, Endpoint, Frame, Horizontal, Id, Invalid, Number, Path, Port,
    Protocol, Schedule, Status, Timing,
    wire::{self, Field},
};
use soundwire_model::{Memory, Model, ModelConfig, Peripheral};
fn number(n: u8) -> Number {
    Number::new(n).unwrap()
}
fn port(p: u8) -> Port {
    Port::new(p).unwrap()
}
fn frame() -> Frame {
    Frame::new(50, 16).unwrap()
}
fn path(a: u8, b: u8) -> Path {
    let timing = Timing::new(400, 1);
    let ep = Endpoint {
        port: port(2),
        channels: a,
        timing: Timing {
            full: true,
            ..timing
        },
    };
    Path {
        device: number(11),
        manager: ep,
        peripheral: Endpoint {
            channels: b,
            port: port(1),
            ..ep
        },
        direction: Direction::Playback,
        protocol: Protocol::Pcm,
        prepare: true,
    }
}
fn setup(cfg: ModelConfig) -> (Model, Client, Sim<FlatRegs>) {
    let mut model = Model::new(cfg);
    let mut d = Peripheral::new(
        number(11),
        Id::from_raw(0x2a33_1234_5678).unwrap(),
        Memory::default(),
    );
    d.paging = true;
    model.attach(d);
    (
        model,
        Client(number(11)),
        Sim::new(FlatRegs::new(0), DMA_BASE),
    )
}
#[test]
fn identity_status_and_update() {
    let (mut model, c, s) = setup(ModelConfig::default());
    let id = s.run(c.identify(&mut model, &s)).unwrap();
    assert_eq!(id.version, 2);
    assert_eq!(id.unique, 10);
    assert_eq!(id.manufacturer, 0x3312);
    assert_eq!(id.part, 0x3456);
    assert_eq!(id.class, 0x78);
    assert_eq!(Status::decode(model.status(), number(11)), Status::Attached);
    assert_eq!(Status::decode(model.status(), number(10)), Status::Detached);
    s.run(c.write(&mut model, &s, 0x2c55, 0x96)).unwrap();
    assert_eq!(s.run(c.update(&mut model, &s, 0x2c55, 0xf, 0x35)), Ok(0x95));
    let n = model.commands.len();
    assert_eq!(s.run(c.update(&mut model, &s, 0x2c55, 0xf, 0x05)), Ok(0x95));
    assert_eq!(model.commands.len(), n + 1);
    assert!(Number::new(0).is_none() && Number::new(12).is_none());
    assert!(Port::new(0).is_none() && Port::new(15).is_none());
}
#[test]
fn cascaded_interrupt_and_w1c() {
    let (mut m, c, s) = setup(ModelConfig::default());
    let dp = port(14);
    s.run(c.write(&mut m, &s, wire::MASK1, 7)).unwrap();
    s.run(c.write(&mut m, &s, dp.mask(), 1)).unwrap();
    let d = m.devices.get_mut(&c.0).unwrap();
    d.signal(wire::PARITY | wire::IMPLEMENTATION);
    d.signal_port(dp, 1);
    assert_eq!(d.status(), Status::Alert);
    let alert = s.run(c.alert(&mut m, &s)).unwrap();
    assert_eq!(alert.causes, 5);
    assert!(alert.pending(dp));
    assert_eq!(alert.ports, 0x4000);
    s.run(c.acknowledge(&mut m, &s, alert)).unwrap();
    assert_eq!(m.devices[&c.0].status(), Status::Alert);
    s.run(c.write(&mut m, &s, dp.interrupt(), 1)).unwrap();
    assert_eq!(m.devices[&c.0].status(), Status::Attached);
    assert_eq!(s.run(c.alert(&mut m, &s)).unwrap().causes, 0);
}
#[test]
fn extended_registers() {
    let (mut m, c, s) = setup(ModelConfig::default());
    for (address, value) in [(0x8001, 101), (0x18001, 202), (0x7fff_ffff, 255)] {
        let a = Address::new(address, true).unwrap();
        s.run(c.transfer(&mut m, &s, a, Some(value))).unwrap();
        assert_eq!(m.devices[&c.0].target.0[&address], value);
    }
    let a = Address::new(0x8001, true).unwrap();
    assert_eq!(s.run(c.transfer(&mut m, &s, a, None)), Ok(101));
    assert_eq!(m.devices[&c.0].reg(wire::PAGE2), 0);
    assert!(Address::new(0x10000, false).is_none());
}
#[test]
fn page_errors_and_removal() {
    for index in 0..5 {
        let (mut m, c, s) = setup(ModelConfig {
            fault: Some(index),
            remove: None,
        });
        let a = Address::new(0x12ab_cdef, true).unwrap();
        assert_eq!(s.run(c.transfer(&mut m, &s, a, None)), Err(Kind::Device));
        if index < 3 {
            let device = &m.devices[&c.0];
            assert_eq!(device.reg(wire::PAGE1), 0);
            assert_eq!(device.reg(wire::PAGE2), 0);
        }
    }
    for n in 0..=6 {
        let (mut m, c, s) = setup(ModelConfig {
            remove: Some(n),
            fault: None,
        });
        let r = s.run(c.identify(&mut m, &s));
        assert_eq!(r.err(), (n < 6).then_some(Kind::Gone));
    }
}
#[test]
fn merged_port_schedule() {
    let paths = [path(1, 2), path(4, 8)];
    let plan = Schedule::new(9_600_000, frame(), &paths).unwrap();
    assert_eq!(plan.managers().count(), 1);
    assert_eq!(plan.managers().next().unwrap().0.channels, 5);
    assert_eq!(plan.peripherals().count(), 1);
    let (_, ep, prepare) = plan.peripherals().next().unwrap();
    assert!(prepare);
    assert_eq!(ep.channels, 10);
    let writes = ep.writes(Bank::One, true).collect::<Vec<_>>();
    assert_eq!(writes, [(0x130, 10), (0x132, 0x8f), (0x133, 1), (0x134, 1)]);
    let mut t = ep;
    t.timing = Timing {
        word: Some(16),
        horizontal: Some(Horizontal { start: 2, stop: 11 }),
        group: Some(2),
        lane: Some(1),
        packing: Some(true),
        offset2: Some(4),
        ..ep.timing
    };
    let writes = t.writes(Bank::Zero, true).collect::<Vec<_>>();
    assert_eq!(writes.len(), 10);
    assert!(writes.contains(&(0x103, 15)));
    assert!(writes.contains(&(0x126, 0x2b)));
    assert_eq!(t.writes(Bank::One, false).count(), 9);
}
#[test]
fn schedule_rejections() {
    let p = path(1, 1);
    let check = |q| Schedule::new(9_600_000, frame(), &[p, q]).unwrap_err();
    assert_eq!(check(path(2, 1)), Invalid::Peripheral);
    assert_eq!(check(path(1, 2)), Invalid::Manager);
    assert_eq!(check(path(0, 0)), Invalid::Channels);
    assert_eq!(check(path(2, 3)), Invalid::Channels);
    let mut q = path(2, 2);
    q.manager.timing.full = false;
    assert_eq!(check(q), Invalid::Timing);
    q.manager.timing.full = true;
    q.peripheral.timing.word = Some(24);
    assert_eq!(check(q), Invalid::Peripheral);
    assert_eq!(Schedule::new(0, frame(), &[]), Err(Invalid::Clock));
}
#[test]
fn frames() {
    let mut count = 0;
    for byte in 0u8..=255 {
        if let Some(frame) = Frame::decode(byte) {
            count += 1;
            assert_eq!(Frame::new(frame.rows(), frame.columns()), Some(frame));
            assert_eq!(frame.encode(), byte);
        }
    }
    assert_eq!(count, 23 * 8);
    assert!(Frame::new(0, 2).is_none());
    assert!(Frame::new(64, 5).is_none());
    assert_eq!(frame().encode(), 15);
}
proptest! {
 #[test]
 fn page_roundtrip(reg in any::<u32>(),paging in any::<bool>()){
 let address=Address::new(reg,paging);
 prop_assert_eq!(address.is_some(),reg<0x8000_0000&&(paging||reg<=0xffff));
 if let Some(a)=address{prop_assert_eq!(a.full(),reg);}
 }
 #[test]
 fn device_ids(raw in 0u64..(1<<48)){
 let id=Id::from_raw(raw).unwrap();
 prop_assert_eq!(id.raw(),Some(raw));
 prop_assert_eq!(Id::decode(id.bytes().unwrap()),id);
 }
 #[test]
 fn bank_regions(p in 1u8..=14,interval in 1u32..=65536){
 let e=Endpoint{port:port(p),channels:1,timing:Timing{full:true,..Timing::new(interval,2)}};
 for b in [Bank::Zero,Bank::One]{
 let rows=e.writes(b,false).collect::<Vec<_>>();
 prop_assert!(rows.iter().all(|(reg,_)|(*reg>>8)==u16::from(p)));
 prop_assert_eq!(rows[0].0,e.port.register(b,Field::Channels));
 prop_assert_eq!(u32::from(u16::from_le_bytes([rows[1].1,rows[2].1]))+1,interval);
 }
 }
}

#[test]
fn futures() {
    let (mut model, c, _) = setup(ModelConfig::default());
    let hal = hw::NopHal;
    let a = Address::new(0x0012_3456, true).unwrap();
    {
        let f = c.identify(&mut model, &hal);
        hw::testing::assert_send(&f);
        println!("identify {}", size_of_val(&f));
    }
    {
        let f = c.transfer(&mut model, &hal, a, None);
        hw::testing::assert_send(&f);
        println!("transfer {}", size_of_val(&f));
    }
    {
        let f = c.update(&mut model, &hal, 6, 1, 1);
        hw::testing::assert_send(&f);
        println!("update {}", size_of_val(&f));
    }
    {
        let f = c.alert(&mut model, &hal);
        hw::testing::assert_send(&f);
        println!("alert {}", size_of_val(&f));
    }
}

#[test]
fn direct_manager() {
    use soundwire::Manager;
    let paths = [path(1, 2), path(4, 8)];
    let full = Schedule::new(9_600_000, frame(), &paths).unwrap();
    let reduced = Schedule::new(9_600_000, frame(), &paths[1..]).unwrap();
    let empty = Schedule::new(9_600_000, frame(), &[]).unwrap();
    let (mut m, Client(n), s) = setup(ModelConfig::default());
    let p = port(1);
    for (schedule, channels, bank) in [
        (full, 10, Bank::One),
        (reduced, 8, Bank::Zero),
        (empty, 0, Bank::One),
    ] {
        s.run(m.configure(&s, schedule)).unwrap();
        let device = &m.devices[&n];
        assert_eq!(device.bank, bank);
        assert_eq!(device.channels(p), channels);
        assert_eq!(device.reg(p.prepare()), channels);
    }
    m.devices.get_mut(&n).unwrap().stalled = true;
    assert_eq!(s.run(m.configure(&s, full)), Err(Kind::Timeout));
    assert_eq!(m.devices[&n].bank, Bank::One);
    m.vanish();
    assert_eq!(s.run(m.configure(&s, empty)), Err(Kind::Gone));
}

#[test]
fn bus_identity_survives_nested_borrows() {
    use soundwire::Bus;
    let mut bus = soundwire_model::Model::<soundwire_model::Memory>::new(
        soundwire_model::ModelConfig::default(),
    );
    assert_eq!(Bus::generation(&bus), None);
    bus.generation = Some(0);
    let port = &mut bus;
    assert_eq!(port.generation(), Some(0));
    port.generation = Some(u64::MAX);
    assert_eq!(Bus::generation(&port), Some(u64::MAX));
    assert_eq!(
        Bus::assignment(&port, soundwire::Number::FIRST),
        Some(u64::MAX)
    );
}
