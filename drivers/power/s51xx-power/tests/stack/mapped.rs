//! Real S51xx and root control, with the modem's memory traffic
//! reaching the AP's backing pages through the translation models.
#[path = "mapped/memory.rs"]
mod memory;
#[path = "mapped/traffic.rs"]
mod traffic;
use super::{Boot, Config, Controller, Flags, Op, Signal, Stack, State};
use memory::{CFG, Client, Ram, Tables, Unit};
use probe::audit;
use s51xx_power::{Reset, memory::Mappings};
use sim::Sim;
use sysmmu_v9::{
    Block, Geometry,
    wire::{ROOT, TABLE},
};
use sysmmu_v9_model::Model;

#[test]
fn modem_traffic_sleep_crash_and_cold_reset() {
    let mut platform = Stack::new();
    let clock = platform.rc.clone();
    let mut pins = platform.peer.clone();
    let mut c = Controller::new(Config {
        flags: Flags::ADAPTIVE,
        ..Config::new(pins.config().pins())
    })
    .unwrap();
    c.configure(&mut pins).unwrap();
    let mm = Sim::new(Model::default(), sim::DMA_BASE);
    let zero = Block::new(mm.alloc(ROOT, 4096)).unwrap();
    let mut tables =
        Tables::new(mm.alloc(ROOT, 4096), mm.alloc(TABLE, 1024), Geometry::PCIE).unwrap();
    let mut unit = Unit::new(mm.mmio(), &zero, CFG);
    unit.start(&mm).unwrap();
    unit.attach(&mm, 2, &tables).unwrap();
    let (ram, regions) = Ram::allocate();
    let mut maps = Mappings::new(&mut tables, &regions).unwrap();
    mm.run(maps.install(&mm, &mut unit)).unwrap();
    let mut client = ram.bind(&maps);
    client.isolate();
    platform.command(&mut c, Op::Start);
    platform.command(&mut c, Op::Rom);
    client.route(&platform, &mm, regions);
    client.load(&mut platform, b"first image");
    client.isolate();
    platform.command(&mut c, Op::Boot(Boot::Normal));
    client.route(&platform, &mm, regions);
    client.negotiate(&mut platform);
    pins.signal(Signal::PeerActive, true);
    c.online(&clock, &pins).unwrap();
    client.monitor(&mut platform, &mut c);
    pins.signal(Signal::PeerWake, false);
    client.isolate();
    let pending = client.ipc.pending() || client.packet.tx_pending(&client.s).unwrap();
    assert!(
        clock
            .run(c.idle(
                &clock,
                &mut pins,
                &mut async |r| platform.provide(r).await,
                || pending
            ))
            .unwrap()
    );
    assert!(c.request_wake(&mut pins).unwrap());
    platform.command(&mut c, Op::Wake);
    client.route(&platform, &mm, regions);
    let stale = client.traffic(&mut platform, 2);
    let crash = client.crash(&platform);
    client.isolate();
    platform.command(&mut c, Op::Reset(Reset::Cold));
    client.reset();
    mm.run(maps.revoke(&mm, &mut unit)).unwrap();
    assert!(maps.released());
    mm.run(maps.install(&mm, &mut unit)).unwrap();
    platform.command(&mut c, Op::Rom);
    client.route(&platform, &mm, regions);
    client.load(&mut platform, b"new image");
    client.isolate();
    platform.command(&mut c, Op::Boot(Boot::Normal));
    client.route(&platform, &mm, regions);
    client.negotiate(&mut platform);
    pins.signal(Signal::PeerActive, true);
    c.online(&clock, &pins).unwrap();
    assert_eq!(
        client.ipc.on_irq(&client.s, crash),
        Err(exynos_cpif::Invalid::Stale.into())
    );
    assert_eq!(
        client.packet.on_irq(&client.s, stale),
        Err(exynos_pktproc::Invalid::State.into())
    );
    for packet in 3..12 {
        assert_eq!(client.traffic(&mut platform, packet).queues(), 8);
    }
    client.isolate();
    platform.command(&mut c, Op::Stop);
    client.reset();
    mm.run(maps.revoke(&mm, &mut unit)).unwrap();
    assert!(maps.released());
    unit.stop(&mm).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(pins.violations(), 0);
    let trace = client.s.records();
    assert_eq!(audit::fences(&trace, &[]).next(), None);
    assert_eq!(audit::sync(&trace, &[]).next(), None);
    clock.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
}
