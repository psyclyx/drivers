//! Physical ACPM grant, SSMT routing, vote publication and retirement.
use super::*;
use google_bigwave::{Cache, Partition};
use google_bigwave_model::Power;
use gs_acpm::Kind as ChannelKind;
use gs_acpm_model::{Firmware, bind};
use gs_slc::{Controller as Slc, Granule};
use gs_slc_model::Plugin;
use gs_ssmt::{Aperture, Field as Attribute, regs as ssmt};
use gs_ssmt_model::{Fault as Inject, Model as Table, ModelConfig as ConfigTable, Signals};
use probe::{Faulty, Removal, audit};

use crate::policy::{BASE, ENCODE, policy};
use google_bigwave::{Demand, Vote, Votes};

fn bank() -> Sim<Table> {
    let s = Sim::new(
        Table::new(ConfigTable {
            aperture: Aperture::Cache,
            streams: u128::from(u32::MAX),
            ..ConfigTable::default()
        }),
        DMA_BASE,
    );
    s.with_device(|m, _| {
        assert!(m.seed(Attribute::ReadPid, 1, 55));
        assert!(m.seed(Attribute::WritePid, 3, 56));
        assert!(m.seed(Attribute::AxCache, 31, 3));
    });
    s
}

fn check(s: &Sim<Table>, index: u8, write: bool, pid: u32) {
    let incoming = Signals {
        allocate: 2,
        cache: 1,
        ..Signals::default()
    };
    let result = s
        .with_device(|m, _| m.resolve(index, write, incoming))
        .unwrap();
    assert_eq!((result.allocate, result.cache, result.pid), (2, 14, pid));
}

#[test]
fn slc_grant_lives_through_decode_encode_and_resize() {
    let mut fw = Firmware::new(Plugin::default());
    fw.add(4, ChannelKind::Queue, 8, 8, true);
    let bus = Sim::new(fw, DMA_BASE);
    let mailbox = bus.mmio();
    let mut acpm = bind(&mailbox, gs_acpm_model::CONFIG).unwrap();
    acpm.start(&bus).unwrap();
    {
        let mut channel = acpm.channel::<8, _>(4, &bus).unwrap();
        let mut slc = Slc::new(Granule::Kib8);
        bus.run(slc.start(&mut channel, &bus)).unwrap();
        let grant = bus
            .run(slc.allocate(&mut channel, &bus, gs_slc_model::CONFIG))
            .unwrap();
        bus.run(slc.enable(&mut channel, &bus, grant)).unwrap();
        let resized = bus.run(slc.check(&mut channel, &bus)).unwrap().unwrap();
        assert_eq!(resized.partition, Some(grant));
        let mut partition = Partition {
            id: grant.id(),
            bytes: resized.bytes,
        };
        let registers = bank();
        let mut cache = Cache::new(registers.mmio(), 1 << grant.id()).unwrap();
        let rule = fields();
        let mut shadow = [0; WORDS];
        let engine = world();
        let (mut core, ports) = setup(&engine, &rule, &mut shadow);
        let mut power = Power::default();
        let mut votes = Votes::default();
        let table = policy(core.config().revision);
        for direction in [Direction::Decode, Direction::Encode] {
            let token = push(&mut core, ports, direction).unwrap();
            let dispatch = engine
                .run(core.reserve(&engine, table, &mut votes, &mut power))
                .unwrap()
                .unwrap();
            assert_eq!(power.applied.khz, 220_000);
            assert_eq!(
                power.applied.bandwidth,
                if direction == Direction::Decode {
                    BASE
                } else {
                    ENCODE
                }
            );
            cache.apply(&registers, direction, partition).unwrap();
            let id = u32::from(grant.id());
            check(&registers, 21, false, id);
            check(&registers, 31, true, 0);
            if direction == Direction::Decode {
                check(&registers, 1, false, 55);
                check(&registers, 25, false, id);
                check(&registers, 3, true, id);
            } else {
                check(&registers, 1, false, id);
                check(&registers, 25, false, 0);
                check(&registers, 3, true, 56);
            }
            engine.with_device(|m, _| m.enqueue(script()));
            let done = engine.run(core.execute(&engine, dispatch)).unwrap();
            assert_eq!(done.token, token);
            assert!(done.successful());
            core.release(token).unwrap();
            bus.with_device(|m, _| m.service.resize(grant.id(), 8));
            let notification = bus.run(slc.check(&mut channel, &bus)).unwrap().unwrap();
            assert_eq!(notification.partition, Some(grant));
            partition.bytes = notification.bytes;
            cache.resize(grant.id(), partition.bytes).unwrap();
            assert_eq!(cache.active(), Some((direction, partition)));
        }
        engine.advance(ms(5));
        assert!(core.expire(engine.now()).unwrap());
        engine.run(core.stop(&engine)).unwrap();
        cache.stop(&registers).unwrap();
        engine
            .run(votes.apply(&mut power, &engine, table.vote(Demand::default())))
            .unwrap();
        assert_eq!(votes.active(), Vote::default());
        assert_eq!(power.calls.len(), 3);
        bus.run(slc.disable(&mut channel, &bus, grant)).unwrap();
        assert_eq!(
            bus.run(slc.check(&mut channel, &bus))
                .unwrap()
                .unwrap()
                .bytes,
            0
        );
        bus.run(slc.free(&mut channel, &bus, grant)).unwrap();
        slc.stop(&bus).unwrap();
    }
    acpm.stop(&bus).unwrap();
    assert_eq!(
        audit::fences(&bus.records(), gs_acpm::regs::MBOX).collect::<Vec<_>>(),
        []
    );
    assert_eq!(
        audit::sync(&bus.records(), gs_acpm::regs::MBOX).collect::<Vec<_>>(),
        []
    );
}

const GRANT: Partition = Partition {
    id: 1,
    bytes: 512 << 10,
};
fn run(k: u64) -> u64 {
    let s = bank();
    let loss = Removal::after(k);
    let m = Faulty::new(s.mmio(), &loss);
    let result = (|| -> Result<()> {
        let mut c = Cache::new(m, 2)?;
        c.apply(&s, Direction::Decode, GRANT)?;
        c.apply(&s, Direction::Encode, GRANT)?;
        c.stop(&s)
    })();
    if k == u64::MAX {
        result.unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.word(Attribute::ReadPid, 1), Some(55));
            assert_eq!(m.word(Attribute::WritePid, 3), Some(56));
            assert_eq!(m.word(Attribute::AxCache, 31), Some(3));
            assert_eq!(m.rejected(), None);
        });
        let records = s.records();
        assert_eq!(
            audit::fences(&records, ssmt::CACHE_WINDOW).collect::<Vec<_>>(),
            []
        );
        assert_eq!(
            audit::sync(&records, ssmt::CACHE_WINDOW).collect::<Vec<_>>(),
            []
        );
    } else {
        match result {
            Ok(()) => assert_eq!(loss.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone, "after {k}"),
        }
    }
    loss.accesses()
}
#[test]
fn cache_registers() {
    assert!(run(u64::MAX) > 500);
}
#[test]
fn surprise_removal() {
    let n = run(u64::MAX);
    eprintln!("Bigwave SSMT removal sweep over {n} accesses");
    for k in 0..=n {
        run(k);
    }
}

#[test]
fn invalid_grant_or_rejected_route() {
    let s = bank();
    let mut c = Cache::new(s.mmio(), 2).unwrap();
    assert_eq!(c.resize(1, 2048), Err(Invalid::Partition.into()));
    c.apply(&s, Direction::Encode, GRANT).unwrap();
    for id in [0, 2, 64, 128] {
        assert_eq!(
            c.apply(&s, Direction::Decode, Partition { id, ..GRANT }),
            Err(Invalid::Partition.into())
        );
        assert_eq!(c.active(), Some((Direction::Encode, GRANT)));
    }
    s.with_device(|m, _| m.inject(Inject::Stuck(ssmt::CACHE_PID_W.at(3, 4))));
    assert!(matches!(
        c.apply(&s, Direction::Decode, GRANT),
        Err(Error::Device(DeviceFault::Route(_)))
    ));
    assert_eq!(c.active(), None);
    s.with_device(|m, _| m.inject(Inject::Clear));
    c.stop(&s).unwrap();
    assert_eq!(s.mmio().read(ssmt::CACHE_PID_W.at(3, 4)), 56);
}
