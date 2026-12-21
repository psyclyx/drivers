//! Shared AXI attributes, stream ownership and physical ACPM grants.
use super::*;
use exynos_mfc::{CacheRoute, CacheState, Partitions};
use gs_acpm::Kind as ChannelKind;
use gs_acpm_model::{Firmware, bind};
use gs_slc::{Controller as Slc, Granule};
use gs_slc_model::Plugin;
use gs_ssmt::{Aperture, Field, regs as ssmt};
use gs_ssmt_model::{Fault as Override, Model, ModelConfig as Attributes, Signals};
use probe::{Faulty, Removal, audit};
use sim::FlatRegs;

const GRANTS: Partitions = Partitions {
    internal: 1,
    references: Some(3),
    pictures: Some(2),
};
const MINIMAL: Partitions = Partitions {
    internal: 3,
    references: None,
    pictures: None,
};
const HINTS: Cache = Cache {
    internal: true,
    references: true,
    pictures: Allocation::Partial(2),
    luma: true,
    chroma: true,
};

fn banks() -> (Sim<FlatRegs>, Sim<Model>, Sim<Model>) {
    let attr = Attributes {
        aperture: Aperture::Cache,
        streams: 0xffff,
        ..Attributes::default()
    };
    let sys = Sim::new(FlatRegs::new(0x408), DMA_BASE);
    sys.mmio().write(r::AX_CACHE, 0x1010);
    let first = Sim::new(Model::new(attr), DMA_BASE);
    let second = Sim::new(Model::new(attr), DMA_BASE);
    second.with_device(|d, _| assert!(d.seed(Field::WritePid, 3, 29)));
    (sys, first, second)
}

fn verify(s: &Sim<Model>, index: u8, write: bool, pid: u32, attr: u32, allocation: u32) {
    let allocate = (attr >> (2 * index)) & 3;
    let signal = s
        .with_device(|d, _| {
            d.resolve(
                index,
                write,
                Signals {
                    allocate,
                    ..Signals::default()
                },
            )
        })
        .unwrap();
    assert_eq!((signal.pid, signal.allocate), (pid, allocation));
}

#[test]
fn allocate_and_release_real_slc_partitions_around_a_decode() {
    let mut fw = Firmware::new(Plugin::default());
    fw.add(4, ChannelKind::Queue, 8, 8, true);
    let s = Sim::new(fw, DMA_BASE);
    let (sys, a, b) = banks();
    let channel_regs = s.mmio();
    let mut acpm = bind(&channel_regs, gs_acpm_model::CONFIG).unwrap();
    acpm.start(&s).unwrap();
    {
        let mut ch = acpm.channel::<8, _>(4, &s).unwrap();
        let mut cache = Slc::new(Granule::Kib8);
        s.run(cache.start(&mut ch, &s)).unwrap();
        let grants = [1, 2, 3].map(|virtual_id| {
            let cfg = gs_slc::Config {
                virtual_id,
                ..gs_slc_model::CONFIG
            };
            let id = s.run(cache.allocate(&mut ch, &s, cfg)).unwrap();
            s.run(cache.enable(&mut ch, &s, id)).unwrap();
            let grant = s.run(cache.check(&mut ch, &s)).unwrap().unwrap();
            assert_eq!(grant.partition, Some(id));
            assert_eq!(grant.bytes, 262_144);
            id
        });
        let partitions = Partitions {
            internal: grants[0].id(),
            pictures: Some(grants[1].id()),
            references: Some(grants[2].id()),
        };
        assert_eq!(partitions, GRANTS);
        let mut route =
            CacheRoute::new(sys.mmio(), a.mmio(), b.mmio(), partitions.mask().unwrap()).unwrap();
        route.apply(&sys, partitions).unwrap();
        let (sim, mut codec) = active();
        let hints = partitions.check(HINTS, Size::new(64, 32).unwrap()).unwrap();
        let instance = setup(
            &sim,
            Setup::decoder(Codec::H264, format(Pixel::Nv12)),
            65536,
        )
        .with_cache(hints);
        let id = open(&sim, &mut codec, instance);
        let parsed = parse(&sim, &mut codec, id);
        release(&mut codec, id, parsed);
        cmd(&sim, &mut codec, id, Request::Init(None));
        let (input, output) = pair(&sim, &mut codec, id, 0, 13);
        let frame = cmd(&sim, &mut codec, id, decode(input, output));
        release(&mut codec, id, frame);
        let attr = |i| reg(&sim, r::D_AXI_RD_ATTR0_SLC.at(i, 4));
        for i in [4, 6, 7, 8, 9, 13] {
            verify(&a, i, false, 1, attr(0), 1);
            verify(&a, i, true, 1, attr(1), 1);
        }
        for i in 0..4 {
            verify(&a, i, false, 3, attr(0), 1);
        }
        for i in 0..8 {
            verify(&b, i, false, 3, attr(2), 1);
        }
        verify(&a, 10, true, 2, attr(1), 2);
        verify(&b, 3, true, 2, attr(3), 2);
        close(&sim, &mut codec, id);
        sim.run(codec.stop(&sim)).unwrap();
        route.stop(&sys).unwrap();
        for grant in grants.into_iter().rev() {
            s.run(cache.disable(&mut ch, &s, grant)).unwrap();
            let update = s.run(cache.check(&mut ch, &s)).unwrap().unwrap();
            assert_eq!(update.partition, Some(grant));
            assert_eq!(update.bytes, 0);
            s.run(cache.free(&mut ch, &s, grant)).unwrap();
        }
        cache.stop(&s).unwrap();
    }
    acpm.stop(&s).unwrap();
    assert_eq!(
        audit::fences(&s.records(), gs_acpm::regs::MBOX).collect::<Vec<_>>(),
        []
    );
}

#[test]
fn invalid_routes_leave_prior_grants_active() {
    let (sys, a, b) = banks();
    assert_eq!(
        CacheRoute::new(sys.mmio(), a.mmio(), b.mmio(), 0).err(),
        Some(Invalid::Partition.into())
    );
    let mut c = CacheRoute::new(sys.mmio(), a.mmio(), b.mmio(), 14).unwrap();
    assert_eq!(c.state(), CacheState::Attached);
    c.apply(&sys, GRANTS).unwrap();
    assert_eq!(c.active(), Some(GRANTS));
    for id in [0, 4, 63, 64, u8::MAX] {
        let p = Partitions {
            pictures: Some(id),
            ..GRANTS
        };
        assert_eq!(c.apply(&sys, p), Err(Invalid::Partition.into()));
        assert_eq!(c.active(), Some(GRANTS));
        assert_eq!(c.state(), CacheState::Running);
    }
    assert_eq!(
        MINIMAL.check(HINTS, Size::new(64, 32).unwrap()),
        Err(Invalid::Partition.into())
    );
    let malformed = Cache {
        pictures: Allocation::Partial(0),
        ..HINTS
    };
    assert_eq!(
        GRANTS.check(malformed, Size::new(64, 32).unwrap()),
        Err(Invalid::Parameters.into())
    );
    c.stop(&sys).unwrap();
}

#[test]
fn rejected_second_bank_retains_both_snapshots_until_stop() {
    let (sys, a, b) = banks();
    let mut c = CacheRoute::new(sys.mmio(), a.mmio(), b.mmio(), 14).unwrap();
    c.apply(&sys, MINIMAL).unwrap();
    let reg = ssmt::CACHE_PID_W.at(3, 4);
    b.with_device(|d, _| d.inject(Override::Stuck(reg)));
    assert!(matches!(
        c.apply(&sys, GRANTS),
        Err(Error::Device(DeviceFault::Route(_)))
    ));
    assert_eq!(c.state(), CacheState::Failed);
    assert_eq!(c.active(), None);
    assert_eq!(c.apply(&sys, GRANTS), Err(Invalid::State.into()));
    b.with_device(|d, _| d.inject(Override::Clear));
    c.stop(&sys).unwrap();
    assert_eq!(c.state(), CacheState::Stopped);
    assert_eq!(a.mmio().read(ssmt::CACHE_PID_R.at(4, 4)), 0);
    assert_eq!(b.mmio().read(reg), 29);
    assert_eq!(sys.mmio().read(r::AX_CACHE), 0x1010);
    c.apply(&sys, GRANTS).unwrap();
    b.with_device(|d, _| d.vanish());
    assert_eq!(c.stop(&sys), Err(Error::Gone));
    assert_eq!(c.stop(&sys), Err(Error::Gone));
    assert_eq!(c.apply(&sys, GRANTS), Err(Error::Gone));
}

fn run(k: u64) -> u64 {
    let (sys, a, b) = banks();
    let plan = Removal::after(k);
    let result = (|| -> exynos_mfc::Result<()> {
        let mut c = CacheRoute::new(
            Faulty::new(sys.mmio(), &plan),
            Faulty::new(a.mmio(), &plan),
            Faulty::new(b.mmio(), &plan),
            14,
        )?;
        c.apply(&sys, MINIMAL)?;
        assert_eq!(sys.mmio().read(r::AX_CACHE), 0xeeee);
        c.apply(&sys, GRANTS)?;
        assert_eq!(b.mmio().read(ssmt::CACHE_PID_W.at(3, 4)), 2);
        c.apply(&sys, MINIMAL)?;
        assert_eq!(b.mmio().read(ssmt::CACHE_PID_W.at(3, 4)), 29);
        c.stop(&sys)?;
        c.stop(&sys)?;
        assert_eq!(sys.mmio().read(r::AX_CACHE), 0x1010);
        Ok(())
    })();
    if k == u64::MAX {
        result.unwrap();
        for (events, map) in [
            (sys.records(), r::SYSREG),
            (a.records(), ssmt::CACHE_WINDOW),
            (b.records(), ssmt::CACHE_WINDOW),
        ] {
            assert_eq!(audit::fences(&events, map).collect::<Vec<_>>(), []);
            assert_eq!(audit::sync(&events, map).collect::<Vec<_>>(), []);
        }
        for bank in [a, b] {
            assert_eq!(bank.with_device(|m, _| m.rejected()), None);
        }
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0),
            Err(e) => assert_eq!(e, Error::Gone, "after {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn cache_registers_audit() {
    assert!(run(u64::MAX) > 400);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("MFC SSMT removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
