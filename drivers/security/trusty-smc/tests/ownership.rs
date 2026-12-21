//! Full mailbox transactions and grant lifetime.
mod common;
use common::{bring_up, host, world, world_with};
use hw::{BusAddr, Segment};
use trusty::{Id, Transfer, Trusty};
use trusty_smc::{Config, Error, Fault, Invalid, State, Unsupported};
use trusty_smc_model::{Injection, ModelConfig};
fn entries(n: u64) -> Vec<Segment> {
    (0..n)
        .map(|i| {
            Segment::new(
                BusAddr(0x8000_0000 + i * 0x4000),
                if i % 2 == 0 { 4096 } else { 8192 },
            )
        })
        .collect()
}
#[test]
fn fragments() {
    for count in [1, 252, 253, 508, 509, 777] {
        let s = world();
        let mut t = bring_up(&s);
        assert_eq!(t.api(), 5);
        let list = entries(count);
        let x = Transfer {
            lend: count % 2 == 1,
            read_only: true,
            tag: 0xfeef_0123_9876_0000,
            ..Transfer::SHARED
        };
        let id = t.share(&s, &list, x).unwrap();
        assert_ne!(id.0 >> 32, 0);
        s.with_device(|d, _| {
            assert!(d.valid);
            let (tx, rx) = d.mailbox().unwrap();
            assert_eq!(tx.0, 0x1_4000_0000);
            assert_eq!(rx.0, tx.0 + 4096);
            let grant = &d.grants[&id.0];
            assert_eq!(grant.segments, list);
            assert_eq!(grant.attributes, 0x2f);
            assert_eq!(grant.permissions, 1);
            assert_eq!(grant.tag, x.tag);
            assert_eq!(grant.lend, x.lend);
            assert_eq!(
                d.frames.iter().filter(|r| r[0] == 0x8400_007b).count() as u64,
                (count + 3) / 256
            );
            d.inject(Injection::Ffa(-6));
        });
        assert_eq!(t.stop(&s), Err(Error::Invalid(Invalid::Handle)));
        assert_eq!(t.reclaim(&s, id), Err(Error::Device(Fault::Ffa(-6))));
        assert_eq!(t.stop(&s), Err(Error::Invalid(Invalid::Handle)));
        t.reclaim(&s, id).unwrap();
        assert_eq!(t.reclaim(&s, id), Err(Error::Invalid(Invalid::Handle)));
        t.stop(&s).unwrap();
        s.with_device(|d, _| assert!(d.valid && d.mailbox().is_none() && d.grants.is_empty()));
    }
}
#[test]
fn malformed_fragments() {
    for injection in [
        Injection::Offset,
        Injection::Early,
        Injection::Cookie,
        Injection::Duplicate,
    ] {
        let s = world();
        let mut t = bring_up(&s);
        let id = t.share(&s, &entries(1), Transfer::SHARED).unwrap();
        s.with_device(|d, _| d.inject(injection));
        let list = entries(510);
        assert_eq!(
            t.share(&s, &list[1..], Transfer::SHARED),
            Err(Error::Device(Fault::Ownership))
        );
        assert!(t.uncertain());
        assert_eq!(t.reclaim(&s, id), Err(Error::Device(Fault::Ownership)));
        assert!(t.stop(&s).is_err());
    }
}
#[test]
fn invalid_regions_and_capacity() {
    let s = world();
    let mut t = bring_up(&s);
    let a = |pa, n| Segment::new(BusAddr(pa), n);
    let page = a(4096, 4096);
    for list in [
        &[][..],
        &[a(0, 1)],
        &[a(10, 4096)],
        &[a(0, 0)],
        &[a(0x1_4000_0000, 4096)],
        &[a(0x1_4000_1000, 4096)],
        &[a(u64::MAX - 4095, 4096)],
        &[page, page],
        &[page, a(0, 8192)],
    ] {
        assert_eq!(
            t.share(&s, list, Transfer::SHARED),
            Err(Error::Invalid(Invalid::Region))
        );
    }
    let mut ids = [Id(0); 4];
    for (id, seg) in ids.iter_mut().zip(entries(4)) {
        *id = t.share(&s, &[seg], Transfer::SHARED).unwrap();
    }
    assert_eq!(
        t.share(&s, &[page], Transfer::SHARED),
        Err(Error::Invalid(Invalid::Capacity))
    );
    for id in ids {
        t.reclaim(&s, id).unwrap();
    }
    let id = t.share(&s, &[page, a(0, 4096)], Transfer::SHARED).unwrap();
    t.reclaim(&s, id).unwrap();
    t.stop(&s).unwrap();
}
#[test]
fn legacy() {
    for api in [0, 1, 2, 3, 4, u32::MAX] {
        let s = world_with(ModelConfig {
            api,
            ..ModelConfig::default()
        });
        let mut t = bring_up(&s);
        assert_eq!(t.api(), if api == u32::MAX { 0 } else { api });
        assert_eq!(t.endpoints(), None);
        assert_eq!(
            t.share(&s, &entries(2), Transfer::SHARED),
            Err(Error::Unsupported(Unsupported::Memory))
        );
        assert_eq!(
            t.share(
                &s,
                &entries(1),
                Transfer {
                    lend: true,
                    ..Transfer::SHARED
                }
            ),
            Err(Error::Unsupported(Unsupported::Memory))
        );
        let id = t.share(&s, &entries(1), Transfer::SHARED).unwrap();
        assert_eq!(id, Id(0x00ff_0000_8000_0703));
        assert_eq!(
            id.compat(t.api()).0,
            if api == 4 { id.0 } else { 0x8000_0000 }
        );
        t.reclaim(&s, id).unwrap();
        t.stop(&s).unwrap();
        s.with_device(|d, _| assert_eq!(d.frames.len(), 1));
    }
}
#[test]
fn handoff_errors() {
    let s = world_with(ModelConfig {
        ffa_version: 0x2_0000,
        ..ModelConfig::default()
    });
    let mut t = host(&s, Config::LINUX);
    assert_eq!(
        t.start(&s),
        Err(Error::Unsupported(Unsupported::Ffa(0x2_0000)))
    );
    assert_eq!(t.state(), State::Failed);
    let s = world();
    let mut t = host(&s, Config::LINUX);
    s.with_device(|d, _| d.inject(Injection::Ffa(-1)));
    assert_eq!(t.start(&s), Err(Error::Device(Fault::Ffa(-1))));
    t.start(&s).unwrap();
    s.with_device(|d, _| d.inject(Injection::Ffa(-3)));
    assert_eq!(t.stop(&s), Err(Error::Device(Fault::Ffa(-3))));
    t.stop(&s).unwrap();
    t.start(&s).unwrap();
    s.with_device(|d, _| d.vanish());
    assert_eq!(t.stop(&s), Err(Error::Gone));
}
