//! End-to-end grants over FF-A fragments and monitor removal.
use gs_secure_buffer::{Config, Controller, Error, Invalid, Kind, Placement, State};
use hw::{BusAddr, DmaBuffer, Segment};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use trusty_smc_model::{CONDUIT, Conduit, Injection, Model};

const CFG: Config = Config {
    protection_id: 9,
    alignment: 4096,
    kind: Kind::Chunks,
    video_padding: false,
    dynamic: false,
};
const EMPTY: Segment = Segment::new(BusAddr(0), 0);

#[test]
fn scatterlist_crosses_mailbox() {
    let s = Sim::new(Model::default(), BusAddr(0x1_0000_0000));
    let mut service = trusty_smc::Controller::<_, _, 2>::new(
        Conduit::new(&s, s.mmio()),
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        trusty_smc::Config::LINUX,
    );
    service.start(&s).unwrap();
    let mut pages: Vec<_> = (0..253).map(|_| s.alloc(4096, 8192)).collect();
    let expected: Vec<_> = pages
        .iter()
        .map(|d| Segment::new(d.bus_addr(), 4096))
        .collect();
    let mut list = vec![EMPTY; 253];
    let mut pool = Controller::<_, 2>::new();
    let lease = pool
        .reserve(
            &s,
            CFG,
            253 * 4096 - 1,
            Placement::First,
            &mut pages,
            &mut list,
        )
        .unwrap();
    let window = pool.lend(&s, &mut service, &lease).unwrap();
    assert_eq!(window, Segment::new(BusAddr(0x4000_0000), 253 * 4096));
    s.with_device(|d, _| {
        assert!(d.valid);
        let grant = d.grants.values().next().unwrap();
        assert_eq!(grant.tag, 0x4000_0000_0000_0009);
        assert_eq!(grant.segments, expected);
        assert!(grant.lend);
        assert_eq!((grant.permissions, grant.attributes), (2, 0x2f));
        assert_eq!(d.frames.iter().filter(|r| r[0] == 0x8400_007b).count(), 1);
        d.inject(Injection::Ffa(-6));
    });
    assert!(pool.reclaim(&s, &mut service, &lease).is_err());
    assert_eq!(pool.state(&lease), Ok(State::Reclaiming));
    assert!(pool.release(&s, &lease).is_err());
    assert_eq!(pool.window(&lease), Err(Error::Invalid(Invalid::State)));
    pool.reclaim(&s, &mut service, &lease).unwrap();
    let backing = pool.release(&s, &lease).unwrap();
    assert_eq!(backing.segments, expected);
    assert_eq!(pool.occupied(), 0);
    service.stop(&s).unwrap();
    s.with_device(|d, _| assert!(d.valid && d.grants.is_empty()));
}

#[test]
fn rejected_lend_keeps_pages_local() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut t = trusty_smc::Controller::<_, _, 1>::new(
        Conduit::new(&s, s.mmio()),
        s.alloc(4096, 4096),
        s.alloc(4096, 4096),
        trusty_smc::Config::LINUX,
    );
    t.start(&s).unwrap();
    let mut pool = Controller::<_, 1>::new();
    let mut chunks = [s.alloc(4096, 4096)];
    let mut scratch = [EMPTY];
    let l = pool
        .reserve(&s, CFG, 4, Placement::First, &mut chunks, &mut scratch)
        .unwrap();
    s.with_device(|d, _| d.inject(Injection::Ffa(-2)));
    assert!(pool.lend(&s, &mut t, &l).is_err());
    assert!(!t.uncertain());
    assert_eq!(pool.state(&l), Ok(State::Reserved));
    pool.release(&s, &l).unwrap();
    t.stop(&s).unwrap();
}

fn run(plan: &Removal) -> (Sim<Model>, Result<(), hw::Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = (|| {
        let mut t = trusty_smc::Controller::<_, _, 1>::new(
            Conduit::new(&s, m),
            s.alloc(4096, 4096),
            s.alloc(4096, 4096),
            trusty_smc::Config::LINUX,
        );
        t.start(&s).map_err(|e| e.kind())?;
        let mut pool = Controller::<_, 1>::new();
        let mut chunks = [s.alloc(4096, 4096)];
        let mut scratch = [EMPTY];
        let l = pool
            .reserve(&s, CFG, 2048, Placement::First, &mut chunks, &mut scratch)
            .unwrap();
        if let Err(e) = pool.lend(&s, &mut t, &l) {
            assert_eq!(pool.state(&l), Ok(State::Quarantined));
            assert!(pool.release(&s, &l).is_err());
            return Err(e.kind());
        }
        if let Err(e) = pool.reclaim(&s, &mut t, &l) {
            assert_eq!(pool.state(&l), Ok(State::Reclaiming));
            assert!(pool.release(&s, &l).is_err());
            return Err(e.kind());
        }
        pool.release(&s, &l).unwrap();
        t.stop(&s).map_err(|e| e.kind())
    })();
    (s, result)
}

#[test]
fn audit_and_removal() {
    let clean = Removal::after(u64::MAX);
    let (s, r) = run(&clean);
    r.unwrap();
    assert_eq!(audit::fences(&s.records(), CONDUIT).count(), 0);
    assert_eq!(audit::sync(&s.records(), CONDUIT).count(), 0);
    println!("{} accesses", clean.accesses());
    for n in 0..=clean.accesses() {
        let fault = Removal::after(n);
        match run(&fault).1 {
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "{n}"),
            Err(k) => assert_eq!(k, hw::Kind::Gone, "{n}"),
        }
    }
}
