//! Domain, power and dense firmware access tests.
use gcip::{
    image::{Config, Target},
    kci::{REVERSE, Response},
};
use gcip_runtime::{
    Access, Change, Domain, Error, Grant, Import, Invalid, Lease, Power, Signals, Stage, Votes,
    Window,
};
use gcip_runtime_model::{Fault, Platform};
use hw::{BusAddr, Kind, NopHal, Segment, exec::step, testing::assert_send};
use probe::audit;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const CTX: Domain = Domain::Client(7);
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn grant(start: u64, access: Access) -> Grant {
    Grant::new(start, 0x1_0000_0000 + start, 4096, access).unwrap()
}
fn plan() -> Lease<3> {
    let mut lease = Lease::new(Target::Dsp, CTX);
    lease.add(grant(0x1000, Access::Read)).unwrap();
    lease
        .payload(&[
            grant(0x2000, Access::ReadWrite),
            grant(0x3000, Access::Read),
        ])
        .unwrap();
    lease
}
fn seg(addr: u64, len: u32) -> Segment {
    Segment::new(BusAddr(addr), len)
}
fn enable(s: &Sim<FlatRegs>, p: &mut Platform) -> Power {
    let mut power = Power::default();
    s.run(power.enable(s, p, 500)).unwrap();
    power
}
fn cancel(op: impl core::future::Future) {
    let mut fut = core::pin::pin!(op);
    assert!(step(fut.as_mut()).is_pending());
}

#[test]
fn install_permissions_and_inverse_order() {
    let s = world();
    let mut p = Platform::default();
    let mut l = plan();
    let mut power = enable(&s, &mut p);
    assert!(!l.allows(seg(0x2000, 1024), true));
    s.run(l.bind(&s, &mut p)).unwrap();
    assert_eq!(l.stage(), Stage::Active);
    assert!(!l.allows(seg(0x1000, 1024), false));
    assert!(l.allows(seg(0x2000, 4096), true));
    assert!(l.allows(seg(0x3fff, 1), false));
    assert!(!l.allows(seg(0x3fff, 1), true));
    assert!(!l.allows(seg(0x2fff, 2), false));
    assert!(!l.allows(seg(u64::MAX, 2), false));
    assert_eq!(
        p.translate(CTX, seg(0x2030, 4096 - 48), true),
        Some(0x1_0000_2030)
    );
    assert_eq!(p.translate(Domain::Firmware, seg(0x2030, 4), false), None);
    assert_eq!(p.translate(CTX, seg(0x3010, 4), true), None);
    assert_eq!(
        s.run(l.bind(&s, &mut p)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(l.release(&s, &mut p)).unwrap();
    let list = l.grants();
    assert_eq!(
        &p.changes()[6..],
        &[
            Change::Attach(CTX),
            Change::Detach(CTX),
            Change::Unmap(CTX, list[2]),
            Change::Unmap(CTX, list[1]),
            Change::Unmap(CTX, list[0])
        ]
    );
    assert!(!l.allows(seg(0x2000, 1), true));
    s.run(power.disable(&s, &mut p)).unwrap();
    assert!(p.idle());
}

#[test]
fn failed_or_cancelled_mapping_always_rolls_back() {
    for skip in 0..4 {
        for f in [
            Fault::Before(Kind::Device),
            Fault::After(Kind::Device),
            Fault::Hold,
        ] {
            let s = world();
            let mut p = Platform::default();
            let mut l = plan();
            let mut power = enable(&s, &mut p);
            p.inject(skip, f);
            if f == Fault::Hold {
                cancel(l.bind(&s, &mut p));
            } else {
                assert!(s.run(l.bind(&s, &mut p)).is_err());
            }
            assert_eq!(l.stage(), Stage::Binding);
            assert!(!l.allows(seg(0x2000, 1), false));
            s.run(l.release(&s, &mut p)).unwrap();
            s.run(power.disable(&s, &mut p)).unwrap();
            assert!(p.idle());
        }
    }
}
#[test]
fn cancelled_detach_retries_the_same_call() {
    for skip in 0..4 {
        let s = world();
        let mut p = Platform::default();
        let mut l = plan();
        let mut power = enable(&s, &mut p);
        s.run(l.bind(&s, &mut p)).unwrap();
        p.inject(skip, Fault::Hold);
        cancel(l.release(&s, &mut p));
        assert_eq!(l.stage(), Stage::Releasing);
        let at = p.changes().len();
        s.run(l.release(&s, &mut p)).unwrap();
        assert_eq!(p.changes()[at - 1], p.changes()[at]);
        s.run(power.disable(&s, &mut p)).unwrap();
        assert!(p.idle());
    }
}
#[test]
fn power_handles_unconfirmed_effects_and_superseding_votes() {
    for skip in 0..3 {
        let s = world();
        let mut p = Platform::default();
        let mut power = Power::default();
        p.inject(skip, Fault::Hold);
        cancel(power.enable(&s, &mut p, 500));
        assert!(power.held());
        assert_eq!(power.rate(), None);
        s.run(power.disable(&s, &mut p)).unwrap();
        assert!(p.idle());
        s.run(power.enable(&s, &mut p, 500)).unwrap();
        let at = p.changes().len();
        s.run(power.set(&s, &mut p, 500)).unwrap();
        assert_eq!(p.changes().len(), at);
        p.inject(0, Fault::After(Kind::Timeout));
        assert!(s.run(power.set(&s, &mut p, 300)).is_err());
        assert_eq!(p.rate(), 300);
        assert_eq!(power.rate(), None);
        s.run(power.set(&s, &mut p, 500)).unwrap();
        assert_eq!(p.rate(), 500);
        p.inject(skip, Fault::Hold);
        cancel(power.disable(&s, &mut p));
        assert!(s.run(power.set(&s, &mut p, 200)).is_err());
        s.run(power.disable(&s, &mut p)).unwrap();
        assert!(p.idle());
    }
}
#[test]
fn terminal_removal_preserves_references() {
    let s = world();
    let mut p = Platform::default();
    let mut l = plan();
    let mut power = enable(&s, &mut p);
    s.run(l.bind(&s, &mut p)).unwrap();
    p.vanish();
    assert_eq!(s.run(l.release(&s, &mut p)), Err(Error::Gone));
    assert_eq!(s.run(power.disable(&s, &mut p)), Err(Error::Gone));
    assert!(power.held());
    assert_eq!(l.stage(), Stage::Releasing);
}
#[test]
fn exact_image_authority_and_scratch_assignment() {
    let mut bytes = [0u8; 256];
    for (offset, word) in [
        (44, 2u32),
        (48, 0x2006),
        (52, 0x4000),
        (56, 0x6000),
        (60, 0x1000),
        (232, 1),
        (236, 0x9801),
    ] {
        bytes[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
    }
    let cfg = Config::parse(bytes).unwrap();
    let scratch = grant(0x9000, Access::ReadWrite);
    let fixed = Grant::new(0x2000, 0x4000, 4096, Access::Read).unwrap();
    let mut l = Lease::<4>::new(Target::Dsp, Domain::Firmware);
    for invalid in [
        &[fixed, scratch][..],
        &[scratch][..],
        &[scratch, fixed, fixed][..],
        &[
            scratch,
            Grant::new(0x2000, 0x4000, 4096, Access::ReadWrite).unwrap(),
        ][..],
        &[
            scratch,
            Grant::new(0x2000, 0x5000, 4096, Access::Read).unwrap(),
        ][..],
    ] {
        assert!(l.import(&cfg, Import::Host, invalid).is_err());
        assert_eq!(l.grants(), []);
    }
    l.import(&cfg, Import::Host, &[scratch, fixed]).unwrap();
    assert_eq!(l.grants(), &[scratch, fixed]);
    let mut private = Lease::<1>::new(Target::Dsp, CTX);
    private.import(&cfg, Import::Scratch, &[scratch]).unwrap();
    assert_eq!(private.grants(), &[scratch]);
}
#[test]
fn no_register_payload_or_physical_aliases() {
    let a = grant(0x2000, Access::Read);
    let b = grant(0x4000, Access::ReadWrite);
    let alias = Grant::new(0x5000, a.physical(), 4096, Access::ReadWrite).unwrap();
    let mut lease = Lease::<4>::new(Target::Dsp, CTX);
    lease.add(a).unwrap();
    for bad in [
        alias,
        a,
        grant(0x7000, Access::Register),
        grant(0x8000, Access::RegisterWrite),
        grant(1 << 32, Access::Read),
    ] {
        assert!(lease.payload(&[b, bad]).is_err());
        assert_eq!(lease.grants(), &[a]);
    }
    lease.payload(&[b]).unwrap();
    assert!(lease.add(grant(0x9000, Access::Read)).is_err());
    let mut tpu = Lease::<1>::new(Target::Tpu, CTX);
    tpu.add(grant(1 << 32, Access::ReadWrite)).unwrap();
}
#[test]
fn firmware_window_observes_dma_order_and_zero_extension() {
    let s = world();
    let mut w = Window::new(s.alloc(4096, 4096), 0x2_0000_0000).unwrap();
    assert_eq!(w.physical().bytes(), 4096);
    assert!(w.stage(&s, usize::MAX, &[1], 1).is_err());
    assert!(w.stage(&s, 4090, &[1], 7).is_err());
    w.stage(&s, 0, &[9; 16], 16).unwrap();
    w.stage(&s, 3, &[1, 2, 3], 6).unwrap();
    let mut out = [0; 12];
    w.snapshot(&s, 0, &mut out).unwrap();
    assert_eq!(out, [9, 9, 9, 1, 2, 3, 0, 0, 0, 9, 9, 9]);
    assert_eq!(audit::sync(&s.records(), &[]).collect::<Vec<_>>(), []);
}
fn response(code: u16, argument: u16, value: u32) -> Response {
    Response {
        sequence: REVERSE,
        code,
        argument,
        value,
    }
}
#[test]
fn independent_vote_domains_and_recovery_masks() {
    let mut signals = Signals::default();
    let mut p = Platform::default();
    signals.accept(Target::Dsp, &mut p, response(3, 1, 0x0040_0080));
    signals.accept(Target::Dsp, &mut p, response(6, 0, 0x0020_0004));
    assert_eq!(
        p.votes(),
        Votes {
            interconnect: 64000,
            memory: 128_000,
            coherent: 32000,
            dsu: 4000,
            scenario: false
        }
    );
    signals.accept(Target::Tpu, &mut p, response(3, 1, u32::MAX));
    assert!(p.votes().scenario);
    signals.accept(Target::Tpu, &mut p, response(3, 2, u32::MAX));
    assert!(p.votes().scenario);
    for r in [
        response(0x8004, 1, 0),
        response(4, 4, 0),
        response(5, 0, 23),
        response(10, 0, 3),
        response(8, 0, 1),
        response(7, 0, 4),
    ] {
        signals.accept(Target::Dsp, &mut p, r);
    }
    assert_eq!(signals.count(), 10);
    assert_eq!(signals.take_telemetry(), 5);
    assert_eq!(signals.take_telemetry(), 0);
    assert_eq!(signals.fatal(), 1 << 23);
    signals.retired(23);
    assert_eq!(signals.fatal(), 0);
    assert_eq!(signals.take_inactive(), 8);
    assert_eq!(signals.lockup(), Some(1));
    assert_eq!(signals.crash(), Some(4));
    signals.watchdog();
    assert_eq!(signals.crash(), Some(0x100));
    assert_eq!(p.events().len(), 10);
}
#[test]
fn futures_are_send_and_bounded() {
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut p = Platform::default();
    let mut l = plan();
    let mut power = Power::default();
    let sizes = [
        measured(l.bind(&h, &mut p)),
        measured(l.release(&h, &mut p)),
        measured(power.enable(&h, &mut p, 500)),
        measured(power.disable(&h, &mut p)),
    ];
    eprintln!("resource future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 512));
}
proptest! {
    #[test]
    fn generated_payload_bounds(addr in any::<u64>(),len in any::<u32>()){
        let g=grant(4096,Access::ReadWrite);
        let valid=addr>=4096&&len>0&&u128::from(addr)+u128::from(len)<=8192;
        prop_assert_eq!(g.allows(seg(addr,len),true),valid);
    }
    #[test]
    fn generated_aliases(a in 1u64..1<<20,b in 1u64..1<<20,n in 1u32..256,m in 1u32..256){
        let x=Grant::new(a<<12,0x1_0000_0000+(a<<12),n<<12,Access::Read).unwrap();
        let y=Grant::new(b<<12,0x1_0000_0000+(b<<12),m<<12,Access::Read).unwrap();
        prop_assert_eq!(x.conflicts(y),a+u64::from(n)>b&&b+u64::from(m)>a);
        prop_assert_eq!(x.aliases(y),x.conflicts(y));
    }
}
