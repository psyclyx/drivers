use crate::{Domain, Profile, Ratios, Warnings, Zone, warning::smpl_mv};
#[kani::proof]
#[kani::unwind(5)]
fn level() {
    let code: u8 = kani::any();
    if let Some(v) = smpl_mv(code) {
        assert!(code <= 7 && (2600..=3300).contains(&v));
    }
    for z in [Zone::Cpu1, Zone::Cpu2, Zone::Tpu, Zone::Graphics] {
        if let Some(v) = z.ocp_ma(code) {
            assert!(code < 32 && v > 0);
            assert!(v <= z.ocp_ma(0).unwrap());
        }
    }
}
#[kani::proof]
fn flags() {
    let n: u32 = kani::any();
    if let Some(w) = Warnings::new(n) {
        assert_eq!(n & !Warnings::ALL.bits(), 0);
        let changed = w.with(Zone::Oilo1, true);
        assert!(changed.contains(Zone::Oilo1));
        assert_eq!(w.contains(Zone::Uvlo1), changed.contains(Zone::Uvlo1));
        assert_eq!(changed.with(Zone::Oilo1, w.contains(Zone::Oilo1)), w);
    } else {
        assert!(n > Warnings::ALL.bits());
    }
}
#[kani::proof]
fn aliases() {
    let p = Profile {
        step: kani::any(),
        ratios: if kani::any() {
            Ratios::Single(kani::any())
        } else {
            Ratios::Dual {
                heavy: kani::any(),
                light: kani::any(),
                filter: Some(kani::any()),
            }
        },
        output: None,
    };
    assert!(!p.valid(Domain::Aurora));
    assert_ne!(p.valid(Domain::Little), p.valid(Domain::Big));
}

#[kani::proof]
#[kani::unwind(20)]
fn latest_edge() {
    use crate::{Config, Governor, Timeouts};
    use hw::{Instant, time::ms};
    let mut cfg = Config::new([0u8], Timeouts::LINUX);
    cfg.timing.overload = Some(ms(8));
    let mut governor = Governor::new(&cfg).unwrap();
    let irq = Zone::Oilo1.mask();
    let repeat = Instant::from_nanos(kani::any());
    let low = Instant::from_nanos(kani::any());
    governor.assert(Instant::ZERO, irq).unwrap();
    governor.assert(repeat, irq).unwrap();
    assert_eq!(governor.overload_deadline(), Some(Instant::ZERO + ms(8)));
    governor.sample(low, irq, Warnings::NONE).unwrap();
    assert_eq!(governor.active().contains(Zone::Oilo1), low < repeat);
}
