//! Wrapped keys: mode selection, slot pairs and refusal by firmware.
mod common;
use common::*;
use hw::{Hal, Kind, Mmio};
use probe::{
    audit,
    fault::{Faulty, Removal},
};
use proptest::prelude::*;
use qcom_ice::{
    Config, Context, Engine, Error, Fault, Invalid, Profile, Unsupported,
    hwkm::{Firmware, Generation, translate},
    keys::{self, Update},
    regs,
};
use qcom_ice_model::{Fault as Inject, HOST, ModelConfig};

const GOOD: u32 = 0x287;

/// The secure monitor as the slave sees it.
struct Monitor(World);

impl Firmware for Monitor {
    type Error = Kind;
    type Wrapped<'a> = &'a [u8];
    fn program<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        slot: u8,
        key: Self::Wrapped<'_>,
    ) -> impl Future<Output = Result<(), Kind>> {
        let ok = key.len() == Generation::V2.wrapped_bytes()
            && self.0.with_device(|m, _| m.program(slot));
        core::future::ready(ok.then_some(()).ok_or(Kind::Device))
    }
    fn clear<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        slot: u8,
    ) -> impl Future<Output = Result<(), Kind>> {
        let ok = self.0.with_device(|m, _| m.clear(slot));
        core::future::ready(ok.then_some(()).ok_or(Kind::Device))
    }
}

fn sm8850(health: u32) -> World {
    world_with(ModelConfig {
        version: 0x0400_0000,
        key_manager: Some(health),
        ..ModelConfig::default()
    })
    .0
}

fn config() -> Config {
    Config {
        timeouts: fast(),
        ..Config::WRAPPED
    }
}

fn install(slot: u8) -> Update<&'static [u8]> {
    Update::Install {
        slot,
        data_unit: 4096,
        key: &[0; 100],
    }
}

#[test]
fn install_evict_and_reset() {
    let s = sm8850(GOOD);
    let p = Profile::discover(&s.mmio().window(HOST)).unwrap();
    let mut e = Engine::new(s.mmio(), config());
    assert_eq!(
        e.wrapped_slots(Monitor(s.clone())).err(),
        Some(Invalid::KeyManager.into())
    );
    s.run(e.start(&s)).unwrap();
    let mut fw = e.wrapped_slots(Monitor(s.clone())).unwrap();
    assert_eq!(fw.firmware_slot(3), Some(6));
    let mut slots = keys::Slots::external();
    s.run(slots.update(&s, &p, &mut fw, install(3))).unwrap();
    assert!(s.with_device(|m, _| m.bound(3, 8)));
    let io = Context {
        slot: 3,
        data_unit: 4096,
        dun: 0,
    };
    slots.check_io(&p, io, 4096, u64::MAX).unwrap();
    // Replacing a live key disarms it first; the model refuses otherwise.
    s.run(slots.update(&s, &p, &mut fw, install(3))).unwrap();
    s.run(slots.update(&s, &p, &mut fw, Update::Evict(3)))
        .unwrap();
    assert!(!s.with_device(|m, _| m.bound(3, 8)));
    assert!(slots.check_io(&p, io, 4096, u64::MAX).is_err());
    // A storage reset returns the engine to legacy mode.
    s.with_device(|m, _| m.reset());
    assert_eq!(
        s.run(slots.update(&s, &p, &mut fw, install(3))),
        Err(Fault::Manager(Kind::Device).into())
    );
    s.run(e.start(&s)).unwrap();
    s.run(slots.update(&s, &p, &mut fw, install(3))).unwrap();
    assert!(s.with_device(|m, _| m.bound(3, 8)));
    e.stop(&s).unwrap();
}

#[test]
fn refused_program_leaves_the_slot_disarmed() {
    let s = sm8850(GOOD);
    let p = Profile::discover(&s.mmio().window(HOST)).unwrap();
    let mut e = Engine::new(s.mmio(), config());
    s.run(e.start(&s)).unwrap();
    let mut fw = e.wrapped_slots(Monitor(s.clone())).unwrap();
    let mut slots = keys::Slots::external();
    s.run(slots.update(&s, &p, &mut fw, install(1))).unwrap();
    s.with_device(|m, _| m.inject(Inject::Refuse));
    assert_eq!(
        s.run(slots.update(&s, &p, &mut fw, install(1))),
        Err(Fault::Manager(Kind::Device).into())
    );
    assert_eq!(slots.pending(), Some(1));
    assert!(!s.with_device(|m, _| m.bound(1, 8)));
}

#[test]
fn unsupported_and_unhealthy_key_managers_fail_closed() {
    let s = sm8850(0x286);
    let mut e = Engine::new(s.mmio(), config());
    assert_eq!(s.run(e.start(&s)), Err(Fault::KeyManager(0x286).into()));
    let (s, _) = world();
    let mut e = Engine::new(s.mmio(), config());
    assert_eq!(
        s.run(e.start(&s)),
        Err(Unsupported::KeyManager { major: 3, minor: 1 }.into())
    );
}

#[test]
fn removal_and_ordering() {
    let run = |k| {
        let s = sm8850(GOOD);
        let removal = Removal::after(k);
        let m = Faulty::new(s.mmio(), &removal);
        let r = s
            .run_within(hw::time::ms(10), async {
                let p = Profile::discover(&m.window(HOST))?;
                let mut e = Engine::new(&m, config());
                e.start(&s).await?;
                let mut fw = e.wrapped_slots(Monitor(s.clone()))?;
                let mut slots = keys::Slots::external();
                slots.update(&s, &p, &mut fw, install(0)).await?;
                slots.update(&s, &p, &mut fw, Update::Evict(0)).await?;
                e.stop(&s)
            })
            .expect("bounded");
        assert!(audit::fences(&s.records(), regs::ICE).next().is_none());
        assert!(audit::sync(&s.records(), regs::ICE).next().is_none());
        (r, removal.accesses(), removal.lost_reads())
    };
    let (r, count, _) = run(u64::MAX);
    r.unwrap();
    for i in 0..count {
        match run(i) {
            (Ok(()), _, lost) => assert_eq!(lost, 0, "at {i}/{count}"),
            // The model's monitor sits behind the window, so it may see a
            // key slave that never heard the last writes.
            (Err(Error::Gone | Error::Device(Fault::Manager(_))), _, _) => {}
            (Err(e), _, _) => panic!("{e:?} at {i}/{count}"),
        }
    }
}

proptest! {
    #[test]
    fn slot_pairs(ipcat: u32, slot: u8) {
        let base = if ipcat >> 16 == 0x0200 { 10 } else { 0 };
        let want = u32::from(slot) * 2 + base;
        prop_assert_eq!(
            translate(Generation::V2, ipcat, slot).map(u32::from),
            (want < 256).then_some(want)
        );
        prop_assert_eq!(translate(Generation::V1, ipcat, slot), Some(slot));
    }
}
