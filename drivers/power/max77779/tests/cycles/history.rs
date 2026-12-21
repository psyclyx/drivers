//! FullCap history over a page-splitting EEPROM provider.
use super::{Error, Fixture, Invalid, MemoryFault, PauseAfter, eeprom, pin, setup, step, words};
use max77779::{
    health::History,
    record::history::{BYTES, Fade, Filter, Layout, Log},
};
use max77779_model::NV;
use proptest::prelude::*;

const LAYOUT: Layout = Layout::new(27, 16, 10).unwrap();

fn sample(f: &mut Fixture, cycles: u16) -> History {
    words(&mut f.bus).reg[0x17] = cycles * 4;
    f.sim.run(f.gauge.history(&mut f.bus, &f.sim, NV)).unwrap()
}

fn flush(f: &mut Fixture, log: &mut Log) -> max77779::Result<()> {
    f.sim.run(log.flush(&mut f.rom, &mut f.storage, &f.sim))
}

fn loss(f: &mut Fixture, log: &Log) -> max77779::Result<Fade> {
    f.sim.run(log.fade(&mut f.rom, &mut f.storage, &f.sim, 3))
}

#[test]
fn gauges_and_erased_slots() {
    let mut f = setup(0, 0);
    let mut log = Log::new(LAYOUT, None);
    eeprom(&mut f.storage).data_mut().fill(0xff);
    assert_eq!(loss(&mut f, &log), Err(Error::Invalid(Invalid::State)));
    let mut hist = sample(&mut f, 0);
    assert_eq!(log.stage(&hist), Ok(false));
    hist.learned.cycles = 4;
    assert_eq!(log.stage(&hist), Ok(true));
    assert_eq!(log.stage(&hist), Err(Error::Invalid(Invalid::State)));
    assert_eq!(loss(&mut f, &log), Err(Error::Invalid(Invalid::State)));
    flush(&mut f, &mut log).unwrap();
    assert_eq!(loss(&mut f, &log), Ok(Fade::default()));
    assert_eq!(log.stage(&hist), Ok(false));

    // Deliberately leave the fourth slot erased.
    for (cycle, nominal, reported) in [
        (10, 110, 79),
        (20, 100, 99),
        (30, 91, 101),
        (50, 80, 78),
        (60, 90, 97),
    ] {
        hist.design = 100;
        hist.learned.full_nom = nominal;
        hist.learned.full_rep = reported;
        hist.learned.cycles = cycle * 4;
        assert_eq!(log.stage(&hist), Ok(true));
        flush(&mut f, &mut log).unwrap();
        if cycle == 30 {
            assert_eq!(
                loss(&mut f, &log),
                Ok(Fade {
                    nominal: 0,
                    reported: 1,
                    samples: 3
                })
            );
        }
    }
    assert_eq!(
        loss(&mut f, &log),
        Ok(Fade {
            nominal: 10,
            reported: 2,
            samples: 4
        })
    );
    hist.learned.cycles = 2;
    assert_eq!(log.stage(&hist), Err(Error::Invalid(Invalid::Record)));
    hist.learned.cycles = 400;
    hist.learned.tempco = u16::MAX;
    hist.learned.rcomp0 = u16::MAX;
    assert_eq!(log.stage(&hist), Err(Error::Invalid(Invalid::Record)));
    eeprom(&mut f.storage).data_mut().fill(0xff);
    assert_eq!(loss(&mut f, &log), Err(Error::Invalid(Invalid::Record)));
    f.storage.vanish();
    assert_eq!(loss(&mut f, &log), Err(Error::Gone));
}

#[test]
fn interruption_preserves_the_record_and_saved_cycle() {
    let mut paused = 0;
    for at in 1..=12 {
        let mut f = setup(0, 0);
        let mut log = Log::new(LAYOUT, Some(39));
        let h = sample(&mut f, 40);
        let addr = LAYOUT.offset(40) as usize;
        assert!(addr % 16 + BYTES > 16);
        let expected = h.record().unwrap();
        assert!(log.stage(&h).unwrap());
        {
            let mut b = PauseAfter::new(&mut f.storage, at);
            if step(pin!(log.flush(&mut f.rom, &mut b, &f.sim))).is_ready() {
                break;
            }
        }
        paused += 1;
        assert_eq!(log.saved(), Some(39));
        assert!(log.dirty());
        f.restart();
        assert_eq!(
            log.stage(&sample(&mut f, 41)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(loss(&mut f, &log), Err(Error::Invalid(Invalid::State)));
        flush(&mut f, &mut log).unwrap();
        assert_eq!(log.saved(), Some(40));
        assert_eq!(
            &eeprom(&mut f.storage).data()[addr..addr + BYTES],
            &expected
        );
        assert!(!log.dirty());
    }
    assert!((5..12).contains(&paused));
    println!("{paused} history pauses");
}

#[test]
fn readback_failure_and_last_bucket() {
    let mut f = setup(0, 0);
    let mut log = Log::new(LAYOUT, Some(150));
    let mut h = sample(&mut f, 305);
    h.design = 4000;
    h.learned.full_nom = 4200;
    h.learned.full_rep = 3700;
    log.stage(&h).unwrap();
    eeprom(&mut f.storage).inject(MemoryFault::Corrupt);
    assert!(flush(&mut f, &mut log).is_err());
    assert_eq!(log.saved(), Some(150));
    assert!(log.dirty());
    f.restart();
    flush(&mut f, &mut log).unwrap();
    assert_eq!(
        loss(&mut f, &log),
        Ok(Fade {
            nominal: -5,
            reported: 8,
            samples: 1
        })
    );
    assert_eq!(
        &eeprom(&mut f.storage).data()[207..219],
        &h.record().unwrap()
    );
}

fn packed(a: u16, b: u16) -> [u8; BYTES] {
    let mut r = [0; BYTES];
    r[5..9].copy_from_slice(&(u32::from(a) | u32::from(b) << 10 | 0xfff0_0000).to_le_bytes());
    r
}

#[test]
fn bounds() {
    assert!(Layout::new(0, 0, 10).is_none());
    assert!(Layout::new(0, 1, 0).is_none());
    assert!(Layout::new(u32::MAX - 10, 1, 1).is_none());
    let one = Layout::new(u32::MAX - 11, 1, 1).unwrap();
    assert_eq!(one.offset(65535), u32::MAX - 11);
    assert!(one.window(0, 0).is_err());
    assert_eq!(
        one.window(65535, 1).unwrap().collect::<Vec<_>>(),
        [u32::MAX - 11]
    );
    let mut filter = Filter::default();
    assert!(filter.push(&packed(0, 790)).is_err());
    assert!(filter.push(&packed(800, 0)).is_err());
    for _ in 0..257 {
        filter.push(&packed(1023, 1)).unwrap();
    }
    assert!(filter.push(&packed(1023, 1)).is_err());
    assert_eq!(
        filter.finish(),
        Ok(Fade {
            nominal: -27,
            reported: 100,
            samples: 257
        })
    );
}

proptest! {
    #[test]
    fn extent(base in any::<u32>(), n in 1..=u16::MAX, interval in 1..=u16::MAX, cycle in any::<u16>(), depth in 1..=u8::MAX) {
        if let Some(layout)=Layout::new(base,n,interval){
            let window=layout.window(cycle,depth).unwrap();
            let offsets:Vec<_>=window.collect();
            prop_assert_eq!(offsets.is_empty(),cycle/interval<u16::from(depth));
            prop_assert!(offsets.len()<=usize::from(depth)+2);
            if let Some(&newest)=offsets.first(){prop_assert_eq!(newest,layout.offset(cycle));}
            prop_assert!(offsets.windows(2).all(|a|a[0]-a[1]==12));
            prop_assert!(offsets.iter().all(|&a|a>=base && (a-base)/12<u32::from(n) && a.checked_add(11).is_some()));
        }
    }

    #[test]
    fn filter_matches_sorted_columns(mut a in prop::collection::vec(1..1023u16,1..=257)){
        let mut filter=Filter::default();
        for &v in &a {
            filter.push(&packed(v,1023-v)).unwrap();
            filter.push(&[0xff;BYTES]).unwrap();
        }
        a.sort_unstable();
        let data=if a.len()>2{&a[1..a.len()-1]}else{&a[..]};
        let sum=data.iter().copied().map(u32::from).sum::<u32>();
        let n=data.len() as u32;
        let fade=filter.finish().unwrap();
        prop_assert_eq!(fade.samples as usize,a.len());
        prop_assert_eq!(fade.nominal,100-(sum/(8*n)) as i8);
        prop_assert_eq!(fade.reported,100-((1023*n-sum)/(8*n)) as i8);
    }
}

#[test]
fn futures() {
    let mut f = setup(1, 0);
    let mut log = Log::new(LAYOUT, None);
    let hal = hw::NopHal;
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    {
        let future = log.flush(&mut f.rom, &mut bus, &hal);
        hw::testing::assert_send(&future);
        println!("save history {}", size_of_val(&future));
    }
    let future = log.fade(&mut f.rom, &mut bus, &hal, 3);
    hw::testing::assert_send(&future);
    println!("read history {}", size_of_val(&future));
}
