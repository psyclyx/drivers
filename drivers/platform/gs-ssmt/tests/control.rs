//! Configuration, ownership, fault injection and full-width routing.
use gs_ssmt::{
    Aperture, Config, Controller, Coverage, Error, Fault, Field, Invalid, Mode, Policy, Rule,
    Setting, State, Unsupported, prefix, regs, stream,
};
use gs_ssmt_model::{Fault as Injection, Model, ModelConfig, Signals};
use hw::{Barrier, Diag, Mmio, NopHal, testing::ZeroMmio};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};

fn world(aperture: Aperture, mode: Mode) -> Sim<Model> {
    Sim::new(
        Model::new(ModelConfig {
            aperture,
            mode,
            ..Default::default()
        }),
        DMA_BASE,
    )
}
const ATTR: Policy = Policy {
    read_pid: Setting::Fixed(2),
    write_pid: Setting::Fixed(3),
    axcache: Setting::Fixed(14),
    read_allocate: Setting::Fixed(1),
    write_allocate: Setting::Pass,
    ..Policy::KEEP
};
fn cfg() -> Config {
    Config::full(prefix(8), prefix(5), 0xc)
}

#[test]
fn checked_without_access() {
    let s = world(Aperture::Full, Mode::Clamp);
    assert!(matches!(
        Controller::<_, 7>::new(s.mmio(), cfg()),
        Err(Error::Invalid(Invalid::Config))
    ));
    assert!(matches!(
        Controller::<_, 0>::new(s.mmio(), cfg()),
        Err(Error::Invalid(Invalid::Config))
    ));
    assert!(matches!(
        Controller::<_, 129>::new(s.mmio(), cfg()),
        Err(Error::Invalid(Invalid::Config))
    ));
    let mut c = Controller::<_, 8>::new(s.mmio(), cfg()).unwrap();
    for (rule, error) in [
        (Rule::new(0, ATTR), Invalid::Streams),
        (Rule::new(0x100, ATTR), Invalid::Streams),
        (Rule::new(1, Policy::KEEP), Invalid::Empty),
        (
            Rule::new(1, Policy::partition(Setting::Fixed(0))),
            Invalid::Pid(0),
        ),
        (
            Rule::new(1, Policy::partition(Setting::Fixed(64))),
            Invalid::Pid(64),
        ),
        (
            Rule::new(1, Policy::identity(Setting::Fixed(5))),
            Invalid::Vid(5),
        ),
        (
            Rule::new(1, Policy::identity(Setting::Fixed(255))),
            Invalid::Vid(255),
        ),
        (
            Rule::new(
                1,
                Policy {
                    axcache: Setting::Fixed(16),
                    ..ATTR
                },
            ),
            Invalid::Attribute(16),
        ),
        (
            Rule::new(
                1,
                Policy {
                    read_allocate: Setting::Fixed(4),
                    ..ATTR
                },
            ),
            Invalid::Attribute(4),
        ),
    ] {
        assert_eq!(
            c.start(&s, &[Rule::new(2, ATTR), rule]),
            Err(Error::Invalid(error))
        );
    }
    let rule = Rule::new(0x20, ATTR);
    assert_eq!(
        c.start(&s, &[rule, rule]),
        Err(Error::Invalid(Invalid::Overlap))
    );
    assert_eq!(c.patch(&s, &[rule]), Err(Error::Invalid(Invalid::State)));
    assert_eq!(c.replace(&s, &[]), Err(Error::Invalid(Invalid::State)));
    assert_eq!(c.state(), State::Attached);
    assert_eq!(s.records(), []);
}

#[test]
fn preserve_unmodified_fields_and_restore_originals() {
    let s = world(Aperture::Full, Mode::Clamp);
    s.with_device(|m, _| {
        for f in Field::ALL {
            for i in 0..8 {
                assert!(m.seed(f, i, 0x22_0000 + u32::from(i) * 16 + f as u32));
            }
        }
    });
    let mut c = Controller::<_, 8>::new(s.mmio(), cfg()).unwrap();
    let identity = Rule::new(0x83, Policy::identity(Setting::Fixed(4)));
    let cache = Rule::new(0x81, ATTR);
    c.start(&s, &[identity, cache]).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.mode(), Some(Mode::Clamp));
    assert_eq!(c.owned().streams(Field::WriteVid), 0x83);
    assert_eq!(c.owned().streams(Field::WritePid), 0x81);
    let incoming = Signals {
        vid: 15,
        pid: 31,
        cache: 8,
        allocate: 2,
    };
    s.with_device(|m, _| {
        assert_eq!(
            m.resolve(0, false, incoming),
            Some(Signals {
                vid: 4,
                pid: 2,
                cache: 14,
                allocate: 1
            })
        );
        assert_eq!(
            m.resolve(7, true, incoming),
            Some(Signals {
                vid: 4,
                pid: 3,
                cache: 14,
                allocate: 2
            })
        );
        assert_eq!(m.word(Field::AxCache, 1), Some(0x22_0014));
    });
    assert_eq!(
        c.context(&s, 2, true),
        Err(Error::Unsupported(Unsupported::Policy))
    );
    let pass = Rule::new(1, Policy::identity(Setting::Pass));
    c.patch(&s, &[pass]).unwrap();
    assert_eq!(
        s.with_device(|m, _| m.resolve(0, true, incoming).unwrap().vid),
        15
    );
    c.replace(&s, &[cache]).unwrap();
    assert_eq!(c.owned().streams(Field::ReadVid), 0);
    assert_eq!(
        s.with_device(|m, _| m.word(Field::ReadVid, 7)),
        Some(0x22_0070)
    );
    c.stop(&s).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.owned(), Coverage::NONE);
    s.with_device(|m, _| {
        assert_eq!(m.rejected(), None);
        for f in Field::ALL {
            for i in 0..8 {
                assert_eq!(m.word(f, i), Some(0x22_0000 + u32::from(i) * 16 + f as u32));
            }
        }
    });
}

#[test]
fn identity_and_cache_subwindows() {
    let s = world(Aperture::Identity(Mode::Client), Mode::Client);
    let mut c = Controller::<_, 128>::new(
        s.mmio(),
        Config::identity(u128::MAX, u128::MAX, Mode::Client),
    )
    .unwrap();
    let no_pid = Rule::new(stream(127), Policy::partition(Setting::Pass));
    let pass = Rule::new(stream(127), Policy::identity(Setting::Pass));
    assert_eq!(
        c.start(&s, &[no_pid]),
        Err(Error::Unsupported(Unsupported::Aperture))
    );
    assert_eq!(
        c.start(&s, &[pass]),
        Err(Error::Unsupported(Unsupported::Policy))
    );
    assert_eq!(s.records(), []);
    c.start(&s, &[]).unwrap();
    c.context(&s, 127, true).unwrap();
    assert_eq!(s.mmio().read32(0x1fc), 127);
    assert_eq!(s.mmio().read32(0x3fc), 127);
    c.context(&s, 127, false).unwrap();
    assert_eq!(s.mmio().read32(0x1fc), 0);
    c.stop(&s).unwrap();
    let s = world(Aperture::Cache, Mode::Clamp);
    let mut c = Controller::<_, 128>::new(s.mmio(), Config::cache(u128::MAX, u64::MAX)).unwrap();
    assert_eq!(
        c.start(&s, &[pass]),
        Err(Error::Unsupported(Unsupported::Aperture))
    );
    c.start(&s, &[no_pid]).unwrap();
    assert_eq!(s.mmio().read32(0x1fc), 1 << 31);
    assert_eq!(s.mmio().read32(0x3fc), 1 << 31);
    c.patch(&s, &[Rule::new(stream(127), Policy::client_allocation())])
        .unwrap();
    assert_eq!(s.mmio().read32(0x9fc), 1 << 31);
    c.stop(&s).unwrap();
    assert_eq!(s.mmio().read32(0x9fc), 0);
}

#[test]
fn failed_replacement_keeps_old_and_new_snapshots() {
    let s = world(Aperture::Full, Mode::Client);
    let mut c = Controller::<_, 8>::new(s.mmio(), cfg()).unwrap();
    c.start(&s, &[Rule::new(1, ATTR)]).unwrap();
    let off = regs::PID_W.at(2, 4);
    s.with_device(|m, _| m.inject(Injection::Stuck(off)));
    let update = Rule::new(6, ATTR);
    assert_eq!(
        c.replace(&s, &[update]),
        Err(Error::Device(Fault::Write(off.offset)))
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.owned().streams(Field::ReadPid), 7);
    assert_eq!(s.mmio().read(regs::PID_R.at(2, 4)), 2);
    assert_eq!(s.mmio().read(regs::PID_R), 0);
    s.with_device(|m, _| m.inject(Injection::Stuck(regs::PID_R.at(2, 4))));
    assert!(matches!(c.stop(&s), Err(Error::Device(Fault::Write(_)))));
    assert_eq!(c.owned().streams(Field::ReadPid), 7);
    s.with_device(|m, _| m.inject(Injection::Clear));
    c.stop(&s).unwrap();
    for f in Field::ALL {
        for i in 0..8 {
            assert_eq!(s.with_device(|m, _| m.word(f, i)), Some(0));
        }
    }
}

#[test]
fn mode_change_and_removal() {
    let s = world(Aperture::Full, Mode::Client);
    let mut c = Controller::<_, 8>::new(s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.inject(Injection::Mode(2)));
    assert_eq!(
        c.start(&s, &[]),
        Err(Error::Unsupported(Unsupported::Mode(2)))
    );
    c.stop(&s).unwrap();
    s.with_device(|m, _| m.inject(Injection::Clear));
    let pass = Rule::new(stream(2), Policy::identity(Setting::Pass));
    assert_eq!(
        c.start(&s, &[pass]),
        Err(Error::Unsupported(Unsupported::Policy))
    );
    c.start(&s, &[]).unwrap();
    c.context(&s, 3, true).unwrap();
    s.with_device(|m, _| m.inject(Injection::Mode(0)));
    assert_eq!(c.patch(&s, &[]), Err(Error::Device(Fault::Changed)));
    assert_eq!(c.stop(&s), Err(Error::Device(Fault::Changed)));
    s.with_device(|m, _| m.inject(Injection::Clear));
    c.stop(&s).unwrap();
    c.start(&s, &[Rule::new(1, ATTR)]).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.stop(&s), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(c.start(&s, &[]), Err(Error::Gone));
    assert_eq!(c.patch(&s, &[]), Err(Error::Gone));
}

#[test]
fn maximum_width_is_bounded_and_send() {
    fn assert_send<T: Send>(_: &T) {}
    fn process<H: Barrier + Diag, M: Mmio>(c: &mut Controller<M, 128>, h: &H) {
        let rule = Rule::new(u128::MAX, Policy::identity(Setting::Fixed(1)));
        c.start(h, &[rule]).unwrap();
        c.stop(h).unwrap();
    }
    let s = world(Aperture::Full, Mode::Clamp);
    let cfg = Config::full(u128::MAX, 2, 0);
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    process(&mut c, &s);
    let cpu = Controller::<_, 128>::new(ZeroMmio, cfg).unwrap();
    assert_send(&cpu);
    assert!(core::mem::size_of_val(&cpu) < 4096);
    let mut small = Controller::<_, 4>::new(ZeroMmio, Config::cache(15, 3)).unwrap();
    small.start(&NopHal::new(), &[]).unwrap();
}

proptest! {
    #[test]
    fn each_subwindow_stays_in_bounds(index in any::<u8>()){
        for view in [Aperture::Full,Aperture::Identity(Mode::Clamp),Aperture::Cache]{
            let mut addresses=Vec::new();
            for f in Field::ALL{
                if let Some(r)=f.reg(view,index){
                    prop_assert!(index<128);
                    prop_assert_eq!(r.offset%4,0);
                    prop_assert!(r.offset+4<=view.bytes());
                    prop_assert!(!addresses.contains(&r));
                    addresses.push(r);
                }
            }
        }
    }
    #[test]
    fn mask_sets_and_overlap(read in 1u128..=u128::MAX,write in 1u128..=u128::MAX){
        let c=Config::cache(u128::MAX,1);
        let r=Rule::new(read,Policy{read_pid:Setting::Fixed(0),..Policy::KEEP});
        let w=Rule::new(write,Policy{write_pid:Setting::Fixed(0),..Policy::KEEP});
        let selected=c.check(None,&[r,w]).unwrap();
        prop_assert_eq!(selected.streams(Field::ReadPid),read);
        prop_assert_eq!(selected.streams(Field::WritePid),write);
        let collision=Rule::new(write,r.policy);
        prop_assert_eq!(c.check(None,&[r,collision]).is_ok(),read&write==0);
    }
    #[test]
    fn sparse_ownership_restored(mask in 1u16..=u16::MAX,boot in 0u32..u32::MAX,pid in 0u8..64){
        let s=world(Aperture::Cache,Mode::Clamp);
        let mut c=Controller::<_,16>::new(s.mmio(),Config::cache(u128::from(mask),1<<pid)).unwrap();
        for i in 0..16{s.with_device(|m,_|m.seed(Field::ReadPid,i,boot));}
        c.start(&s,&[Rule::new(u128::from(mask),Policy::partition(Setting::Fixed(pid)))]).unwrap();
        for i in 0..16{
            let expected=if mask&(1<<i)!=0{u32::from(pid)}else{boot};
            prop_assert_eq!(s.with_device(|m,_|m.word(Field::ReadPid,i)),Some(expected));
        }
        c.stop(&s).unwrap();
        for i in 0..16{prop_assert_eq!(s.with_device(|m,_|m.word(Field::ReadPid,i)),Some(boot));}
    }
}
