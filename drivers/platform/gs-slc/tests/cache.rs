//! Partition and PMON ownership across firmware failures and ID reuse.
use gs_slc::{
    Config, Controller, Error, Fault, Granule, Invalid, State, Unsupported,
    pmon::{self, Monitor},
    wire,
};
use gs_slc_model::{CONFIG, Plugin};
use hw::{NopHal, hal::block_on, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const H: NopHal = NopHal;
fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
fn setup() -> (Controller, Plugin) {
    let mut c = Controller::new(Granule::Kib8);
    let mut fw = Plugin::default();
    assert!(run(c.start(&mut fw, &H)).unwrap().notifications());
    (c, fw)
}
#[test]
fn allocate_and_resize() {
    let (mut c, mut fw) = setup();
    let key = run(c.allocate(&mut fw, &H, CONFIG)).unwrap();
    assert_eq!(c.size(key), Ok(0));
    assert_eq!(fw.log[1], [0, 0x0042_1907, 0xd001, 1, 0, 0, 0, 0]);
    assert_eq!(c.config(key).unwrap().pbha, 0xa42);
    assert_eq!(c.stop(&H), Err(Error::Invalid(Invalid::Busy)));
    run(c.enable(&mut fw, &H, key)).unwrap();
    assert_eq!(fw.log[2], [0, 0x0019_0100, 0xd004, 0x101, 0, 0, 0, 0]);
    assert_eq!(c.size(key), Ok(0));
    let resize = run(c.check(&mut fw, &H)).unwrap().unwrap();
    assert_eq!(resize.partition, Some(key));
    assert_eq!(resize.bytes, 262_144);
    assert_eq!(c.size(key), Ok(262_144));
    fw.resize(key.id(), 0x003f_ffff);
    run(c.check(&mut fw, &H)).unwrap().unwrap();
    assert_eq!(c.size(key), Ok(0x003f_ffffu64 * 8192));
    assert_eq!(run(c.check(&mut fw, &H)), Ok(None));
    assert_eq!(
        run(c.mutate(
            &mut fw,
            &H,
            key,
            Config {
                pbha: 0x42,
                ..CONFIG
            }
        )),
        Err(Error::Invalid(Invalid::Attribute))
    );
    let cfg = Config {
        virtual_id: 6,
        sizes: u32::MAX,
        ..CONFIG
    };
    run(c.mutate(&mut fw, &H, key, cfg)).unwrap();
    assert_eq!(c.config(key), Ok(cfg));
    run(c.check(&mut fw, &H)).unwrap();
    run(c.disable(&mut fw, &H, key)).unwrap();
    assert_eq!(c.enabled(key), Ok(false));
    assert_eq!(run(c.check(&mut fw, &H)).unwrap().unwrap().bytes, 0);
    run(c.free(&mut fw, &H, key)).unwrap();
    fw.resize(key.id(), 1);
    assert_eq!(run(c.check(&mut fw, &H)).unwrap().unwrap().partition, None);
    let next = run(c.allocate(&mut fw, &H, CONFIG)).unwrap();
    assert_eq!(next.id(), key.id());
    assert_ne!(next, key);
    assert_eq!(
        run(c.free(&mut fw, &H, key)),
        Err(Error::Invalid(Invalid::Handle))
    );
    run(c.free(&mut fw, &H, next)).unwrap();
    c.stop(&H).unwrap();
}
#[test]
fn faults() {
    let (mut c, mut fw) = setup();
    let key = run(c.allocate(&mut fw, &H, CONFIG)).unwrap();
    fw.inject = Some(u32::MAX);
    assert_eq!(
        run(c.enable(&mut fw, &H, key)),
        Err(Error::Device(Fault::Status(-1)))
    );
    assert_eq!(c.enabled(key), Ok(false));
    fw.gone = true;
    assert_eq!(run(c.free(&mut fw, &H, key)), Err(Error::Gone));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(
        run(c.start(&mut fw, &H)),
        Err(Error::Invalid(Invalid::State))
    );
    let mut fw = Plugin::default();
    c.after_reset(&H);
    fw.version = 0x0002_0001;
    assert_eq!(
        run(c.start(&mut fw, &H)),
        Err(Error::Unsupported(Unsupported::Version(fw.version)))
    );
    fw.version = 0x0001_0007;
    assert!(!run(c.start(&mut fw, &H)).unwrap().notifications());
    let second = run(c.allocate(&mut fw, &H, CONFIG)).unwrap();
    assert_ne!(second, key);
    fw.inject = Some(u32::from(second.id()) << 22);
    assert_eq!(
        run(c.allocate(&mut fw, &H, CONFIG)),
        Err(Error::Device(Fault::Duplicate(1)))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn oversized_reply() {
    let (mut c, mut fw) = setup();
    fw.inject = Some(64 << 22);
    assert_eq!(
        run(c.allocate(&mut fw, &H, CONFIG)),
        Err(Error::Device(Fault::Reply(64 << 22)))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn performance() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut fw = Plugin::default();
    let mut mon = sim.run(Monitor::<4>::discover(&mut fw, &sim, 32)).unwrap();
    assert!(mon.idle());
    let event = sim.run(mon.event(&mut fw, &sim, 2)).unwrap();
    assert_eq!(event.name(), b"MISS_CNT");
    assert_eq!(event.flags, 2);
    assert!(sim.run(mon.event(&mut fw, &sim, 0)).is_err());
    let key = sim.run(mon.allocate(&mut fw, &sim, 1)).unwrap();
    assert!(!mon.idle());
    assert!(sim.run(mon.refresh(&mut fw, &sim, false)).unwrap());
    assert!(!sim.run(mon.refresh(&mut fw, &sim, false)).unwrap());
    sim.advance(ms(2));
    assert!(sim.run(mon.refresh(&mut fw, &sim, false)).unwrap());
    assert!(sim.run(mon.refresh(&mut fw, &sim, true)).unwrap());
    assert_eq!(mon.delta(key, [0xffff_fffe, u32::MAX]), Ok(None));
    assert_eq!(mon.delta(key, [4, 0]), Ok(Some(6)));
    sim.run(mon.release(&mut fw, &sim, key)).unwrap();
    let second = sim.run(mon.allocate(&mut fw, &sim, 2)).unwrap();
    assert_eq!(key.slot(), second.slot());
    assert_eq!(mon.delta(key, [4, 0]), Err(Error::Invalid(Invalid::Handle)));
    sim.run(mon.release(&mut fw, &sim, second)).unwrap();
    assert!(mon.idle());
}
#[test]
fn counter_buffer() {
    let mut fw = gs_acpm_model::Firmware::new(Plugin::default());
    fw.add(4, gs_acpm::Kind::Queue, 8, 8, true);
    fw.export(pmon::NAME, &[65533, 4, 0, 0, 0, 0, 0, 0]);
    let s = Sim::new(fw, DMA_BASE);
    let mut ipc = gs_acpm_model::bind(s.mmio(), gs_acpm_model::CONFIG).unwrap();
    ipc.start(&s).unwrap();
    let region = ipc.find(pmon::NAME).unwrap().unwrap();
    let mut ch = ipc.channel::<8, _>(4, &s).unwrap();
    let mut p = s
        .run(Monitor::<4>::discover(&mut ch, &s, region.bytes()))
        .unwrap();
    let key = s.run(p.allocate(&mut ch, &s, 1)).unwrap();
    s.run(p.refresh(&mut ch, &s, true)).unwrap();
    let mut words = [0; 2];
    ipc.read(&s, region, key.offset(), &mut words).unwrap();
    assert_eq!(words, [65533, 4]);
    assert_eq!(p.delta(key, words), Ok(None));
    let mut ch = ipc.channel::<8, _>(4, &s).unwrap();
    s.run(p.release(&mut ch, &s, key)).unwrap();
    ipc.stop(&s).unwrap();
}
#[test]
fn counter_errors() {
    let mut fw = Plugin::default();
    assert!(matches!(
        run(Monitor::<4>::discover(&mut fw, &H, 24)),
        Err(Error::Invalid(Invalid::Buffer))
    ));
    assert!(matches!(
        run(Monitor::<3>::discover(&mut fw, &H, 32)),
        Err(Error::Unsupported(Unsupported::Capacity(4)))
    ));
    let mut p = run(Monitor::<4>::discover(&mut fw, &H, 32)).unwrap();
    fw.inject = Some(64);
    assert_eq!(
        run(p.allocate(&mut fw, &H, 2)),
        Err(Error::Device(Fault::Reply(64)))
    );
    assert!(!p.idle());
    assert_eq!(
        run(p.allocate(&mut fw, &H, 2)),
        Err(Error::Invalid(Invalid::State))
    );
}
proptest! {
    #[test]
    fn resize_payload(value:u32){
        let r=wire::split(value);
        prop_assert_eq!(r.is_ok(),value<1<<28);
        if let Ok((id,units))=r{prop_assert_eq!((u32::from(id)<<22)|units,value);}
    }
}
#[test]
fn futures() {
    gs_acpm_model::with_queue::<8>(|mut b| {
        let (mut driver, mut fw) = setup();
        let key = run(driver.allocate(&mut fw, &H, CONFIG)).unwrap();
        {
            let f = driver.allocate(&mut b, &H, CONFIG);
            hw::testing::assert_send(&f);
            println!("alloc {}", size_of_val(&f));
        }
        {
            let f = driver.enable(&mut b, &H, key);
            hw::testing::assert_send(&f);
            println!("resize {}", size_of_val(&f));
        }
        {
            let f = driver.check(&mut b, &H);
            hw::testing::assert_send(&f);
            println!("poll {}", size_of_val(&f));
        }
        {
            let f = Monitor::<8>::discover(&mut b, &H, 64);
            hw::testing::assert_send(&f);
            println!("counters {}", size_of_val(&f));
        }
    });
}
