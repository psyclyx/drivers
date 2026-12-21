//! Register ordering and surprise removal on every access boundary.
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
mod common;
use common::{CFG, region};
use hw::{DmaBuffer, Kind};
use qcom_memdump::{Controller, Error, Request, regs::MAP};
use qcom_memdump_model::{Model, provider};
use qcom_scm_model::fixture::{exercise, kind, sweep};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut c = Controller::new(m, region(&s), CFG).map_err(|e| e.0)?;
            c.prepare(&s)?;
            c.payload(0)?.write_u32_le(8, 0x77);
            let slot = c.slot(0)?;
            let mut op = provider(&s);
            c.start(&s, &mut op).await?;
            s.with_device(|d, cx| {
                assert!(d.valid());
                assert_eq!(d.records().len(), 2);
                assert_eq!(cx.read_u32_le(slot.payload.addr.offset(8)), 0x77);
                assert!(d.capture(cx, 0, b"test"));
            });
            c.stop(&s, &mut op).await?;
            let b = c.into_buffer().ok().unwrap();
            assert_eq!(b.read_u32_le(slot.offset), u32::from_le_bytes(*b"test"));
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, MAP).count(), 0);
    assert_eq!(audit::sync(&trace, MAP).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn bridge_provider() {
    use qtee_shmbridge::{Config, Controller as Bridge, Entry, Slot};
    use scm::{bridge::Policy, memory::RW};
    let total = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let mut firmware = qtee_shmbridge_model::Model::default();
            s.with_device(|d, _| d.respond_with(move |_, r| firmware.reply(r)));
            let mut slots = [Slot::EMPTY];
            let mut entries = [Entry::EMPTY];
            let mut bridge =
                Bridge::new(s.alloc(4096, 4096), &mut slots, &mut entries, Config::LINUX)
                    .map_err(kind)?;
            bridge.start(fw, s).await.map_err(kind)?;
            let dev = Sim::new(Model::default(), hw::BusAddr(0x0004_0100_0000));
            let mut c = Controller::new(dev.mmio(), region(&dev), CFG).map_err(|e| e.0.kind())?;
            let mut ops = async |r: Request| -> Result<(), Kind> {
                if r.share {
                    bridge
                        .register(fw, s, r.region, Policy::HOST.access, RW)
                        .await
                        .map_err(kind)?;
                } else {
                    let m = bridge.query(hw::BusAddr(r.region.base)).unwrap();
                    bridge.deregister(fw, s, m).await.map_err(kind)?;
                }
                dev.with_device(|m, _| m.apply(r))
            };
            c.prepare(&dev).map_err(kind)?;
            c.start(&dev, &mut ops).await.map_err(kind)?;
            dev.with_device(|d, _| assert!(d.valid()));
            c.stop(&dev, &mut ops).await.map_err(kind)?;
            assert!(bridge.query(hw::BusAddr(c.region().base)).is_none());
            bridge.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    println!("{total} monitor accesses");
    assert!(total > 4);
}
