//! Validate DMA ownership and every monitor boundary through real SCM.
use hw::{BusAddr, DmaBuffer};
use qcom_scm_model::{
    Injection,
    fixture::{exercise, kind, sweep},
};
use qtee_shmbridge::{Config, Controller, Entry, Slot};
use qtee_shmbridge_model::Model;
use scm::{
    bridge::Policy,
    memory::{RW, Region},
    service::BRIDGE_CREATE,
};
#[test]
fn scrub_publish_acquire_and_remove() {
    let total = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let pool = s.alloc(4096, 4096);
            let base = pool.bus_addr();
            s.with_bus(|bus| bus.write_u64_le(base, u64::MAX));
            let mut f = Model::default();
            s.with_device(|m, _| {
                m.inject(Injection::Busy);
                m.inject(Injection::Interrupt(99));
                m.respond_with(move |cx, r| {
                    if r.command == BRIDGE_CREATE && (r.words()[0] & !4095) == base.0 {
                        assert_eq!(cx.read_u64_le(base), 0);
                    }
                    f.reply(r)
                });
            });
            let mut slots = [Slot::EMPTY];
            let mut entries = [Entry::EMPTY];
            let mut c =
                Controller::new(pool, &mut slots, &mut entries, Config::LINUX).map_err(kind)?;
            c.start(fw, s).await.map_err(kind)?;
            let ext = Region {
                base: 0x8_0000,
                size: 0x1000,
            };
            let m = c
                .register(fw, s, ext, Policy::HOST.access, RW)
                .await
                .map_err(kind)?;
            assert_eq!(Some(m), c.query(BusAddr(ext.base)));
            let t = c.allocate(s, 16).map_err(kind)?;
            c.view(t).map_err(kind)?.write_u32_le(0, 127);
            c.flush(s, t).map_err(kind)?;
            s.with_bus(|bus| {
                assert_eq!(bus.read_u32_le(base), 127);
                bus.write_u32_le(base.offset(4), 19);
            });
            c.invalidate(s, t).map_err(kind)?;
            assert_eq!(c.view(t).map_err(kind)?.read_u32_le(4), 19);
            c.free(s, t).map_err(kind)?;
            s.with_bus(|bus| assert_eq!(bus.read_u64_le(base), 0));
            c.deregister(fw, s, m).await.map_err(kind)?;
            c.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    println!("{total} monitor accesses");
    assert_eq!(total, 16);
}
