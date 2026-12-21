//! A registered descriptor lease through the real MP/SMCCC transport.
use hw::DmaBuffer;
use qcom_scm_model::fixture::{exercise, kind, sweep};
use qcom_secure_buffer::{Config, Controller, Vm};
use qcom_secure_buffer_model::Firmware;
use qtee_shmbridge::{Config as Profile, Controller as Bridge, Slot};
use qtee_shmbridge_model::Model;
use scm::{
    memory::{READ, Region},
    service::ASSIGN,
};
#[test]
fn production_scm_with_qtee_descriptor_and_removal() {
    let accesses = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let cfg = Config {
                sections: 2,
                ..Config::LINUX
            };
            let host = [cfg.grant(Vm::Host)];
            let target = [cfg.grant(Vm::Lpass), cfg.grant(Vm::Modem)];
            let extents = [0x8000, 0x1000, 0x2000, 0x9000, 0x1_0000]
                .map(|base| Region { base, size: 0x1000 });
            let mut registry = Model::default();
            let mut ownership = Firmware::new(&extents, &host);
            s.with_device(|m, _| {
                m.respond_with(move |cx, r| {
                    if r.command == ASSIGN {
                        for args in r.words()[..6].as_chunks::<2>().0 {
                            let &[base, size] = args;
                            assert!(registry.permits(Region { base, size }, READ));
                        }
                        return ownership.reply(cx, r);
                    }
                    registry.reply(r)
                });
            });
            let mut slots = [Slot::EMPTY; 2];
            let mut bridge = Bridge::new(s.alloc(8192, 4096), &mut slots, &mut [], Profile::LINUX)
                .map_err(kind)?;
            bridge.start(fw, s).await.map_err(kind)?;
            let first = bridge.allocate(s, 1).map_err(kind)?;
            let lease = bridge
                .allocate(
                    s,
                    cfg.scratch_bytes(extents.len(), &host, &target)
                        .map_err(kind)?,
                )
                .map_err(kind)?;
            {
                let scratch = bridge.view(lease).map_err(kind)?;
                assert_ne!(scratch.bus_addr(), first.bus_addr());
                let mut c = Controller::new(scratch, &extents, &host, cfg).map_err(kind)?;
                c.assign(fw, s, &target).await.map_err(kind)?;
                assert!(extents.iter().all(|r| !c.page_accessible(r.base)));
                c.stop(fw, s).await.map_err(kind)?;
                assert!(extents.iter().all(|r| c.page_accessible(r.base)));
            }
            bridge.free(s, lease).map_err(kind)?;
            bridge.free(s, first).map_err(kind)?;
            bridge.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    println!("{accesses} monitor accesses");
    assert_eq!(accesses, 20);
}
