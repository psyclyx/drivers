//! Full QTEE bridge, SCM monitor and memory-object invocation.
use hw::BusAddr;
use qcom_scm_model::{
    Injection,
    fixture::{exercise, kind, sweep},
};
use qcom_smcinvoke::{Call, Config, Controller, Event, Method, Service, Slot};
use qcom_smcinvoke_model::{Callback, Firmware, Reference, Step};
use qtee::{Counts, Mapping, Operation, Status};
use qtee_shmbridge::{Config as Profile, Controller as Bridge, Slot as Ticket};
use qtee_shmbridge_model::Model;
use scm::{
    memory::{RW, Region},
    service::{INVOKE, INVOKE_CALLBACK},
};
const SERVICES: &[Service<'_>] = &[Service {
    uid: 42,
    methods: &[Method {
        operation: Operation(7),
        counts: Counts::packed(0x100),
        received: &[],
    }],
}];
const OK: Event = Event::Complete(Status::OK);
#[test]
fn qtee_mapping_through_registered_memory_and_real_scm() {
    let accesses = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let mut firmware = Firmware::default();
            firmware.script.extend([
                Step::Automatic,
                Step::Automatic,
                Step::Callback(Callback::map(0)),
                Step::release(vec![Reference::Input(0), Reference::Callback(0, 0)]),
            ]);
            let mut registry = Model::default();
            s.with_device(|m, _| {
                m.respond_with(move |cx, r| {
                    if matches!(r.command, INVOKE | INVOKE_CALLBACK) {
                        for &[base, size] in r.words()[..r.count()].as_chunks::<2>().0 {
                            assert!(registry.permits(Region { base, size }, RW));
                        }
                        let out = firmware.reply(cx, r);
                        if r.command == INVOKE_CALLBACK {
                            let map = Mapping::read(&firmware.answers[0].values[0][..]).unwrap();
                            assert!(registry.permits(
                                Region {
                                    base: map.base,
                                    size: map.size
                                },
                                RW
                            ));
                            let mut bytes = [0; 4];
                            registry.read(cx, BusAddr(map.base), &mut bytes);
                            assert_eq!(bytes, *b"test");
                        }
                        out
                    } else {
                        registry.reply(r)
                    }
                });
            });
            let mut tickets = [Ticket::EMPTY; 2];
            let mut bridge =
                Bridge::new(s.alloc(12288, 4096), &mut tickets, &mut [], Profile::LINUX)
                    .map_err(kind)?;
            bridge.start(fw, s).await.map_err(kind)?;
            let payload = bridge.allocate(s, 4096).map_err(kind)?;
            let messages = bridge.allocate(s, 8192).map_err(kind)?;
            hw::DmaBuffer::write_bytes(&mut bridge.view(payload).map_err(kind)?, 0, b"test");
            bridge.flush(s, payload).map_err(kind)?;
            {
                let mut slots = [Slot::EMPTY; 2];
                let cfg = Config {
                    services: SERVICES,
                    ..Config::kernel(4)
                };
                let mut c = Controller::new(bridge.view(messages).map_err(kind)?, &mut slots, cfg)
                    .map_err(kind)?;
                assert_eq!(c.start(fw, s).await.map_err(kind)?, OK);
                assert_eq!(c.open(fw, s, 42).await.map_err(kind)?, OK);
                let service = c.object(0).map_err(kind)?.unwrap();
                let region = c
                    .bind_region(Mapping {
                        base: payload.bus_addr().0,
                        size: 4096,
                        permissions: 6,
                    })
                    .map_err(kind)?;
                let args = Call {
                    objects: &[Some(region)],
                    ..Call::default()
                };
                s.with_device(|m, _| {
                    m.inject(Injection::Busy);
                    m.inject(Injection::Interrupt(71));
                });
                assert_eq!(
                    c.invoke(fw, s, service, Operation(7), args)
                        .await
                        .map_err(kind)?,
                    OK
                );
                c.unbind(region).map_err(kind)?;
                assert_eq!(c.release(fw, s, service).await.map_err(kind)?, OK);
                assert_eq!(c.stop(fw, s).await.map_err(kind)?, OK);
            }
            bridge.free(s, payload).map_err(kind)?;
            bridge.free(s, messages).map_err(kind)?;
            bridge.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    println!("{accesses} monitor accesses");
    assert_eq!(accesses, 24);
}
