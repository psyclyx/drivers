//! Physical delegated heaps with independently tagged RPC arguments.
mod common;
use common::{Client, Host, config, identity, run, span};
use fastrpc::Page;
use hw::{BusAddr, DmaBuffer, time::ms};
use qcom_fastrpc::{
    Buffers, Controller, Domain, Input, Invalid, Lease, Mapping, Method, Operation, Output, Pages,
    Record, Region, Session, Slot, Space, Value,
    pdr::{
        AUDIO,
        Service::Audio,
        ServiceState::{Down, Up},
    },
};
use qcom_fastrpc_model::{Fault, Model, ModelConfig, Port};
use sim::Sim;
const BANK: Space = Space::Bank(3);
const BASE: BusAddr = BusAddr(0x7000_0000);
fn page() -> Page {
    Page::new(0x2_0000_4000, 8192).unwrap()
}
fn open() -> Operation<'static> {
    Operation::Static {
        name: AUDIO,
        heap: Some(0),
    }
}
fn mount(mapping: Mapping) -> Operation<'static> {
    Operation::Map {
        region: 0,
        mapping,
        alias: 0,
    }
}
fn fixture(heap: Page, watch: bool, permit: bool, test: impl FnOnce(&Host, &mut Client<'_, '_>)) {
    let s = Sim::new(
        Model::new(ModelConfig {
            space: BANK,
            ..ModelConfig::default()
        }),
        BASE,
    );
    let mut id = identity(BANK);
    id.access.heap = permit;
    let mut session = Session::new(id);
    if watch {
        session = session.watch(Audio);
    }
    let sessions = &mut [session];
    let regions = &mut [Region::remote_heap(0, heap)];
    let records = &mut [Record::EMPTY; 12];
    let slots = &mut [Slot::new(0, s.alloc(4096, 4096), records)];
    let mut c = Controller::new(
        Buffers {
            sessions,
            regions,
            slots,
        },
        config(),
    )
    .unwrap();
    c.start(&s).unwrap();
    if watch {
        c.report(Audio, Up).unwrap();
    }
    test(&s, &mut c);
    assert_eq!(regions[0].physical_heap(), Some(heap));
    for event in s.records() {
        if let probe::Record::Dma(d) = event.record {
            assert!(d.addr() >= BASE.0 && d.end() <= BASE.0 + 4096);
        }
    }
}
fn static_lifecycle(heap: Page) {
    fixture(heap, true, true, |s, c| {
        assert_eq!(c.read(s, 0, 0, &mut [0]), Err(Invalid::Authority.into()));
        assert_eq!(c.write(s, 0, 0, &[7]), Err(Invalid::Authority.into()));
        assert_eq!(run(s, c, 0, open()), Value::Attached(Domain::User));
        s.with_device(|m, _| {
            let request = &m.history[0];
            assert_eq!(request.method(), 8);
            assert_eq!(request.inputs[1], AUDIO);
            assert_eq!(Page::parse(&request.inputs[2]), Ok(heap));
            assert_eq!(BANK.untag(request.message.payload).unwrap(), BASE.0);
        });
        assert_eq!(run(s, c, 0, Operation::Release), Value::Released);
        assert_eq!(c.region(0), Ok((Lease::Persistent, false, false)));
        assert!(c.stop(s).is_err());
        c.report(Audio, Down).unwrap();
        s.with_device(|m, _| m.reset_process((91, false)));
        c.after_service_reset(s, Audio, |_, _| panic!()).unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        assert!(c.read(s, 0, 0, &mut [0]).is_err());
        c.stop(s).unwrap();
    });
}
#[test]
fn tagged_context_and_wide_physical_heap() {
    static_lifecycle(page());
}
#[test]
fn authorized_remote_mapping_excludes_host_operations() {
    fixture(page(), false, true, |s, c| {
        run(s, c, 0, Operation::Attach(Domain::Root));
        for flags in [
            Pages::Shared,
            Pages::Heap,
            Pages::Persistent,
            Pages::Add,
            Pages::Cached,
        ] {
            assert_eq!(
                c.begin(0, 1, mount(Mapping::Compat(flags))),
                Err(Invalid::Authority.into())
            );
        }
        for mapping in [
            Mapping::Legacy(Pages::RemoteHeap),
            Mapping::Compat(Pages::RemoteHeap),
        ] {
            assert!(matches!(run(s, c, 0, mount(mapping)), Value::Mapped(_)));
            s.with_device(|m, _| {
                assert_eq!(
                    Page::parse(&m.history.last().unwrap().inputs[1]),
                    Ok(page())
                );
            });
            assert!(c.read(s, 0, 0, &mut [0]).is_err());
            assert!(c.write(s, 0, 0, &[1]).is_err());
            for method in [
                Method::new(33, 1, &[Input::Shared(span(0, 0, 4))], &[]),
                Method::new(33, 1, &[], &[Output::Shared(span(0, 0, 4))]),
            ] {
                assert_eq!(
                    c.begin(0, 1, Operation::Invoke(method)),
                    Err(Invalid::Authority.into())
                );
            }
            assert_eq!(run(s, c, 0, Operation::Unmap(0)), Value::Unmapped);
            assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        }
        common::close(s, c);
    });
}
#[test]
fn a_dynamic_process_cannot_borrow_the_static_heap() {
    use qcom_fastrpc::{Attributes, Create};
    fixture(page(), false, true, |s, c| {
        let request = Operation::Create(Create {
            name: b"demo\0",
            image: Input::Copy(&[]),
            heap: 0,
            attributes: Attributes::CRC,
            signature: 0,
        });
        assert_eq!(c.begin(0, 1, request), Err(Invalid::Authority.into()));
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        assert_eq!(s.with_device(|m, _| m.accesses), 0);
        c.stop(s).unwrap();
    });
}
#[test]
fn grant_does_not_confer_process_or_mapping_authority() {
    fixture(page(), false, false, |s, c| {
        assert_eq!(c.begin(0, 1, open()), Err(Invalid::Authority.into()));
        run(s, c, 0, Operation::Attach(Domain::Root));
        assert_eq!(
            c.begin(0, 1, mount(Mapping::Compat(Pages::RemoteHeap))),
            Err(Invalid::Authority.into())
        );
        common::close(s, c);
    });
}
#[test]
fn rejection_or_prepublication_cancellation_releases_claim() {
    fixture(page(), true, true, |s, c| {
        let t = c.begin(0, 2, open()).unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, true, false)));
        s.with_device(|m, _| m.config.busy = 1);
        assert!(!c.try_send(&mut Port(s), s, t).unwrap());
        c.cancel(t).unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        s.with_device(|m, _| m.inject(Fault::Reject(-7)));
        let t = c.begin(0, 2, open()).unwrap();
        let done = s
            .run_within(ms(5), c.wait(&mut Port(s), s, t))
            .unwrap()
            .unwrap();
        assert_eq!(done.status, -7);
        c.retire(t).unwrap();
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
        c.stop(s).unwrap();
    });
}
#[test]
fn uncertain_publication_keeps_physical_memory_pinned() {
    fixture(page(), true, true, |s, c| {
        s.with_device(|m, _| m.inject(Fault::Missing));
        let t = c.begin(0, 2, open()).unwrap();
        assert!(
            s.run_within(ms(5), c.wait(&mut Port(s), s, t))
                .unwrap()
                .is_err()
        );
        assert_eq!(c.region(0), Ok((Lease::Free, true, false)));
        assert!(c.stop(s).is_err());
        c.report(Audio, Down).unwrap();
        assert!(c.after_service_reset(s, Audio, |_, _| panic!()).is_err());
        s.with_device(|m, _| m.reset_process((91, false)));
        c.after_reset(s);
        assert_eq!(c.region(0), Ok((Lease::Free, false, false)));
    });
}
#[test]
fn delegated_pages_must_be_disjoint_and_have_no_host_alias() {
    use hw::dma::HostDma;
    let detached = Region::<HostDma<Vec<u8>>>::remote_heap(0, page());
    assert!(detached.into_buffer().is_err());
    for second in [
        Region::remote_heap(0, page()),
        Region::remote_heap(0, Page::new(page().address() + 4096, 4096).unwrap()),
        Region::remote_heap(0, Page::new(0x3_7000_0000, 4096).unwrap()),
        Region::remote_heap(0, Page::new(0x9000, 4096).unwrap()).with_alias(0x4000),
    ] {
        let sessions = &mut [Session::new(identity(BANK))];
        let regions = &mut [Region::remote_heap(0, page()), second];
        let records = &mut [Record::EMPTY; 12];
        let slots = &mut [Slot::new(0, HostDma::new(vec![0; 4096], BASE), records)];
        assert!(
            Controller::new(
                Buffers {
                    sessions,
                    regions,
                    slots
                },
                config()
            )
            .is_err()
        );
    }
}

#[test]
fn delegated_heap_through_scm_and_qtee_removal() {
    use qcom_scm_model::fixture::{exercise, kind, sweep};
    use qcom_secure_buffer::{Config, Controller as Owner, Vm};
    use qcom_secure_buffer_model::Firmware;
    use qtee_shmbridge::{Config as Profile, Controller as Bridge, Slot as Ticket};
    use qtee_shmbridge_model::Model as Registry;
    use scm::{
        memory::{READ, Region as Extent},
        service::ASSIGN,
    };

    let n = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let cfg = Config::LINUX;
            let initial = [cfg.grant(Vm::Host)];
            let target = [cfg.grant(Vm::AdspHeap), cfg.grant(Vm::Lpass)];
            let mut memory = s.alloc(8192, 4096);
            memory.zero(0, memory.len());
            memory.sync_for_device(0, memory.len());
            let extent = Extent {
                base: memory.bus_addr().0,
                size: memory.len() as u64,
            };
            let extents = [extent];
            let mut grants = Firmware::new(&extents, &initial);
            let mut registry = Registry::default();
            s.with_device(|m, _| {
                m.respond_with(move |cx, req| {
                    if req.command == ASSIGN {
                        for &[base, size] in req.words()[..6].as_chunks::<2>().0 {
                            assert!(registry.permits(Extent { base, size }, READ));
                        }
                        grants.reply(cx, req)
                    } else {
                        registry.reply(req)
                    }
                });
            });
            let mut slots = [Ticket::EMPTY; 1];
            let mut bridge = Bridge::new(s.alloc(4096, 4096), &mut slots, &mut [], Profile::LINUX)
                .map_err(kind)?;
            bridge.start(fw, s).await.map_err(kind)?;
            let ticket = bridge
                .allocate(s, cfg.scratch_bytes(1, &initial, &target).map_err(kind)?)
                .map_err(kind)?;
            {
                let scratch = bridge.view(ticket).map_err(kind)?;
                let mut owner = Owner::new(scratch, &extents, &initial, cfg).map_err(kind)?;
                owner.assign(fw, s, &target).await.map_err(kind)?;
                assert!(!owner.page_accessible(extent.base));
                let before = s.records().len();
                static_lifecycle(Page::new(extent.base, extent.size).unwrap());
                assert_eq!(s.records().len(), before);
                owner.stop(fw, s).await.map_err(kind)?;
                assert!(owner.page_accessible(extent.base));
            }
            memory.sync_for_cpu(0, memory.len());
            bridge.free(s, ticket).map_err(kind)?;
            bridge.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    assert_eq!(n, 12);
    println!("monitor accesses {n}");
}
