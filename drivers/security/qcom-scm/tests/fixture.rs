//! Service dispatch and wire decoding at the simulated monitor.
use hw::{BusAddr, DmaBuffer};
use qcom_scm_model::{
    Injection, Invocation,
    fixture::{exercise, kind, sweep},
};
use scm::{Arg, Mode, Reply, Request, service};
use scm_model::gic::Classes;
use smccc::{Function, Kind, Width};
use std::sync::{Arc, Mutex};
#[test]
fn reject_noncanonical_descriptors() {
    let mut call = Invocation {
        function: Function::new(Kind::Fast, Width::Smc64, 2, 0x0601).unwrap(),
        info: 1,
        arguments: [0; 10],
    };
    assert_eq!(
        call.request(),
        Some(Request::new(service::INFO_AVAILABLE, [Arg::Value(0)]).with_mode(Mode::Fast))
    );
    call.arguments[1] = 9;
    assert!(call.request().is_none());
    call.arguments[1] = 0;
    for info in [11, 15, 0x40, 0x41, 1 << 24] {
        call.info = info;
        assert!(call.request().is_none());
    }
}
#[test]
fn completed_calls_dispatch_once_with_device_memory() {
    let total = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let mut d = s.alloc(64, 64);
            let addr = d.bus_addr();
            let call = Request::new(
                scm::Command::sip(0xfe, 3),
                [
                    Arg::Value(17),
                    Arg::ReadOnly(addr),
                    Arg::BufferValue(8),
                    Arg::ReadWrite(addr.offset(8)),
                    Arg::Value(11),
                    Arg::ReadOnly(addr),
                    Arg::ReadWrite(addr),
                    Arg::Value(55),
                    Arg::BufferValue(0x100_0000_0000),
                    Arg::ReadWrite(BusAddr(addr.0 + 12)),
                ],
            );
            d.write_u32_le(0, 0x1234);
            d.sync_for_device(0, 64);
            s.with_device(|m, _| {
                m.inject(Injection::Busy);
                m.inject(Injection::Interrupt(42));
                let mut ran = false;
                m.respond_with(move |cx, r| {
                    assert!(!ran);
                    ran = true;
                    assert_eq!(*r, call);
                    assert_eq!(cx.read_u32_le(addr), 0x1234);
                    cx.write_u32_le(addr.offset(8), 0xabcd);
                    Some(Reply([5, 6, 7]))
                });
            });
            assert_eq!(fw.call(s, &call).await.map_err(kind)?, Reply([5, 6, 7]));
            d.sync_for_cpu(0, 64);
            assert_eq!(d.read_u32_le(8), 0xabcd);
            Ok(())
        })
        .await
    });
    assert_eq!(total, 8);
}

#[test]
fn qtee_explicit_busy_rejections_use_the_client_budget() {
    use hw::{Bound, time::ms};
    use qcom_scm::{Config, Controller, wire::EXT_BYTES};
    use qcom_scm_model::{Conduit, Model};
    use scm::qtee::Service;
    let s = sim::Sim::new(Model::default(), sim::DMA_BASE);
    let mut c = Controller::new(
        Conduit::new(&s, s.mmio()),
        s.alloc(EXT_BYTES, 64),
        Config::probe(3),
    );
    c.start(&s).unwrap();
    let busy = Bound::new(ms(25), ms(10));
    let call = service::feature(33);
    s.with_device(|m, _| {
        m.inject(Injection::Busy);
        m.inject(Injection::Response([0xffff_fec5, 0, 0]));
        m.inject(Injection::Response([0, 8, 9]));
    });
    let answer = s
        .run_within(ms(100), Service::Application.call(&mut c, &s, call, busy))
        .unwrap();
    assert_eq!(answer, Ok(Reply([0, 8, 9])));
    assert_eq!(s.now().since(hw::Instant::ZERO), ms(20));
    s.with_device(|m, _| {
        for _ in 0..4 {
            m.inject(Injection::Busy);
        }
    });
    let answer = s
        .run_within(ms(100), Service::Object.call(&mut c, &s, call, busy))
        .unwrap();
    assert!(matches!(
        answer,
        Err(scm::Error::Timeout {
            waiting_for: scm::Wait::Busy,
            ..
        })
    ));
    assert_eq!(s.now().since(hw::Instant::ZERO), ms(45));
    // Three further rejected attempts at 20, 30, and 40 ms.
    s.with_device(|m, _| assert_eq!(m.requests.len(), 7));
}
#[test]
fn gic_classes_of_the_sm8850() {
    // Low word of each `reg`: two CPUs of the first cluster are class 0.
    const CPUS: [u32; 8] = [0, 0x100, 0x200, 0x300, 0x400, 0x500, 0x1_0000, 0x1_0100];
    let total = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let classes = Arc::new(Mutex::new(Classes::new(CPUS)));
            let monitor = Arc::clone(&classes);
            s.with_device(|m, _| m.respond_with(move |_, r| monitor.lock().unwrap().accept(r)));
            for (i, cpu) in CPUS.into_iter().enumerate() {
                let r = service::gic_cpu_class(cpu, u32::from(i >= 2));
                fw.call(s, &r).await.map_err(kind)?;
            }
            let seen: Vec<_> = classes.lock().unwrap().cpus.values().copied().collect();
            assert_eq!(seen, [0, 0, 1, 1, 1, 1, 1, 1]);
            Ok(())
        })
        .await
    });
    println!("{total} accesses");
}
