//! Surprise removal across monitor, heap service and packet transports.
mod common;
use common::{ALLOC, CONFIG, KEY, PEER, PROFILE, QUERY, fixture, free};
use hw::{Kind, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_memshare::{Client, Controller, Error, Outcome, Policy, Profile};
use qcom_memshare_model::{Heap, Model as Monitor, packet};
use qcom_qrtr_model::fixture::{self, kind, sweep};
use qcom_scm::{Config as Params, Controller as Secure, wire::EXT_BYTES};
use qcom_scm_model::{CONDUIT, Conduit, Model};
use qmi::memshare as wire;
use sim::{DMA_BASE, Sim};
fn direct(k: usize) -> (usize, Result<(), Error>) {
    fixture!(r, PROFILE);
    r.socket.vanish_at(k);
    let result = (|| {
        r.start()?;
        for req in [QUERY, ALLOC] {
            r.submit(PEER, req);
            r.service()?;
            r.socket.outgoing.pop_front();
        }
        let block = r.c.client(0).unwrap().lease().unwrap().block();
        r.submit(PEER, free(&[block]));
        r.service()?;
        r.stop()
    })();
    if result.is_err() {
        r.c.disconnect(PEER).unwrap();
        r.stop().unwrap();
    }
    assert_eq!(r.heap.returned.len(), r.heap.allocated.len());
    (r.socket.accesses, result)
}
#[test]
fn datagram_removal() {
    let (n, result) = direct(usize::MAX);
    result.unwrap();
    assert_eq!(n, 6);
    for k in 1..=n {
        assert_eq!(direct(k).1, Err(Error::Gone), "k={k}");
    }
}
fn assignment(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mmio = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(100), async {
            let mut secure = Secure::new(
                Conduit::new(&s, mmio),
                s.alloc(EXT_BYTES, 64),
                Params::probe(2),
            );
            secure.start(&s).map_err(kind)?;
            let mut scratch = s.alloc(192, 64);
            let mut clients = [Client::new(Profile {
                policy: Policy::Boot,
                ..PROFILE
            })];
            let mut c = Controller::new(&mut clients, &mut scratch, CONFIG).unwrap();
            let mut pool = Heap::new(&s);
            c.start(&mut secure, &mut pool, &s).await.map_err(kind)?;
            c.stop(&mut secure, &mut pool, &s).await.map_err(kind)?;
            secure.stop(&s).map_err(kind)?;
            Ok(())
        })
        .expect("SCM hung");
    (s, result)
}
#[test]
fn assignment_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = assignment(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::sync(&trace, CONDUIT).count(), 0);
    assert_eq!(audit::fences(&trace, CONDUIT).count(), 0);
    println!("SCM {} accesses", plan.accesses());
    assert!(plan.accesses() > 4);
    for i in 0..=plan.accesses() {
        let fault = Removal::after(i);
        match assignment(&fault).1 {
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {i}"),
        }
    }
}
#[test]
fn qrtr_server_removal() {
    let total = sweep(&async |s, plan| {
        let svc = qrtr::Service::qmi(wire::SERVICE, wire::VERSION, wire::INSTANCE).unwrap();
        let mut rx = [0; wire::MAX_REQUEST];
        fixture::server(s, plan, svc, async |socket| {
            let profile = Profile {
                key: KEY,
                peer: fixture::PEER,
                maximum: PROFILE.maximum,
                vmid: PROFILE.vmid,
                policy: Policy::Dynamic,
                guard: true,
            };
            let mut rows = [Client::new(profile)];
            let mut scratch = s.alloc(192, 64);
            let mut c = Controller::new(&mut rows, &mut scratch, CONFIG).unwrap();
            let mut monitor = Monitor::new(s);
            let mut heap = Heap::new(s);
            c.start(&mut monitor, &mut heap, s).await.map_err(kind)?;
            for (transaction, request) in [(1, QUERY), (2, ALLOC)] {
                fixture::post(s, &packet(request, transaction));
                c.wait_request(socket, s, &mut rx, CONFIG.reply)
                    .await
                    .map_err(kind)?;
                let response = c
                    .service(&mut monitor, &mut heap, socket, s, &mut rx)
                    .await
                    .map_err(kind)?;
                assert!(response.is_some());
                if !plan.is_gone() {
                    let bytes = fixture::latest(s);
                    let packet = qmi::Message::parse(&bytes).unwrap();
                    assert!(
                        packet
                            .header
                            .matches(qmi::Header::request(transaction, request.id()))
                    );
                    assert!(wire::Response::parse(packet).unwrap().status().is_ok());
                }
            }
            let block = c.client(0).unwrap().lease().unwrap().block();
            fixture::post(s, &packet(free(&[block]), 3));
            c.wait_request(socket, s, &mut rx, CONFIG.reply)
                .await
                .map_err(kind)?;
            let result = c
                .service(&mut monitor, &mut heap, socket, s, &mut rx)
                .await
                .map_err(kind)?;
            assert_eq!(result, Some(Outcome::Released(0)));
            c.stop(&mut monitor, &mut heap, s).await.map_err(kind)
        })
        .await
    });
    println!("QRTR {total} accesses");
    assert!(total > 40);
}

#[test]
fn glink_reboot_cannot_publish_the_previous_heap_reply() {
    let total = sweep(&async |s, plan| {
        let svc = qrtr::Service::qmi(wire::SERVICE, wire::VERSION, wire::INSTANCE).unwrap();
        let profile = Profile {
            peer: fixture::PEER,
            key: KEY,
            maximum: PROFILE.maximum,
            vmid: PROFILE.vmid,
            policy: Policy::Dynamic,
            guard: true,
        };
        let mut rows = [Client::new(profile)];
        let mut scratch = s.alloc(192, 64);
        let mut c = Controller::new(&mut rows, &mut scratch, CONFIG).unwrap();
        let mut monitor = Monitor::new(s);
        let mut pool = Heap::new(s);
        let mut rx = [0; wire::MAX_REQUEST];
        let mut first = None;
        c.start(&mut monitor, &mut pool, s).await.map_err(kind)?;
        fixture::server_restart(s, plan, svc, async |fresh, socket| {
            if fresh {
                assert_eq!(c.try_send(socket), Err(Error::Gone));
                assert!(c.retired());
                assert_eq!(c.pending().unwrap().0, fixture::PEER);
                assert_eq!(
                    c.client(0)
                        .unwrap()
                        .lease()
                        .map(qcom_memshare::Lease::block),
                    first
                );
                assert_eq!(monitor.calls.len(), 1);
                assert_eq!(c.answer(&mut monitor, &mut pool, s).await, Err(Error::Gone));
                assert!(c.before_shutdown(KEY.processor).is_err());
                c.disconnect(fixture::PEER).unwrap();
                c.before_shutdown(KEY.processor).unwrap();
                assert!(!c.retired());
                assert_eq!(c.client(0).unwrap().sequence(), None);
                c.rebind(0, fixture::PEER).unwrap();
            }
            fixture::post(s, &packet(ALLOC, 1));
            c.wait_request(socket, s, &mut rx, CONFIG.reply)
                .await
                .map_err(kind)?;
            let answer = c.answer(&mut monitor, &mut pool, s).await.map_err(kind)?;
            let Outcome::Allocated(0, 7, block) = answer else {
                panic!()
            };
            if fresh {
                assert_eq!(Some(block), first);
                assert_eq!(c.flush(socket, s).await.map_err(kind)?, answer);
                c.after_powerup(&mut monitor, &mut pool, s, KEY.processor)
                    .await
                    .map_err(kind)?;
                assert_eq!(monitor.calls.len(), 1);
                assert_eq!(c.client(0).unwrap().lease().unwrap().block(), block);
                c.stop(&mut monitor, &mut pool, s).await.map_err(kind)?;
                assert_eq!(pool.returned.len(), 1);
            } else {
                first = Some(block);
            }
            Ok(())
        })
        .await
    });
    println!("QRTR boot {total} accesses");
    assert!(total > 70);
}
