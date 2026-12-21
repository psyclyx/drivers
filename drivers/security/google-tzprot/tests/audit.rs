//! Register ordering and surprise removal on every access boundary.
use core::cell::RefCell;
use google_tzprot::{Config, Controller, PORT, Request};
use google_tzprot_model::Model as Media;
use hw::Kind;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use trusty_smc::{Config as Secure, Controller as Monitor};
use trusty_smc_model::{CONDUIT, Model};
use virtio::tipc::{Buffers, Config as Transport, Controller as Table, Device};
use virtio_model::tipc::{Backend, Bridge, Injection, ModelConfig};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let peers = [RefCell::new(Backend::new(ModelConfig {
                sizes: [2, 2],
                align: 128,
                ..ModelConfig::default()
            }))];
            let mut transport = Monitor::<_, _, 12>::new(
                Bridge::new(&s, m, &peers),
                s.alloc(4096, 4096),
                s.alloc(4096, 4096),
                Secure::LINUX,
            );
            transport.start(&s).map_err(|e| e.kind())?;
            let mut table = Table::<_, 1>::new(s.alloc(4096, 4096), Transport::LINUX);
            table.load(&mut transport, &s).await.map_err(|e| e.kind())?;
            let info = table.devices().next().unwrap();
            let pages = || Buffers {
                ring: s.alloc(4096, 4096),
                messages: core::array::from_fn(|_| s.alloc(4096, 4096)),
            };
            let mut device =
                Device::<_, 2, 2, 1, 0>::new(info, pages(), pages()).map_err(|e| e.kind())?;
            device
                .bind(&mut table, &mut transport, &s)
                .map_err(|e| e.kind())?;
            table
                .start(&mut transport, &s)
                .await
                .map_err(|e| e.kind())?;
            {
                let mut session = device
                    .session(&table, &mut transport, &s)
                    .map_err(|e| e.kind())?;
                session.wait_online().await.map_err(|e| e.kind())?;
                let ch = session.allocate().map_err(|e| e.kind())?;
                session
                    .connect(ch, PORT.as_bytes())
                    .await
                    .map_err(|e| e.kind())?;
                {
                    let mut model = Media::default();
                    let mut client =
                        Controller::new(session.port(ch), Config::LINUX).map_err(|e| e.kind())?;
                    for request in [
                        Request::Protection {
                            id: 7,
                            enabled: true,
                        },
                        Request::Histogram { dqe: 0, channel: 1 },
                        Request::Protection {
                            id: 7,
                            enabled: false,
                        },
                    ] {
                        let reply = model.respond(request).unwrap();
                        peers[0].borrow_mut().inject(Injection::Reply(reply));
                        let result = client.call(&s, request).await.map_err(|e| e.kind())?;
                        if let Some(bins) = result.bins() {
                            assert_eq!(bins[255], 255);
                        }
                        assert_eq!(
                            peers[0].borrow().frames.last().unwrap().bytes,
                            request.encode()
                        );
                    }
                    assert!(model.protected.is_empty());
                }
                session.close(ch).await.map_err(|e| e.kind())?;
            }
            table.stop(&mut transport, &s).await.map_err(|e| e.kind())?;
            device
                .release(&mut table, &mut transport, &s)
                .map_err(|e| e.kind())?;
            table.release(&mut transport, &s).map_err(|e| e.kind())?;
            transport.stop(&s).map_err(|e| e.kind())?;
            s.with_device(|d, _| assert!(d.valid && d.grants.is_empty()));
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
    assert_eq!(audit::fences(&trace, CONDUIT).count(), 0);
    assert_eq!(audit::sync(&trace, CONDUIT).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
