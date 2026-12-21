//! Authentication over a real Trusty resource table and TIPC endpoint.
mod common;
use common::{aux, fast, world};
use core::cell::RefCell;
use dp::hdcp::Version;
use exynos_hdcp::{Controller, PORT, Scratch};
use exynos_hdcp_model::{Model as Service, Sink};
use hw::{Diag, Kind, Sleep, time::ms};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
use trusty_smc::{Config as Secure, Controller as Monitor};
use trusty_smc_model::{CONDUIT, Model};
use virtio::tipc::{Buffers, Config as Transport, Controller as Table, Device};
use virtio_model::tipc::{Backend, Bridge, Injection, ModelConfig};

#[derive(Default)]
struct Script {
    service: Service,
    sent: Vec<Vec<u8>>,
    replies: Vec<Vec<u8>>,
}
impl Packet for Script {
    type Error = Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, Kind> {
        self.sent.push(bytes.to_vec());
        self.replies.push(self.service.respond(bytes)?);
        Ok(true)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, Kind> {
        let reply = self.replies.last().unwrap();
        bytes[..reply.len()].copy_from_slice(reply);
        Ok(Some(reply.len()))
    }
}
async fn session(h: &(impl Sleep + Diag + ?Sized), p: impl Packet) -> Result<(), Kind> {
    let mut a = aux(Sink::modern(Some(3)));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(p, &mut scratch, fast()).map_err(|e| e.kind())?;
    c.connect(h).await.map_err(|e| e.kind())?;
    let link = c
        .authenticate(h, &mut a, true)
        .await
        .map_err(|e| e.kind())?
        .unwrap();
    assert_eq!(link.version, Version::V22);
    c.disconnect(h).await.map_err(|e| e.kind())?;
    Ok(())
}
fn script() -> Script {
    let s = world();
    let mut calls = Script::default();
    s.run(session(&s, &mut calls)).unwrap();
    assert_eq!(calls.sent.len(), 21);
    assert_eq!(calls.service.violations, 0);
    calls
}
fn run(plan: &Removal, calls: &Script) -> (Sim<Model>, Result<(), Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(1000), async {
            let peers = [RefCell::new(Backend::new(ModelConfig {
                sizes: [2, 2],
                align: 128,
                ..ModelConfig::default()
            }))];
            let mut monitor = Monitor::<_, _, 12>::new(
                Bridge::new(&s, m, &peers),
                s.alloc(4096, 4096),
                s.alloc(4096, 4096),
                Secure::LINUX,
            );
            monitor.start(&s).map_err(|e| e.kind())?;
            let mut table = Table::<_, 1>::new(s.alloc(4096, 4096), Transport::LINUX);
            table.load(&mut monitor, &s).await.map_err(|e| e.kind())?;
            let info = table.devices().next().unwrap();
            let buffers = || Buffers {
                ring: s.alloc(4096, 4096),
                messages: core::array::from_fn(|_| s.alloc(4096, 4096)),
            };
            let mut device =
                Device::<_, 2, 2, 1, 0>::new(info, buffers(), buffers()).map_err(|e| e.kind())?;
            device
                .bind(&mut table, &mut monitor, &s)
                .map_err(|e| e.kind())?;
            table.start(&mut monitor, &s).await.map_err(|e| e.kind())?;
            {
                let mut link = device
                    .session(&table, &mut monitor, &s)
                    .map_err(|e| e.kind())?;
                link.wait_online().await.map_err(|e| e.kind())?;
                let ch = link.allocate().map_err(|e| e.kind())?;
                link.connect(ch, PORT.as_bytes())
                    .await
                    .map_err(|e| e.kind())?;
                for reply in &calls.replies {
                    peers[0]
                        .borrow_mut()
                        .inject(Injection::Reply(reply.clone()));
                }
                session(&s, link.port(ch)).await?;
                {
                    let service = peers[0].borrow();
                    assert_eq!(service.frames.len(), calls.sent.len());
                    for (frame, sent) in service.frames.iter().zip(&calls.sent) {
                        assert_eq!(frame.bytes, *sent);
                    }
                }
                link.close(ch).await.map_err(|e| e.kind())?;
            }
            table.stop(&mut monitor, &s).await.map_err(|e| e.kind())?;
            device
                .release(&mut table, &mut monitor, &s)
                .map_err(|e| e.kind())?;
            table.release(&mut monitor, &s).map_err(|e| e.kind())?;
            monitor.stop(&s).map_err(|e| e.kind())?;
            s.with_device(|d, _| assert!(d.valid && d.grants.is_empty()));
            Ok(())
        })
        .expect("bounded");
    (s, result)
}
#[test]
fn service_dma_and_fence_audit() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan, &script());
    result.unwrap();
    let records = s.records();
    assert_eq!(audit::fences(&records, CONDUIT).count(), 0);
    assert_eq!(audit::sync(&records, CONDUIT).count(), 0);
    assert!(plan.accesses() > 2);
}
#[test]
fn surprise_removal_at_every_access() {
    let calls = script();
    let plan = Removal::after(u64::MAX);
    run(&plan, &calls).1.unwrap();
    println!("{} monitor accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let p = Removal::after(k);
        match run(&p, &calls).1 {
            Ok(()) => assert_eq!(p.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
