//! Urgent bits over the real SMP2P driver, ordering and surprise removal.
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, regs::IPCC};
use qcom_smem::{Config, Controller as Smem, Target};
use qcom_smem_mailbox::{Error, Fault, Mailbox, Result};
use qcom_smem_mailbox_model::{Client, Peer as Modem, firmware};
use qcom_smp2p::{Config as Link, Controller, Edges, Entry, Name};
use qcom_smp2p_model::{Model, Peer, fixture::ROUTE};
use sim::{DMA_BASE, Sim};
fn gone(e: impl core::fmt::Debug, kind: hw::Kind) -> Error {
    assert_eq!(kind, hw::Kind::Gone, "{e:?}");
    Error::Gone
}
fn run(plan: &Removal) -> (Sim<Model>, Result<()>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let map = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(1000), async {
            let mut mem = Smem::new(&map, s.alloc(16384, 4096), Config::APPS).unwrap();
            let modem = s.with_bus(|b| {
                let parts = firmware::partitioned(b.region_mut(DMA_BASE), &[1], 1024);
                let clients = [
                    Client {
                        id: 5,
                        read: 64,
                        write: 64,
                    },
                    Client {
                        id: 0,
                        read: 64,
                        write: 64,
                    },
                ];
                Modem::boot(b, DMA_BASE, parts[1], &clients)
            });
            mem.start(&s).await.map_err(|e| gone(e, e.kind()))?;
            let mut m = Mailbox::attach(&s, &mut mem).await?.unwrap();
            m.open(0)?;
            let mut ipcc = Ipcc::new(&map, Protocol::MPROC).unwrap();
            ipcc.start(&s).map_err(|e| gone(e, e.kind()))?;
            ipcc.enable(ROUTE, true).map_err(|e| gone(e, e.kind()))?;
            let mut link =
                Controller::new(ipcc.doorbell(ROUTE).unwrap(), Link::new(0, 1, 40, 41)).unwrap();
            let name = Name::new(b"smem-mailbox").unwrap();
            let input = link.watch(name, Edges::both(3)).unwrap();
            let entries = [Entry::new(b"smem-mailbox", 0).unwrap()];
            link.start(&s, &mut mem, &entries)
                .await
                .map_err(|e| gone(e, e.kind()))?;
            let item = mem
                .ensure(&s, Target::Remote(1), 40, qcom_smp2p::wire::SIZE)
                .await
                .map_err(|e| gone(e, e.kind()))?;
            let mut peer = Peer::new(item, 1, 0);
            peer.set("smem-mailbox", 0);
            s.with_bus(|b| peer.publish(b));
            link.connect(&s, &mut mem)
                .await
                .map_err(|e| gone(e, e.kind()))?;
            let output = link.items().0.unwrap();
            // Each urgent record flips the bit of the client number.
            for want in [1, 0] {
                m.write(&s, mem.memory().unwrap(), 0, 5, b"channel 6")?
                    .unwrap();
                m.ring(&s, &mut link.port(&mut mem, input, 0).unwrap(), 0)?;
                assert_eq!(s.with_bus(|b| Peer::output(b, output, 0)), want);
                s.with_bus(|b| {
                    assert_eq!(modem.take(b, 1).unwrap().kind, 0);
                    assert_eq!(modem.take(b, 1).unwrap().data, b"channel 6");
                });
            }
            // The inbound line is the place in the map. Both edges count.
            for level in [2, 0] {
                peer.set("smem-mailbox", level);
                s.with_device(|d, cx| {
                    modem.send(cx.bus(), 1, None, 1, b"ok");
                    peer.publish(cx.bus());
                    d.raise(ROUTE);
                });
                let irq = ipcc.irq_handle().unwrap();
                assert_eq!(irq.take_irq().map_err(|e| gone(e, e.kind()))?, Some(ROUTE));
                link.on_irq(&s, mem.memory().unwrap())
                    .map_err(|e| gone(e, e.kind()))?;
                let pins = link.take(input).unwrap().unwrap().pins;
                assert_eq!(m.woken(pins).collect::<Vec<_>>(), [0]);
                // Client 5 is closed, so its line wakes nobody.
                assert_eq!(m.woken(1).count(), 0);
                let mut dst = [0; 8];
                let got = m.read(&s, mem.memory().unwrap(), 0, &mut dst)?.unwrap();
                assert_eq!(&dst[..got.length], b"ok");
            }
            m.close(&s, mem.memory().unwrap(), 0)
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
    assert_eq!(audit::fences(&trace, IPCC).count(), 0);
    assert_eq!(audit::sync(&trace, IPCC).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 10);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
struct Broken;
impl ipc::Signals for Broken {
    type Error = Error;
    fn take<H: hw::Hal + ?Sized>(&mut self, _: &H) -> impl Future<Output = Result<u32>> {
        core::future::ready(Err(Error::Gone))
    }
    fn update<B: hw::Barrier + ?Sized>(&mut self, _: &B, mask: u32, value: u32) -> Result<u32> {
        // The bit stays the same until an update succeeds.
        assert_eq!((mask, value), (1, 1));
        Err(Fault::Record.into())
    }
}
#[test]
fn failed_signal_can_be_repeated() {
    let s = Sim::new(qcom_smem_mailbox_model::Model::default(), DMA_BASE);
    s.run_within(ms(100), async {
        let mut mem = Smem::new(s.mmio(), s.alloc(16384, 4096), Config::APPS).unwrap();
        s.with_bus(|b| {
            let parts = firmware::partitioned(b.region_mut(DMA_BASE), &[1], 1024);
            let client = Client {
                id: 0,
                read: 64,
                write: 64,
            };
            Modem::boot(b, DMA_BASE, parts[1], &[client]);
        });
        mem.start(&s).await.unwrap();
        let mut m = Mailbox::attach(&s, &mut mem).await.unwrap().unwrap();
        m.open(0).unwrap();
        let bad = Error::from(Fault::Record);
        let want = Error::from(Fault::Signal(bad.kind()));
        assert_eq!(m.ring(&s, &mut Broken, 0), Err(want));
        assert_eq!(m.ring(&s, &mut Broken, 0), Err(want));
    })
    .expect("hung");
}
