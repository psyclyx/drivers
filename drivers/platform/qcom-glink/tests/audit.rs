//! Register ordering, DMA ownership and removal at every access.
mod common;
use common::{LEN, ROUTE, TARGET, channel, fast};
use hw::{Mmio, Window, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_glink::{Controller, Error, Rpm, Slot, memory::Memory};
use qcom_glink_model::{Model, RPM_BASE, SPSS_BASE, firmware, shared::SPSS_TARGET};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, regs::IPCC};
use qcom_smem::{Config as MemoryConfig, Controller as Smem};
use sim::{DMA_BASE, Sim};

fn transport<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Error {
    if matches!(e, hw::Error::Gone) {
        Error::Gone
    } else {
        panic!("unexpected transport error {:?}", e.kind())
    }
}
async fn exchange<M: Mmio, T: Memory>(
    c: &mut Controller<'_, M, 8>,
    s: &Sim<Model>,
    m: &mut T,
) -> Result<(), Error> {
    c.connect(s, m, 0).await?;
    let mut port = c.port(s, m, 0)?;
    let bound = fast().timeouts.send;
    ipc::send(&mut port, s, b"echo!", bound)
        .await
        .map_err(transport)?;
    let mut dst = [0; 8];
    let count = ipc::recv(&mut port, s, &mut dst, bound)
        .await
        .map_err(transport)?;
    assert_eq!(&dst[..count], b"echo!");
    c.close(s, m, 0).await?;
    c.stop(s)
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Edge {
    Smem,
    Spss,
    Rpm,
}
fn run(plan: &Removal, edge: Edge) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(500), async {
            let mut ipcc = Ipcc::new(&m, Protocol::MPROC).unwrap();
            ipcc.start(&s).map_err(transport)?;
            ipcc.enable(ROUTE, true).map_err(transport)?;
            let mut payload = [0; 64];
            let mut slots = [Slot::new(&mut payload)];
            let mut channels = [channel(b"echo", &mut slots)];
            let mut c = Controller::new(ipcc.doorbell(ROUTE).unwrap(), fast(), &mut channels)?;
            if edge == Edge::Rpm {
                let len = s.with_device(|d, _| d.bind_rpm(128));
                let mut ram = Rpm::new(Window::new(&m, RPM_BASE), len)?;
                c.start_rpm(&s, &mut ram)?;
                exchange(&mut c, &s, &mut ram).await?;
            } else if edge == Edge::Spss {
                let mut mem = Smem::new(&m, s.alloc(0x1_0000, 4096), MemoryConfig::APPS).unwrap();
                s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2, 8], 512));
                mem.start(&s).await.map_err(transport)?;
                let at = Window::new(&m, SPSS_BASE);
                c.start_spss(&s, &mut mem, SPSS_TARGET, &at).await?;
                exchange(&mut c, &s, mem.memory().unwrap()).await?;
            } else {
                let mut mem = Smem::new(&m, s.alloc(LEN, 4096), MemoryConfig::APPS).unwrap();
                s.with_bus(|b| firmware::partitioned(b.region_mut(DMA_BASE), &[2], 512));
                mem.start(&s).await.map_err(transport)?;
                let desc = mem.ensure(&s, TARGET, 478, 32).await.map_err(transport)?;
                let tx = mem
                    .ensure(&s, TARGET, 479, fast().fifo)
                    .await
                    .map_err(transport)?;
                let rx = mem
                    .ensure(&s, TARGET, 480, fast().fifo)
                    .await
                    .map_err(transport)?;
                s.with_device(|d, _| d.bind_smem(DMA_BASE, desc, tx, rx));
                c.start_smem(&s, &mut mem, TARGET).await?;
                c.wait_fifo(&s, &mut mem).await?;
                exchange(&mut c, &s, mem.memory().unwrap()).await?;
            }
            ipcc.stop(&s).map_err(transport)?;
            Ok(())
        })
        .expect("driver hung");
    (s, result)
}
fn sweep(edge: Edge) {
    let count = Removal::after(u64::MAX);
    let (s, result) = run(&count, edge);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, IPCC).next(), None);
    assert_eq!(audit::sync(&trace, IPCC).next(), None);
    println!("{edge:?} {} accesses", count.accesses());
    for k in 0..=count.accesses() {
        let removal = Removal::after(k);
        let r = run(&removal, edge).1;
        if r.is_ok() {
            assert_eq!(removal.lost_reads(), 0, "k={k}");
        } else {
            assert_eq!(r, Err(Error::Gone), "k={k}");
        }
    }
}
#[test]
fn smem() {
    sweep(Edge::Smem);
}
#[test]
fn rpm() {
    sweep(Edge::Rpm);
}
#[test]
fn spss() {
    sweep(Edge::Spss);
}
