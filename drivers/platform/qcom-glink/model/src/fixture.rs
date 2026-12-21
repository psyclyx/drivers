//! Exercise a service client over a complete simulated edge, with optional
//! fault injection at any host register access. All identifiers are synthetic.
use crate::{
    Message, Model, ModelConfig, Peer, firmware,
    shared::{ROUTE, TARGET},
};
use hw::{DmaBuffer, Kind, time::ms};
use ipc::Packet;
use probe::{Faulty, Removal, audit};
use qcom_glink::{Channel, Config, Controller as Gl, Name, Slot};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, regs::IPCC};
use qcom_smem::{Config as SmemConfig, Controller as Smem};
use sim::{DMA_BASE, Sim};
/// Single advertised receive intent.
pub const CAPACITY: usize = 2048;
const FIFO: usize = 4096;
/// Test executor using a remote peer without automatic loopback.
pub type Host = Sim<Model>;
/// Convert an integration error into its common classification.
pub fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}
/// Inject one datagram while the host intent is available.
pub fn post(s: &Host, data: &[u8]) {
    assert!(data.len() <= CAPACITY);
    let message = Message::data(Peer::remote_id(1), 1, true, data, 0);
    s.with_device(|peer, cx| peer.post(cx, &message));
}
/// Start the interprocessor interrupt controller, allocate SMEM queues,
/// open one channel, run the client, close the channel, and stop both ends.
/// The closure can use `s.with_device` to install a peer responder.
pub async fn exercise(
    s: &Host,
    plan: &Removal,
    name: &[u8],
    run: impl AsyncFnOnce(&mut dyn Packet<Error = qcom_glink::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let mut once = Some(run);
    boots(s, plan, name, false, async |_, port| {
        (once.take().expect("single invocation"))(port).await
    })
    .await
}
/// Exercise a client twice on one SMEM edge. The first call
/// (fresh = false) can leave work in flight. The second call follows
/// a full remote shutdown and GLINK renegotiation with fresh cursors,
/// credits, responder and intents on the original FIFO memory. Retire
/// upper-layer state and install the new service responder on each boot.
pub async fn restart(
    s: &Host,
    plan: &Removal,
    name: &[u8],
    run: impl AsyncFnMut(bool, &mut dyn Packet<Error = qcom_glink::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    boots(s, plan, name, true, run).await
}
/// Run one fresh edge, or renegotiate a second boot over the original
/// SMEM according to `restart`. Useful to share setup between single-boot
/// and restart scenarios. [exercise] and [restart] fix the boot count.
pub async fn boots(
    s: &Host,
    plan: &Removal,
    name: &[u8],
    restart: bool,
    mut run: impl AsyncFnMut(bool, &mut dyn Packet<Error = qcom_glink::Error>) -> Result<(), Kind>,
) -> Result<(), Kind> {
    let m = Faulty::new(s.mmio(), plan);
    let mut ipcc = Ipcc::new(&m, Protocol::MPROC).unwrap();
    ipcc.start(s).map_err(kind)?;
    ipcc.enable(ROUTE, true).map_err(kind)?;
    let memory = s.alloc(32_768, 4096);
    let base = memory.bus_addr();
    let mut smem = Smem::new(&m, memory, SmemConfig::APPS).unwrap();
    s.with_bus(|bus| firmware::partitioned(bus.region_mut(base), &[2], 512));
    smem.start(s).await.map_err(kind)?;
    let desc = smem.ensure(s, TARGET, 478, 32).await.map_err(kind)?;
    let tx = smem.ensure(s, TARGET, 479, FIFO).await.map_err(kind)?;
    let rx = smem.ensure(s, TARGET, 480, FIFO).await.map_err(kind)?;
    s.with_device(|d, _| d.bind_smem(base, desc, tx, rx));
    let mut storage = [0; CAPACITY];
    let mut slots = [Slot::new(&mut storage)];
    let mut staging = [0; CAPACITY];
    let mut channels = [
        Channel::<8>::new(Name::new(name).map_err(kind)?, &mut slots)
            .map_err(kind)?
            .with_staging(&mut staging),
    ];
    let cfg = Config {
        fifo: FIFO,
        fragment: 256,
        ..Config::LINUX
    };
    let mut gl = Gl::new(ipcc.doorbell(ROUTE).map_err(kind)?, cfg, &mut channels).map_err(kind)?;
    for fresh in [false, true] {
        if fresh {
            // Leave FIFO storage and the host-owned cursor words stale.
            // The remote publishes only its tx-tail and rx-head.
            gl.after_reset(s);
            s.with_device(|peer, cx| {
                peer.peer = Peer::new(peer.config());
                let area = &mut cx.bus().region_mut(base)[desc.offset()..];
                area[..4].fill(0);
                area[12..16].fill(0);
            });
        }
        gl.start_smem(s, &mut smem, TARGET).await.map_err(kind)?;
        gl.wait_fifo(s, &mut smem).await.map_err(kind)?;
        let memory = smem.memory().map_err(kind)?;
        gl.connect(s, memory, 0).await.map_err(kind)?;
        let mut port = gl.port(s, memory, 0).map_err(kind)?;
        assert_eq!(port.generation(), Some(1 + u64::from(fresh)));
        run(fresh, &mut port).await?;
        if restart && !fresh {
            continue;
        }
        gl.close(s, memory, 0).await.map_err(kind)?;
        gl.stop(s).map_err(kind)?;
        break;
    }
    ipcc.stop(s).map_err(kind)
}
/// Run a bounded client scenario once for DMA and fence audits and again
/// for every surprise removal location. Return the healthy access count.
pub fn sweep(run: &impl AsyncFn(&Host, &Removal) -> Result<(), Kind>) -> u64 {
    let session = |plan: &Removal| {
        let s = Sim::new(
            Model::new(ModelConfig {
                echo: false,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let result = s
            .run_within(ms(5000), run(&s, plan))
            .expect("GLINK service hung");
        (s, result)
    };
    let total = Removal::after(u64::MAX);
    let (s, r) = session(&total);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, IPCC).count(), 0);
    assert_eq!(audit::sync(&trace, IPCC).count(), 0);
    assert!(total.accesses() > 0);
    for k in 0..=total.accesses() {
        let removal = Removal::after(k);
        match session(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
    total.accesses()
}
