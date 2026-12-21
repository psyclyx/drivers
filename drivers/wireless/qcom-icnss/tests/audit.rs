//! Audit the concrete service transport. The retained firmware scenario
//! crosses QRTR, GLINK, SMEM and IPCC with the real service clients.
mod common;
use common::*;
use hw::{Kind, time::ms};
use ipc::{Datagram, Packet};
use probe::{Faulty, Removal, audit};
use qcom_glink::{Channel, Config as Link, Controller as Gl, Name, Slot as Intent};
use qcom_glink_model::{
    Model as Edge, ModelConfig as EdgeConfig, firmware,
    shared::{ROUTE, TARGET},
};
use qcom_icnss::{Boot, DMS, Permissions, State, WLFW};
use qcom_icnss_model::{MODEM, Model, ModelConfig, WLAN};
use qcom_ipcc::{Config as Protocol, Controller as Ipcc, regs::IPCC};
use qcom_qrtr::{Config, Controller as Router, Endpoint, Slot};
use qcom_qrtr_model::Model as Remote;
use qcom_smem::{Config as SmemConfig, Controller as Smem};
use qmi::wlfw::{self, Mode};
use qrtr::{Frame, Kind as Type};
use sim::{DMA_BASE, Sim};

const LOCAL: u32 = 1;
const PORT: u32 = 0x4000;

/// Remote QRTR endpoint bridging complete routed datagrams.
struct Peer {
    router: Remote,
    service: Model,
}
impl Peer {
    fn new(cfg: ModelConfig) -> Self {
        Self {
            router: Remote::new(LOCAL, WLAN.address.node),
            service: Model::new(cfg),
        }
    }
}
impl Packet for Peer {
    type Error = Kind;
    fn try_send(&mut self, b: &[u8]) -> Result<bool, Kind> {
        if !self.router.try_send(b)? {
            return Ok(false);
        }
        let frame = Frame::parse(b).unwrap();
        if frame.header.kind == Type::Data {
            assert!(
                self.service
                    .try_send_to(frame.header.destination, frame.payload)?
            );
            while let Some((sender, bytes)) = self.service.take() {
                self.router
                    .data(sender, frame.header.source.port, false, &bytes);
            }
        }
        Ok(true)
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.router.try_recv(dst)
    }
}

#[test]
fn cold_firmware_boot_discovery_and_power_cycle() {
    let (s, _, mut p) = world();
    let mut peer = Peer::new(ModelConfig::default());
    let service = peer.router.register(WLFW, WLAN.address.port);
    let dms = peer.router.register(DMS, MODEM.address.port);
    let mut scratch = [0; 1024];
    let mut slots = [Slot::new(&mut scratch)];
    let mut endpoints = [Endpoint::new(PORT, &mut slots)];
    let (mut tx, mut rx) = ([0; 1200], [0; 1200]);
    let mut root =
        Router::<4, 4>::new(&mut endpoints, &mut rx, &mut tx, Config::new(LOCAL)).unwrap();
    s.run(root.start(&s, &mut peer)).unwrap();
    for _ in 0..4 {
        root.pump(&s, &mut peer).unwrap();
    }
    assert_eq!(root.lookup(WLFW), Some(service.address));
    assert_eq!(root.lookup(DMS), Some(dms.address));
    let mut socket = root.socket(&s, &mut peer, 0).unwrap();
    let mut work = Work::new();
    let mut c = work.controller(&config());
    let mut action = async |r, on| p.change(r, on);
    s.run(c.start(&mut socket, &s, service, &mut action))
        .unwrap();
    assert_eq!(
        s.run(c.wait_ready(&mut socket, &s, &mut action)),
        Ok(Boot::Ready)
    );
    s.run(c.provision(&mut socket, &s, dms)).unwrap();
    s.run(c.enable(&mut socket, &s, &mut action, &CONFIG, Mode::Mission))
        .unwrap();
    for i in 0..18 {
        s.run(c.logging(&mut socket, &s, i % 2 == 0)).unwrap();
    }
    s.run(c.stop(&mut socket, &s, &mut action)).unwrap();
    s.run(c.after_reset(&s, &mut action)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(p.held, []);
    assert_eq!(peer.service.mac, ModelConfig::default().mac);
    assert_eq!(peer.service.mode, Mode::Off);
    assert!(
        peer.router
            .received
            .iter()
            .any(|b| Frame::parse(b).unwrap().header.confirm)
    );
}

fn kind<V: hw::error::Vocabulary>(e: hw::Error<V>) -> Kind {
    e.kind()
}

fn run(removal: &Removal) -> (Sim<Edge>, Result<(), Kind>) {
    let mut hw = Edge::new(EdgeConfig {
        echo: false,
        fragment: 256,
        ..EdgeConfig::default()
    });
    let mut service = Model::new(ModelConfig {
        status: wlfw::status::ALREADY_REGISTERED | wlfw::status::FW_READY,
        ..ModelConfig::default()
    });
    hw.peer.respond_with(move |_, b| {
        let msg = Frame::parse(b).unwrap();
        let h = msg.header;
        let mut buf = [0; 256];
        let n = match h.kind {
            Type::Hello => qrtr::Header::new(
                Type::Hello,
                qrtr::Address::control(WLAN.address.node),
                qrtr::Address::control(LOCAL),
            )
            .encode(&mut buf, &qrtr::Command::Hello.bytes())
            .unwrap(),
            Type::Data => {
                assert!(service.try_send_to(h.destination, msg.payload).unwrap());
                let (from, bytes) = service.take().unwrap();
                assert!(service.take().is_none());
                qrtr::Header::new(Type::Data, from, h.source)
                    .encode(&mut buf, &bytes)
                    .unwrap()
            }
            _ => return None,
        };
        Some(buf[..n].to_vec())
    });
    let s = Sim::new(hw, DMA_BASE);
    let m = Faulty::new(s.mmio(), removal);
    let result = s
        .run_within(ms(5_000), async {
            let mut ipcc = Ipcc::new(&m, Protocol::MPROC).unwrap();
            ipcc.start(&s).map_err(kind)?;
            ipcc.enable(ROUTE, true).map_err(kind)?;
            let mut smem = Smem::new(&m, s.alloc(24_576, 4096), SmemConfig::APPS).unwrap();
            s.with_bus(|bus| firmware::partitioned(bus.region_mut(DMA_BASE), &[2], 512));
            smem.start(&s).await.map_err(kind)?;
            let desc = smem.ensure(&s, TARGET, 478, 32).await.map_err(kind)?;
            let tx = smem.ensure(&s, TARGET, 479, 1024).await.map_err(kind)?;
            let rx = smem.ensure(&s, TARGET, 480, 1024).await.map_err(kind)?;
            s.with_device(|edge, _| edge.bind_smem(DMA_BASE, desc, tx, rx));
            let mut storage = [0; 256];
            let mut intents = [Intent::new(&mut storage)];
            let mut channels =
                [Channel::<8>::new(Name::new(qrtr::CHANNEL).unwrap(), &mut intents).unwrap()];
            let mut gl = Gl::new(
                ipcc.doorbell(ROUTE).unwrap(),
                Link {
                    fifo: 1024,
                    fragment: 256,
                    ..Link::LINUX
                },
                &mut channels,
            )
            .map_err(kind)?;
            gl.start_smem(&s, &mut smem, TARGET).await.map_err(kind)?;
            gl.wait_fifo(&s, &mut smem).await.map_err(kind)?;
            let memory = smem.memory().unwrap();
            gl.connect(&s, memory, 0).await.map_err(kind)?;
            let mut port = gl.port(&s, memory, 0).map_err(kind)?;
            let mut scratch = [0; 192];
            let mut queue = [Slot::new(&mut scratch)];
            let mut ep = [Endpoint::new(PORT, &mut queue)];
            let (mut rx, mut tx) = ([0; 256], [0; 256]);
            let mut root =
                Router::<4, 4>::new(&mut ep, &mut rx, &mut tx, Config::new(LOCAL)).unwrap();
            root.start(&s, &mut port).await.map_err(kind)?;
            let mut socket = root.socket(&s, &mut port, 0).map_err(kind)?;
            let mut work = Work::new();
            let mut cfg = config();
            cfg.msa.permissions = Permissions::Fixed;
            let mut c = work.controller(&cfg);
            c.start(&mut socket, &s, WLAN, &mut accept)
                .await
                .map_err(kind)?;
            c.wait_ready(&mut socket, &s, &mut accept)
                .await
                .map_err(kind)?;
            c.provision(&mut socket, &s, MODEM).await.map_err(kind)?;
            c.enable(&mut socket, &s, &mut accept, &CONFIG, Mode::Mission)
                .await
                .map_err(kind)?;
            assert_eq!(c.state(), State::Running);
            c.stop(&mut socket, &s, &mut accept).await.map_err(kind)?;
            c.after_reset(&s, &mut accept).await.map_err(kind)?;
            ipcc.stop(&s).map_err(kind)?;
            Ok(())
        })
        .expect("hung interprocessor service");
    (s, result)
}

#[test]
fn audit_and_surprise_removal() {
    let full = Removal::after(u64::MAX);
    let (s, r) = run(&full);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, IPCC).count(), 0);
    assert_eq!(audit::sync(&trace, IPCC).count(), 0);
    assert!(full.accesses() > 20);
    println!("{} accesses", full.accesses());
    for k in 0..=full.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}

#[test]
fn every_datagram_removal_keeps_msa_pinned_until_reset() {
    fn exercise(index: Option<usize>) -> usize {
        let (s, mut m, mut p) = world_with(ModelConfig {
            remove_at: index,
            ..ModelConfig::default()
        });
        let mut work = Work::new();
        let mut c = work.controller(&config());
        let result = s
            .run_within(ms(1), async {
                bring_up(&mut c, &s, &mut m, &mut p).await?;
                c.suspend(&mut m, &s).await?;
                c.resume(&mut m, &s).await?;
                c.stop(&mut m, &s, &mut async |r, on| p.change(r, on)).await
            })
            .unwrap();
        if index.is_some() {
            assert_eq!(result, Err(qcom_icnss::Error::Gone));
            assert_eq!(c.state(), State::Removed);
        } else {
            result.unwrap();
        }
        if m.shared_ready {
            assert_eq!(c.assignments(), 2);
        }
        s.run(c.after_reset(&s, &mut async |r, on| p.change(r, on)))
            .unwrap();
        assert_eq!(p.held, []);
        m.operations()
    }
    for index in 0..exercise(None) {
        exercise(Some(index));
    }
}
