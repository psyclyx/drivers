#![allow(dead_code)]
use cpif::{
    Protocol,
    pktproc::{Address, End, Rx, Status},
};
use exynos_pktproc::{Config, Controller, Downlink, Region, Regions, Uplink};
use exynos_pktproc_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimDma};

pub(crate) type World = Sim<Model>;
pub(crate) type Engine = Controller<SimDma<Model>>;
pub(crate) const CHANNEL: u8 = 184;
pub(crate) fn config() -> Config {
    let rx = Regions {
        info: Region::new(0, 128),
        descriptors: Region::new(128, 896),
        buffers: Region::new(1024, 4096),
    };
    let tx = Regions {
        info: Region::new(5120, 128),
        descriptors: Region::new(5248, 1152),
        buffers: Region::new(6400, 8192),
    };
    Config {
        base: 0xa_0100_0000,
        address: Address::Bits36,
        protocol: Protocol::Sit,
        extended: true,
        rx: Some(Downlink {
            slot: 256,
            front: 32,
            exclusive: true,
            ..Downlink::sockets(rx, 2, 192)
        }),
        tx: Some(Uplink {
            regions: tx,
            queues: 2,
            max_packet: 256,
            padding: true,
            ack_only: true,
        }),
    }
}
pub(crate) fn world(cfg: Config, end: End) -> (World, Engine) {
    let mut mc = ModelConfig::for_window(cfg, DMA_BASE).unwrap();
    mc.end = end;
    let s = Sim::new(Model::new(mc), DMA_BASE);
    let buffer = s.alloc(mc.bytes as usize, 16);
    (s, Controller::new(buffer, cfg).unwrap())
}
pub(crate) fn up_with(cfg: Config, end: End) -> (World, Engine) {
    let (s, mut c) = world(cfg, end);
    c.prepare(&s).unwrap();
    s.with_device(exynos_pktproc_model::Model::negotiate)
        .unwrap();
    c.start(&s).unwrap();
    (s, c)
}
pub(crate) fn up() -> (World, Engine) {
    up_with(config(), End::Host(4.try_into().unwrap()))
}
pub(crate) fn descriptor() -> Rx {
    Rx {
        channel: CHANNEL,
        status: Status::DONE | Status::IPCS | Status::TCPC,
        ..Rx::default()
    }
}
pub(crate) fn deliver(s: &World, q: u8, body: &[u8]) {
    s.with_device(|m, cx| m.deliver(cx, q, descriptor(), body))
        .unwrap();
}
pub(crate) fn tcp(flags: u8, payload: &[u8]) -> Vec<u8> {
    let mut b = vec![0; 40];
    b[0] = 0x45;
    b[4..6].copy_from_slice(&u16::MAX.to_be_bytes());
    b[9] = 6;
    b[24..28].copy_from_slice(&(u32::MAX - 2).to_be_bytes());
    b[32] = 0x50;
    b[33] = flags;
    b.extend(payload);
    raw_ip::repair(&mut b, raw_ip::Checksum::Full).unwrap();
    b
}
