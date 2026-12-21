//! Two-stage link negotiation with the packet processor.
mod common;
use common::*;
use cpif::{
    Command, Flags, Interrupt, Mode, Protocol,
    pktproc::{Address, Rx, Status},
};
use exynos_cpif::{Capabilities, Event, Invalid, Lane};
use exynos_pktproc::{Config, Controller, Downlink, Region, Regions, Uplink};
use exynos_pktproc_model::{Model, ModelConfig};
use hw::time::ms;
use ipc::Datagram;
use sim::{DMA_BASE, Sim};

#[test]
fn mixed_radio_and_packet_traffic() {
    let mut cfg = config();
    cfg.caps = [
        (Capabilities::UPLINK | Capabilities::ADDRESS36 | Capabilities::EXTENDED).0,
        0,
    ];
    let (s, mut link) = world(cfg, ms(0));
    let data = Config {
        protocol: Protocol::Sit,
        extended: true,
        address: Address::Bits36,
        base: 0x7_0050_2000,
        rx: Some(Downlink {
            slot: 256,
            front: 32,
            exclusive: true,
            ..Downlink::sockets(
                Regions {
                    info: Region::new(0, 128),
                    descriptors: Region::new(128, 896),
                    buffers: Region::new(1024, 4096),
                },
                2,
                192,
            )
        }),
        tx: Some(Uplink {
            regions: Regions {
                info: Region::new(5120, 128),
                descriptors: Region::new(5248, 1152),
                buffers: Region::new(6400, 8192),
            },
            queues: 2,
            max_packet: 256,
            padding: true,
            ack_only: true,
        }),
    };
    let mc = ModelConfig::for_window(data, DMA_BASE).unwrap();
    let net = Sim::new(Model::new(mc), DMA_BASE);
    let mut pp = Controller::new(net.alloc(mc.bytes as usize, 16), data).unwrap();
    pp.prepare(&net).unwrap();
    link.prepare(&s, Mode::Boot, 2).unwrap();
    link.start(&s).unwrap();
    command(&s, Command::InitStart);
    assert_eq!(msg(&s, &mut link), Event::Init);
    pp.arm(&net).unwrap();
    link.ack_init(&s).unwrap();
    assert_eq!(
        bell(&s, &mut link).message(),
        Some(Interrupt::Command(Command::InitDone))
    );
    net.with_device(Model::negotiate).unwrap();
    let control = Rx {
        channel: 185,
        status: Status::DONE | Status::IPCS | Status::TCPC,
        ..Rx::default()
    };
    net.with_device(|m, cx| m.deliver(cx, 1, control, b"downlink"))
        .unwrap();
    assert_eq!(net.asserted_vectors(), [1]);
    assert_eq!(msg(&s, &mut link), Event::Phone(cfg.caps));
    pp.start(&net).unwrap();
    link.activate(&s).unwrap();
    link.announce(&s).unwrap();
    assert_eq!(
        bell(&s, &mut link).message(),
        Some(Interrupt::Command(Command::InitEnd))
    );
    s.run(link.wait_online(&s)).unwrap();
    assert_eq!(
        link.send(&s, 185, b"data"),
        Err(Invalid::Channel(185).into())
    );
    assert!(link.send(&s, 245, b"radio").unwrap());
    let mut body = [0; 24];
    {
        let mut packets = pp.port(&net, 1).unwrap();
        assert_eq!(packets.try_recv_from(&mut body), Ok(Some((185, 8))));
        assert_eq!(&body[..8], b"downlink");
        assert!(packets.try_send_to(185, b"uplink").unwrap());
    }
    net.with_device(|m, _| m.ack(1));
    link.notify(pp.notification()).unwrap();
    pp.notified();
    assert!(pp.notification().is_empty());
    assert_eq!(
        bell(&s, &mut link).message(),
        Some(Interrupt::Data(Flags::SEND_RAW | Flags::SEND_FMT))
    );
    assert_eq!(collect(&s, Lane::Formatted, Mode::Ipc), 1);
    assert!(pp.tx_pending(&net).unwrap());
    assert_eq!(net.with_device(|m, cx| m.collect(cx, 1)).unwrap(), 1);
    assert!(!pp.tx_pending(&net).unwrap());
    net.with_device(|m, _| assert_eq!(m.packets[0].data, b"uplink"));
    command(&s, Command::CrashExit);
    assert_eq!(msg(&s, &mut link), Event::Crash(Command::CrashExit));
    pp.stop(&net);
    link.stop(&s);
}
