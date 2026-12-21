//! AP-to-CP and CP-to-AP shared ring transfers.
use cpif::{
    Protocol,
    pktproc::{Address, Rx, Status},
};
use exynos_pktproc::{Config, Controller, Downlink, Region, Regions, Uplink};
use exynos_pktproc_model::{Model, ModelConfig};
use ipc::Datagram;
use sim::{DMA_BASE, Sim};
fn main() {
    let regions = |off| Regions {
        info: Region::new(off, 64),
        descriptors: Region::new(off + 64, 192),
        buffers: Region::new(off + 256, 1024),
    };
    let cfg = Config {
        base: 0x2_0040_0000,
        address: Address::Bits36,
        protocol: Protocol::Sit,
        extended: true,
        rx: Some(Downlink::sockets(regions(0), 1, 256)),
        tx: Some(Uplink {
            regions: regions(1280),
            queues: 1,
            max_packet: 256,
            padding: true,
            ack_only: false,
        }),
    };
    let mc = ModelConfig::for_window(cfg, DMA_BASE).unwrap();
    let h = Sim::new(Model::new(mc), DMA_BASE);
    let mut c = Controller::new(h.alloc(mc.bytes as usize, 16), cfg).unwrap();
    c.prepare(&h).unwrap();
    h.with_device(Model::negotiate).unwrap();
    c.start(&h).unwrap();
    let mut packet = [0; 40];
    packet[0] = 0x60;
    packet[6] = 59;
    packet[7] = 64;
    packet[23] = 1;
    packet[39] = 2;
    assert!(c.port(&h, 0).unwrap().try_send_to(185, &packet).unwrap());
    h.with_device(|m, cx| {
        assert_eq!(m.collect(cx, 0), Ok(1));
        let response = m.packets.pop().unwrap();
        let d = Rx {
            channel: response.descriptor.channel(),
            status: Status::DONE,
            ..Rx::default()
        };
        m.deliver(cx, 0, d, &response.data).unwrap();
    });
    c.notified();
    let mut reply = [0; 40];
    assert_eq!(
        c.port(&h, 0).unwrap().try_recv_from(&mut reply),
        Ok(Some((185, 40)))
    );
    assert_eq!(reply, packet);
    c.stop(&h);
    println!("CPIF packet processor carried an IPv6 datagram through both queues");
}
