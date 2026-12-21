//! Trusty resource table, FF-A grants and a complete IPC exchange.
use core::cell::RefCell;
use sim::{DMA_BASE, Sim};
use trusty_smc::{Config as Firmware, Controller as Monitor};
use trusty_smc_model::Model;
use virtio::tipc::{Buffers, Config, Controller, Device};
use virtio_model::tipc::{Backend, Bridge, ModelConfig};
fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let peers = [RefCell::new(Backend::new(ModelConfig::default()))];
    let mut monitor = Monitor::<_, _, 20>::new(
        Bridge::new(&sim, sim.mmio(), &peers),
        sim.alloc(4096, 4096),
        sim.alloc(4096, 4096),
        Firmware::LINUX,
    );
    monitor.start(&sim).unwrap();
    let mut bus = Controller::<_, 1>::new(sim.alloc(4096, 4096), Config::LINUX);
    sim.run(bus.load(&mut monitor, &sim)).unwrap();
    let info = bus.devices().next().unwrap();
    let allocate = || sim.alloc(info.message_bytes(), 4096);
    let rx = Buffers {
        ring: sim.alloc(info.rx().bytes().unwrap(), 4096),
        messages: core::array::from_fn(|_| allocate()),
    };
    let tx = Buffers {
        ring: sim.alloc(info.tx().bytes().unwrap(), 4096),
        messages: core::array::from_fn(|_| allocate()),
    };
    let mut device = Device::<_, 8, 4, 1, 0>::new(info, rx, tx).unwrap();
    device.bind(&mut bus, &mut monitor, &sim).unwrap();
    sim.run(bus.start(&mut monitor, &sim)).unwrap();
    {
        let mut session = device.session(&bus, &mut monitor, &sim).unwrap();
        sim.run(session.wait_online()).unwrap();
        let channel = session.allocate().unwrap();
        let rsp = sim.run(session.connect(channel, b"echo")).unwrap();
        assert!(session.try_send(channel, b"hello", &[]).unwrap());
        let mut dst = [0; 5];
        let msg = session
            .try_recv(channel, &mut dst, &mut [])
            .unwrap()
            .unwrap();
        assert_eq!(&dst, b"hello");
        println!(
            "Trusty IPC endpoint {} echoed {} bytes",
            rsp.remote, msg.bytes
        );
        sim.run(session.close(channel)).unwrap();
    }
    sim.run(bus.stop(&mut monitor, &sim)).unwrap();
    device.release(&mut bus, &mut monitor, &sim).unwrap();
    bus.release(&mut monitor, &sim).unwrap();
    monitor.stop(&sim).unwrap();
    sim.with_device(|m, _| assert!(m.valid && m.grants.is_empty()));
}
