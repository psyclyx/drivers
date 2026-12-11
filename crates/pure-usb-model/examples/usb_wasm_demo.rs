//! The USB core, its class drivers, the bus model and the simulator
//! compiled to WebAssembly: proof that nothing in the stack assumes an
//! operating system.
//!
//! ```text
//! cargo build -p pure-usb-model --example usb_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/usb_wasm_demo.wasm
//! ```
//!
//! Plugs a high-speed hub with a keyboard and a disk behind it into root
//! port 1, runs the hub event loop (`hub_activate`, `port_event`,
//! `hub_port_connect`, `usb_new_device`, `hub_configure`), reads the disk's
//! INQUIRY and first block over the Bulk-Only transport and types a key.

use core::time::Duration;

use pure_hw::{DmaBuffer, Segment};
use pure_usb::class::hid::{BootInterface, Keyboard};
use pure_usb::class::storage::{BulkOnly, Data};
use pure_usb::config::Configuration;
use pure_usb::enumerate::{self, Connect, Device};
use pure_usb::host::HostController;
use pure_usb::hub::Hub;
use pure_usb::wire::ch9::Speed;
use pure_usb::{Config, Timeouts};
use pure_usb_model::{ModelConfig, ModelHost, VirtualDevice};

type Cfg = Configuration<8, 16>;

fn main() {
    let (sim, mut host) = ModelHost::world(ModelConfig::default());
    let mut hub_dev = VirtualDevice::hub(Speed::High, 4);
    {
        let h = hub_dev.as_hub_mut().unwrap();
        h.ports[0].device = Some(Box::new(VirtualDevice::keyboard(Speed::Full)));
        h.ports[2].device = Some(Box::new(VirtualDevice::storage(Speed::High, 128)));
    }
    host.with(|m, _| m.attach(1, hub_dev));
    let cfg = Config {
        timeouts: Timeouts {
            storage_reset_settle: Duration::from_millis(10),
            ..Timeouts::LINUX
        },
        ..Config::LINUX
    };
    let mut scratch = sim.alloc(4096, 64);

    // The hub event loop, breadth first.
    let mut hubs = vec![Hub::root(&host)];
    let first = sim
        .run(hubs[0].activate(&mut host, &sim, &cfg, &mut scratch))
        .unwrap();
    let mut work = vec![(0usize, first)];
    let mut devices: Vec<(Device, Cfg)> = Vec::new();
    while let Some((idx, changed)) = work.pop() {
        for port in 1..=hubs[idx].ports() {
            let mut hub = hubs[idx];
            let ev = sim
                .run(hub.port_event(
                    &mut host,
                    &sim,
                    &cfg,
                    &mut scratch,
                    port,
                    changed & (1 << port) != 0,
                ))
                .unwrap();
            if !ev.connect_change {
                hubs[idx] = hub;
                continue;
            }
            let r = sim.run(enumerate::port_connect(
                &mut hub,
                &mut host,
                &sim,
                &cfg,
                &mut scratch,
                port,
                ev.status,
                ev.change,
            ));
            hubs[idx] = hub;
            let Ok(Connect::Device(mut dev)) = r else {
                continue;
            };
            let config: Cfg = sim
                .run(enumerate::configure(
                    &mut host,
                    &sim,
                    &cfg,
                    &mut dev,
                    &mut scratch,
                ))
                .unwrap();
            println!(
                "port {port} of hub {idx}: {:04x}:{:04x} {}, address {}, route {:#x}",
                dev.descriptor.vendor_id,
                dev.descriptor.product_id,
                dev.speed.name(),
                dev.address,
                dev.topology.route_string
            );
            if dev.is_hub() {
                let intf = config.interfaces()[0].desc;
                let eps: Vec<_> = config
                    .endpoints_of(intf.interface_number, 0)
                    .map(|e| e.desc)
                    .collect();
                let parent = hubs[idx];
                let mut child = sim
                    .run(Hub::configure(
                        &mut host,
                        &sim,
                        &cfg,
                        &mut scratch,
                        &dev,
                        &parent,
                        intf.interface_number,
                        intf.sub_class,
                        &eps,
                        config.desc.self_powered(),
                    ))
                    .unwrap();
                let ch = sim
                    .run(child.activate(&mut host, &sim, &cfg, &mut scratch))
                    .unwrap();
                hubs.push(child);
                work.push((hubs.len() - 1, ch));
            }
            devices.push((dev, config));
        }
    }

    // Mass storage.
    let (disk, dcfg) = devices
        .iter()
        .find(|(d, _)| d.descriptor.vendor_id == 0x46f4)
        .cloned()
        .unwrap();
    let mut bo = BulkOnly::probe(&dcfg).unwrap();
    let mut iobuf = sim.alloc(BulkOnly::IOBUF_SIZE, 64);
    let data = sim.alloc(512, 64);
    let lun = sim
        .run(bo.get_max_lun(&mut host, &sim, &cfg, &disk, &mut iobuf))
        .unwrap();
    let inq = [0x12u8, 0, 0, 0, 36, 0];
    sim.run(bo.command(
        &mut host,
        &sim,
        &cfg,
        &disk,
        &mut iobuf,
        lun,
        &inq,
        Data::In(Segment::new(data.bus_addr(), 36)),
    ))
    .unwrap();
    let mut id = [0u8; 36];
    data.read_bytes(0, &mut id);
    println!(
        "disk: max lun {lun}, INQUIRY '{}'",
        String::from_utf8_lossy(&id[8..32])
    );
    let read = [0x28u8, 0, 0, 0, 0, 7, 0, 0, 1, 0];
    let s = sim
        .run(bo.command(
            &mut host,
            &sim,
            &cfg,
            &disk,
            &mut iobuf,
            lun,
            &read,
            Data::In(Segment::new(data.bus_addr(), 512)),
        ))
        .unwrap();
    println!(
        "disk: READ(10) LBA 7: {:?}, first byte {:#04x}",
        s.status,
        data.read_u8(0)
    );

    // Keyboard: one report through the interrupt endpoint.
    let (kbd, kcfg) = devices
        .iter()
        .find(|(d, _)| d.descriptor.vendor_id == 0x0627)
        .cloned()
        .unwrap();
    let k = BootInterface::probe(&kcfg, 0).unwrap();
    sim.run(k.start(&mut host, &sim, &cfg, &kbd)).unwrap();
    let rep = sim.alloc(8, 64);
    host.with(|m, _| {
        let hub = m.device_mut(1).unwrap().as_hub_mut().unwrap();
        let h = hub.ports[0].device.as_mut().unwrap().as_hid_mut().unwrap();
        h.reports.push_back(vec![0x02, 0, 0x0b, 0, 0, 0, 0, 0]);
    });
    k.submit(&mut host, &sim, &kbd, Segment::new(rep.bus_addr(), 8), 1)
        .unwrap();
    host.poll(&sim);
    let c = host
        .take_completion(kbd.handle, k.endpoint.address)
        .unwrap();
    let mut bytes = [0u8; 8];
    rep.read_bytes(0, &mut bytes);
    let mut keyboard = Keyboard::new();
    for e in keyboard.report(&bytes[..c.transferred as usize]).as_slice() {
        println!(
            "key: usage {:#04x} -> keycode {} {}",
            e.usage,
            e.keycode,
            if e.pressed { "down" } else { "up" }
        );
    }
    println!(
        "{} devices on {} hubs; virtual time {:?}",
        devices.len(),
        hubs.len(),
        sim.now().since(pure_hw::Instant::ZERO)
    );
}
