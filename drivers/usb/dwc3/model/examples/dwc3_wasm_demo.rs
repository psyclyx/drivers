//! The whole stack with no operating system underneath: `halos-dwc3`
//! bringing up the DWC_usb3 model in `halos-sim` as a USB device, the
//! model's host enumerating it (device descriptor, address, configuration),
//! a bulk loopback through the TRB rings, then a role switch to host with
//! the xHCI window handed to the caller; built for `wasm32-wasip1` and run
//! under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-dwc3-model --example dwc3_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/dwc3_wasm_demo.wasm

#![allow(clippy::many_single_char_names)]

use core::time::Duration;

use dwc3::ctrl::{Config, Controller, Role, RoleChange};
use dwc3::ep::{Endpoint, Request};
use dwc3::event::EventBuffer;
use dwc3::gadget::{Delegated, Gadget, Handled, Reply};
use dwc3::quirks::{DrMode, Properties, Quirks};
use dwc3_model::{Dwc3Model, HostResult, ModelConfig};
use hw::{DmaBuffer, Segment};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};
use usb::wire::ch9::{EndpointDescriptor, SetupPacket, Speed, descriptor};

type S = Sim<Dwc3Model>;
type G = Gadget<SimMmio<Dwc3Model>, SimDma<Dwc3Model>>;
type E = EventBuffer<SimMmio<Dwc3Model>, SimDma<Dwc3Model>>;
type Ep = Endpoint<SimDma<Dwc3Model>, 8>;

const DEVICE: [u8; 18] = [
    18, 1, 0x00, 0x02, 0xff, 0, 0, 64, 0x6b, 0x1d, 0x04, 0x01, 0x00, 0x01, 0, 0, 0, 1,
];

struct Fun {
    reply: SimDma<Dwc3Model>,
    eps: Vec<Ep>,
}

fn service(sim: &S, g: &mut G, ev: &mut E, f: &mut Fun) {
    let hs: Vec<Handled> = sim
        .run(async {
            let mut v = Vec::new();
            for e in ev.batch(sim)? {
                v.push(g.handle(sim, e).await?);
            }
            Ok::<_, dwc3::Error>(v)
        })
        .expect("events");
    for h in hs {
        match h {
            Handled::Connected {
                speed,
                ep0_max_packet,
            } => {
                println!("connected at {} (ep0 {ep0_max_packet} bytes)", speed.name());
            }
            Handled::Setup(s) => {
                let p = s.packet;
                let r = match s.kind {
                    Delegated::SetConfiguration(1) => {
                        for addr in [0x81, 0x01] {
                            let d = EndpointDescriptor {
                                address: addr,
                                attributes: 2,
                                max_packet_size: 512,
                                interval: 0,
                            };
                            let mut ep = Endpoint::new(sim.alloc(4096, 64), d, 1).unwrap();
                            sim.run(g.enable(sim, &mut ep)).expect("enable");
                            f.eps.push(ep);
                        }
                        println!("configured: bulk IN 1 and OUT 1 enabled");
                        Reply::Status
                    }
                    _ if (p.value >> 8) as u8 == descriptor::DEVICE => {
                        let n = DEVICE.len().min(usize::from(p.length));
                        f.reply.write_bytes(0, &DEVICE[..n]);
                        f.reply.sync_for_device(0, n);
                        Reply::In {
                            data: Segment::new(f.reply.bus_addr(), n as u32),
                            zero: false,
                        }
                    }
                    _ => Reply::Stall,
                };
                sim.run(g.reply(sim, r)).expect("reply");
            }
            Handled::Endpoint(e) => {
                for ep in &mut f.eps {
                    ep.on_event(&e, &mut |c| {
                        println!(
                            "  ep {} request {} done: {} bytes",
                            e.ep, c.cookie, c.actual
                        );
                    });
                }
            }
            _ => {}
        }
    }
}

fn host_wait(sim: &S, g: &mut G, ev: &mut E, f: &mut Fun) -> HostResult {
    for _ in 0..100 {
        sim.tick();
        service(sim, g, ev, f);
        if let Some(r) = sim.with_device(|m, _| m.take_result()) {
            sim.tick();
            service(sim, g, ev, f);
            return r;
        }
        sim.advance(Duration::from_micros(50));
    }
    panic!("host transfer did not finish");
}

fn main() {
    let props = Properties::LINUX
        .dr_mode(DrMode::Otg)
        .with(Quirks::USB_ROLE_SWITCH);
    let sim = Sim::new(Dwc3Model::new(ModelConfig::default()), DMA_BASE);
    let mut ctrl = Controller::new(sim.mmio(), Config::new(props)).expect("attach");
    let d = ctrl.detected();
    println!(
        "{:?} revision {:#x}, {:?}, {} endpoints, max {}",
        d.version.ip,
        d.version.revision,
        d.hwparams.mode(),
        d.hwparams.num_eps(),
        d.maximum_speed.name()
    );
    let mut ev = EventBuffer::new(sim.mmio(), sim.alloc(4096, 64), d.imod_interval).unwrap();
    sim.run(ctrl.init(&sim, &mut ev)).expect("core init");
    let rc = sim.run(ctrl.start(&sim, &mut ev)).expect("start");
    println!("role: {rc:?}");
    let mut g = ctrl.gadget(sim.mmio(), sim.alloc(2048, 64)).unwrap();
    sim.run(g.connect(&sim, &mut ev)).expect("connect");
    let mut f = Fun {
        reply: sim.alloc(64, 64),
        eps: Vec::new(),
    };
    let now = sim.now();
    sim.with_device(|m, _| m.attach(Speed::High, now));
    sim.advance(Duration::from_millis(1));
    service(&sim, &mut g, &mut ev, &mut f);

    sim.with_device(|m, _| {
        m.control(
            SetupPacket::get_descriptor(descriptor::DEVICE, 0, 0, 18),
            &[],
        );
    });
    if let HostResult::Control(Some(d)) = host_wait(&sim, &mut g, &mut ev, &mut f) {
        println!(
            "host read the device descriptor: {:04x}:{:04x}",
            u16::from_le_bytes([d[8], d[9]]),
            u16::from_le_bytes([d[10], d[11]])
        );
    }
    sim.with_device(|m, _| m.control(SetupPacket::set_address(5), &[]));
    host_wait(&sim, &mut g, &mut ev, &mut f);
    println!("address {}", sim.with_device(|m, _| m.address()));
    sim.with_device(|m, _| m.control(SetupPacket::set_configuration(1), &[]));
    host_wait(&sim, &mut g, &mut ev, &mut f);

    // Bulk OUT into a 512-byte receive, then the same bytes back IN.
    let buf = sim.alloc(512, 64);
    let seg = [Segment::new(buf.bus_addr(), 512)];
    f.eps[1].queue(&sim, &Request::new(&seg, 1)).unwrap();
    g.kick(&sim, &mut f.eps[1]).unwrap();
    sim.with_device(|m, _| m.bulk_out(2, b"hello from the host", false));
    host_wait(&sim, &mut g, &mut ev, &mut f);
    let seg = [Segment::new(buf.bus_addr(), 19)];
    f.eps[0].queue(&sim, &Request::new(&seg, 2)).unwrap();
    g.kick(&sim, &mut f.eps[0]).unwrap();
    sim.with_device(|m, _| m.bulk_in(3));
    if let HostResult::BulkIn { data, .. } = host_wait(&sim, &mut g, &mut ev, &mut f) {
        println!("host read back: {:?}", String::from_utf8_lossy(&data));
    }

    // Role switch: unplug the gadget, become a host, hand over xHCI.
    for mut ep in f.eps.drain(..) {
        sim.run(g.disable(&sim, &mut ep, &mut |_| {})).unwrap();
    }
    sim.run(g.disconnect(&sim, &mut ev, &mut |_| {}))
        .expect("disconnect");
    match sim
        .run(ctrl.set_role(&sim, Role::Host, &mut ev))
        .expect("to host")
    {
        RoleChange::Host(h) => println!(
            "host role: xHCI at {:#x}+{:#x}, {:?}, {} root ports powered off",
            h.base, h.len, h.props, h.ports_powered_off
        ),
        other => println!("unexpected {other:?}"),
    }
    println!("events: {}", sim.events().len());
}
