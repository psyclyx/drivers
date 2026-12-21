//! USB vendor serial interfaces as used by f_dm and f_dm1. Exercise two
//! independent bulk pairs and interface reactivation. Function strings,
//! user endpoints and the serial payload protocol belong to the host.
mod common;
use common::{
    Dispatch, Function, G, S, World, bring_up, control, device_descriptor, pattern, plug, settle,
    world,
};
use dwc3::{
    Status,
    gadget::{Delegated, Handled, Reply, Setup},
};
use dwc3_model::{HostResult, ModelConfig};
use hw::DmaBuffer;
use usb::{
    Configuration,
    config::ParseContext,
    wire::ch9::{EndpointDescriptor, SetupPacket, Speed, descriptor, request},
};

const PAIRS: [u8; 2] = [1, 3];

struct Serial {
    ports: [Function; 2],
    speed: Speed,
}
impl Serial {
    fn new(s: &S, speed: Speed) -> Self {
        let ports = PAIRS.map(|number| {
            let mut port = Function::new(s);
            port.mps = EndpointDescriptor::bulk(speed, number)
                .unwrap()
                .max_packet_size;
            port
        });
        Self { ports, speed }
    }
    fn descriptor(&self) -> Vec<u8> {
        let mut bytes = vec![9, descriptor::CONFIG, 0, 0, 2, 1, 0, 0x80, 25];
        for (index, number) in PAIRS.into_iter().enumerate() {
            bytes.extend([
                9,
                descriptor::INTERFACE,
                index as u8,
                0,
                2,
                0xff,
                0x10,
                1,
                0,
            ]);
            for address in [0x80 | number, number] {
                bytes.extend(
                    EndpointDescriptor::bulk(self.speed, address)
                        .unwrap()
                        .to_bytes(),
                );
                if self.speed >= Speed::Super {
                    bytes.extend([6, descriptor::SS_ENDPOINT_COMPANION, 0, 0, 0, 0]);
                }
            }
        }
        bytes[2] = bytes.len() as u8;
        bytes
    }
    fn set(&mut self, s: &S, g: &mut G, index: usize, enabled: bool) {
        let port = &mut self.ports[index];
        if port.config != 0 {
            port.unconfigure(s, g);
        }
        if enabled {
            port.configure_pair(s, g, PAIRS[index]);
        }
        port.config = u8::from(enabled);
    }
    fn answer(&mut self, s: &S, g: &mut G, setup: Setup) -> Reply {
        let p = setup.packet;
        match setup.kind {
            Delegated::SetConfiguration(value) if value <= 1 => {
                for index in 0..2 {
                    self.set(s, g, index, value == 1);
                }
                Reply::Status
            }
            Delegated::Halt { ep, .. } => {
                let Some(i) = PAIRS.iter().position(|&n| n == ep / 2) else {
                    return Reply::Stall;
                };
                self.ports[i].answer(s, g, setup)
            }
            Delegated::Request if p.request == request::GET_DESCRIPTOR => {
                match (p.value >> 8) as u8 {
                    descriptor::DEVICE => {
                        let mut bytes = device_descriptor(64);
                        bytes[4] = 0;
                        if self.speed >= Speed::Super {
                            bytes[3] = 3;
                            bytes[7] = 9;
                        }
                        self.ports[0].send(&bytes, p.length)
                    }
                    descriptor::CONFIG => {
                        let bytes = self.descriptor();
                        self.ports[0].send(&bytes, p.length)
                    }
                    _ => Reply::Stall,
                }
            }
            Delegated::Request
                if p.request == request::SET_INTERFACE && p.value == 0 && p.index < 2 =>
            {
                self.set(s, g, usize::from(p.index), true);
                Reply::Status
            }
            _ => Reply::Stall,
        }
    }
}
impl Dispatch for Serial {
    fn dispatch(&mut self, sim: &S, g: &mut G, h: Handled) {
        if let Handled::Setup(setup) = h {
            let r = self.answer(sim, g, setup);
            sim.run(g.reply(sim, r)).unwrap();
        } else {
            for port in &mut self.ports {
                port.route(sim, g, h);
            }
        }
    }
}

fn enumerate(w: &mut World, g: &mut G, f: &mut Serial) {
    let get = |kind| SetupPacket::get_descriptor(kind, 0, 0, 255);
    let device = control(w, g, f, get(descriptor::DEVICE), &[]).unwrap();
    assert!(control(w, g, f, SetupPacket::set_address(8), &[]).is_some());
    let raw = control(w, g, f, get(descriptor::CONFIG), &[]).unwrap();
    let bcd = u16::from_le_bytes([device[2], device[3]]);
    let cfg =
        Configuration::<2, 4>::parse(raw.as_slice(), raw.len(), ParseContext::new(f.speed, bcd))
            .unwrap();
    assert_eq!(cfg.interfaces().len(), 2);
    for (i, n) in PAIRS.into_iter().enumerate() {
        let desc = cfg.interface(i as u8, 0).unwrap().desc;
        assert_eq!((desc.class, desc.sub_class, desc.protocol), (0xff, 0x10, 1));
        let mut addresses = Vec::new();
        for ep in cfg.endpoints_of(i as u8, 0) {
            assert_eq!(ep.desc.max_packet_size, f.ports[i].mps);
            assert_eq!(ep.companion.is_some(), f.speed >= Speed::Super);
            addresses.push(ep.desc.address);
        }
        assert_eq!(addresses, [n | 0x80, n]);
    }
    assert!(control(w, g, f, SetupPacket::set_configuration(1), &[]).is_some());
}

#[test]
fn two_bidirectional_ports_with_independent_reactivation() {
    for speed in [Speed::Full, Speed::High, Speed::Super] {
        let mut w = world(ModelConfig::default());
        let mut g = bring_up(&mut w);
        plug(&mut w, &mut g, speed);
        let mut f = Serial::new(&w.sim, speed);
        enumerate(&mut w, &mut g, &mut f);
        let mut pending = None;
        for round in 0..3 {
            for (index, port) in f.ports.iter_mut().enumerate() {
                let tag = 100 * round + 10 * index as u32;
                if pending != Some(index) {
                    port.receive(&w.sim, &mut g, 1024, tag);
                }
                port.transmit(
                    &w.sim,
                    &mut g,
                    &pattern(160 + index, index as u8),
                    tag + 1,
                    false,
                );
            }
            w.sim.with_device(|m, _| {
                for i in [1, 0] {
                    m.bulk_out(2 * PAIRS[i], &pattern(77 + i, 9 + i as u8), false);
                    m.bulk_in(2 * PAIRS[i] + 1);
                }
            });
            let results = settle(&mut w, &mut g, &mut f);
            assert_eq!(results.len(), 4);
            for (index, port) in f.ports.iter_mut().enumerate() {
                let tag = 100 * round + 10 * index as u32;
                let number = PAIRS[index] * 2;
                assert!(results.contains(&HostResult::BulkOut {
                    ep: number,
                    sent: 77 + index
                }));
                assert!(results.contains(&HostResult::BulkIn {
                    ep: number + 1,
                    data: pattern(160 + index, index as u8)
                }));
                assert_eq!(port.done.len(), 2);
                for completion in port.done.drain(..) {
                    assert_eq!(completion.status, Status::Ok);
                    assert!([tag, tag + 1].contains(&completion.cookie));
                }
                port.out_buf.sync_for_cpu(0, 77 + index);
                let mut received = vec![0; 77 + index];
                port.out_buf.read_bytes(0, &mut received);
                assert_eq!(received, pattern(77 + index, 9 + index as u8));
            }
            if round < 2 {
                // Keep the sibling's OUT request live through SET_INTERFACE.
                let sibling = 1 - round;
                pending = Some(sibling as usize);
                f.ports[sibling as usize].receive(
                    &w.sim,
                    &mut g,
                    1024,
                    100 * (round + 1) + 10 * sibling,
                );
                assert!(
                    control(
                        &mut w,
                        &mut g,
                        &mut f,
                        SetupPacket::set_interface(round as u8, 0),
                        &[]
                    )
                    .is_some()
                );
            }
        }
        assert!(
            control(
                &mut w,
                &mut g,
                &mut f,
                SetupPacket::set_configuration(0),
                &[]
            )
            .is_some()
        );
        assert!(f.ports.iter().all(|p| p.inp.is_none() && p.out.is_none()));
        w.sim
            .run(g.disconnect(&w.sim, &mut w.ev, &mut |_| {}))
            .unwrap();
    }
}
