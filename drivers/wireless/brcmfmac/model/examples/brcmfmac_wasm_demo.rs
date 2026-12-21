//! Boot, join a synthetic BSS and transmit an Ethernet frame under WASI.
use brcmfmac::{
    Arena, Buffer, Completion, Config, Control, Controller, Depths, Device, Download, Flow,
    FlowKey, FlowState, Image, Poll, Ring, Slot, Wake,
    wire::wl::{
        event::{Event, Link, Mask},
        scan::{Dwell, Join, Target},
    },
};
use brcmfmac_model::{AccessPoint, BrcmfmacModel, Function, ModelConfig, Station, TCM};
use hw::{DmaBuffer, PciKey, Segment, Window};
use sim::{DMA_BASE, Sim};

fn main() {
    let cfg = ModelConfig {
        flags2: 0x0060_0000,
        tags: 10,
        ..ModelConfig::default()
    };
    let tags = brcmfmac::TxTags::CHECKSUM | brcmfmac::TxTags::ART;
    let mut model = BrcmfmacModel::new(cfg);
    model.station = Some(Station::new(
        [2, 0, 0, 0, 0, 1],
        vec![AccessPoint {
            ssid: b"lab".to_vec(),
            peer: [2, 0, 0, 0, 0, 2],
            channel: 0xd024,
            rssi: -61,
            extra: vec![],
        }],
    ));
    let sim = Sim::new(model, DMA_BASE);
    let function = Function(sim.clone());
    let config = Config::for_pci(PciKey::new(cfg.id), cfg.tcm_bytes).unwrap();
    let mut ctrl = Controller::new(
        Window::new(sim.mmio(), 0),
        Window::new(sim.mmio(), TCM),
        config,
    )
    .unwrap();
    let chip = sim.run(ctrl.prepare(&sim, &function)).unwrap();
    // Test data only. Supply authorized firmware and fresh random bytes on hardware.
    let image = Download {
        image: Image {
            firmware: &[1, 2, 3, 4, 5],
            signature: Some(&[6; 32]),
        },
        nvram: b"test=1\0\0",
        entropy: &[7; 128],
    };
    sim.run(ctrl.boot(&sim, &function, &image)).unwrap();
    sim.with_device(|m, _| m.offer_aggregation(0x0e, 4, 2));
    let offer = ctrl.aggregate_offer().unwrap();
    let depths = Depths {
        control: 8,
        receive: 4,
        responses: 8,
        tx: 4,
        rx: 4,
        flow: 8,
    };
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let arena = Arena::with_tags(&ctrl.shared().unwrap(), depths, flows.len(), tags).unwrap();
    let dma = sim.alloc(arena.bytes(), Arena::ALIGN);
    let mut radio = Device::new(ctrl, dma, &mut flows, &mut slots);
    radio
        .start_aggregated(&sim, depths, Wake::InBand, tags, offer.modes())
        .unwrap();
    let events = [sim.alloc(512, 128), sim.alloc(512, 128)];
    for (i, b) in events.iter().enumerate() {
        b.sync_for_device(0, b.len());
        radio
            .post(
                &sim,
                Buffer::Event,
                Segment::new(b.bus_addr(), 512),
                i as u64,
            )
            .unwrap();
    }
    let mut control = Control::new(sim.alloc(512, 128), sim.alloc(512, 128));
    let address = {
        let mut session = control.session(&mut radio, &sim, 0, |c| println!("event {c:?}"));
        let address = sim.run(session.address()).unwrap();
        let versions = sim.run(session.versions()).unwrap();
        sim.run(session.events(Mask::station(), true)).unwrap();
        sim.run(session.up(true)).unwrap();
        sim.run(session.infrastructure()).unwrap();
        sim.run(session.security(&[])).unwrap();
        let join = Join {
            version: versions.join,
            ssid: b"lab",
            target: Target::Any,
            mld: None,
            dwell: Dwell::FIRMWARE,
            channels: &[],
        };
        sim.run(session.join(join, &mut [0; 128])).unwrap();
        address
    };
    let mut link = Link::new(0, 0);
    while let Poll::Item(Completion::Event {
        cookie,
        offset,
        length,
        ..
    }) = radio.poll(&sim, Ring::Control).unwrap()
    {
        let b = &events[cookie as usize];
        let mut bytes = vec![0; usize::from(length)];
        b.sync_for_cpu(usize::from(offset), bytes.len());
        b.read_bytes(usize::from(offset), &mut bytes);
        link.apply(Event::parse(&bytes).unwrap());
    }
    let peer = link.peer().expect("joined");
    let key = FlowKey {
        interface: 0,
        tid: 0,
        source: address,
        destination: peer,
    };
    let id = radio.create(&sim, key).unwrap();
    assert!(matches!(
        radio.poll(&sim, Ring::Control),
        Ok(Poll::Item(Completion::Flow {
            state: FlowState::Open,
            ..
        }))
    ));
    let mut data = sim.alloc(46, 128);
    let mut datagram = [0; 46];
    datagram[0] = 0x45;
    datagram[8] = 64;
    datagram[9] = 17;
    datagram[12..20].copy_from_slice(&[192, 0, 2, 1, 192, 0, 2, 2]);
    datagram[20..24].copy_from_slice(&[0xc0, 0, 0xc0, 1]);
    datagram[28..].fill(0x55);
    raw_ip::repair(&mut datagram, raw_ip::Checksum::Partial).unwrap();
    let checksum = brcmfmac::Checksum::partial(&datagram[..]).unwrap();
    data.write_bytes(0, &datagram);
    data.sync_for_device(0, 46);
    let header = eth::frame::Header {
        dst: peer,
        src: address,
        ethertype: eth::frame::ETH_P_IP,
    };
    radio
        .transmit_checksum(
            &sim,
            id,
            &header,
            0,
            (Segment::new(data.bus_addr(), 46), checksum),
            37,
        )
        .unwrap();
    assert!(matches!(
        radio.poll(&sim, Ring::Transmit),
        Ok(Poll::Item(Completion::Transmit { cookie: 37, .. }))
    ));
    assert_eq!(
        sim.with_device(|m, _| raw_ip::verify(&m.transmitted[0][14..])),
        Ok(raw_ip::Status::Valid)
    );
    let rx = sim.alloc(256, 128);
    rx.sync_for_device(0, 256);
    radio
        .post_pair(
            &sim,
            [
                (Segment::new(rx.bus_addr(), 128), 0),
                (Segment::new(rx.bus_addr().offset(128), 128), 1),
            ],
        )
        .unwrap();
    sim.with_device(|m, cx| {
        let frame = m.transmitted[0].clone();
        assert_eq!(m.receive_many(cx, 0, &[(&frame[..], 8, 0x800); 2]), 2);
    });
    for i in 0..2 {
        let Poll::Item(Completion::Receive {
            cookie,
            length: 60,
            offset: 8,
            flags: 0x800,
            ..
        }) = radio.poll(&sim, Ring::Receive).unwrap()
        else {
            panic!()
        };
        assert_eq!(cookie, i as u64);
        let mut bytes = [0; 60];
        rx.sync_for_cpu(i * 128, 128);
        rx.read_bytes(i * 128 + 8, &mut bytes);
        assert_eq!(raw_ip::verify(&bytes[14..]), Ok(raw_ip::Status::Valid));
    }
    sim.run(radio.stop(&sim, &function)).unwrap();
    let (_ctrl, _dma) = radio.into_buffers();
    let (_input, _output) = control.into_buffers();
    println!(
        "BCM{:x} rev {} joined {:?} and looped one frame into two receive buffers",
        chip.id, chip.revision, peer
    );
}
