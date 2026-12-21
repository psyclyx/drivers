//! A real ETR peer and DWC3 bulk IN ring joined through a simulated MIU.
use coresight_tmc::{Config as Capture, Controller as Sink, Kind};
use coresight_tmc_model::{Model as Tmc, ModelConfig};
use dwc3::{DrMode, EventBuffer, Offload, Properties, RoleChange, Trb, regs::EVENT_BUFFERS_SIZE};
use dwc3_model::Dwc3Model;
use exynos_etr_miu::{Config, Controller, Function, Ports, Request, Resource, wire::TRANSFER};
use exynos_etr_miu_model::Model;
use hw::{BusAddr, DmaBuffer, Segment, time::ms};
use sim::{DMA_BASE, Sim};
use usb::Speed;

#[test]
fn trace_to_bulk_in() {
    let miu = Sim::new(Model::default(), DMA_BASE);
    let trace = Sim::new(
        Tmc::new(ModelConfig::new(Kind::Etr)),
        BusAddr(0x000d_0000_0000),
    );
    let window = trace.alloc(TRANSFER as usize, 64);
    let sink = Segment::new(window.bus_addr(), TRANSFER);
    let mut etr = Sink::peer(trace.mmio(), Capture::ZUMA, sink).unwrap();

    let usb = Sim::new(
        Dwc3Model::new(dwc3_model::ModelConfig::default()),
        BusAddr(0x0004_0000_0000),
    );
    let mut props = Properties::LINUX.dr_mode(DrMode::Peripheral);
    props.reserved_endpoints = 1 << 5;
    let mut child = dwc3::Controller::new(usb.mmio(), dwc3::Config::new(props)).unwrap();
    let mut events = EventBuffer::new(usb.mmio(), usb.alloc(EVENT_BUFFERS_SIZE, 64), 0).unwrap();
    usb.run(child.init(&usb, &mut events)).unwrap();
    assert_eq!(
        usb.run(child.start(&usb, &mut events)).unwrap(),
        RoleChange::Device
    );
    let mut gadget = child
        .gadget(usb.mmio(), usb.alloc(dwc3::gadget::EP0_MEM_BYTES, 64))
        .unwrap();
    usb.run(gadget.connect(&usb, &mut events)).unwrap();
    usb.with_device(|m, cx| m.attach(Speed::Super, cx.now()));
    usb.advance(ms(1));
    for event in events.batch(&usb).unwrap() {
        usb.run(gadget.handle(&usb, event)).unwrap();
    }

    let mut rom = usb.alloc(32, 16);
    let mut data = usb.alloc(TRANSFER as usize, 64);
    let ports = Ports {
        descriptors: rom.bus_addr(),
        data: data.bus_addr(),
    };
    let mut cfg = Config::gs101(
        sink,
        Function {
            interface: 3,
            endpoint: 2,
        },
    );
    cfg.ports = ports;
    let mut c = Controller::new(miu.mmio(), cfg).unwrap();
    let mut payload = vec![0; TRANSFER as usize];
    let mut op = async |r: Request| {
        assert!(miu.with_device(|m, _| m.apply(r)));
        match (r.target, r.enable) {
            (Resource::Trace(seg), true) => {
                assert_eq!(seg, sink);
                trace.run(etr.start(&trace)).unwrap();
            }
            (Resource::Trace(_), false) => trace.run(etr.stop(&trace)).unwrap(),
            (Resource::Endpoint(link), true) => {
                let image = miu.with_device(|m, _| {
                    assert_eq!(m.data(), ports.data);
                    m.rom()
                });
                for (i, word) in image.into_iter().enumerate() {
                    rom.write_u32_le(i * 4, word);
                }
                // These independent simulators have separate address spaces.
                // Mirror the MIU ports where the USB master sees them.
                let mut record = [0; 16];
                rom.read_bytes(0, &mut record);
                let normal = Trb::from_bytes(&record);
                assert!(normal.hwo());
                assert_eq!(normal.length(), TRANSFER);
                assert_eq!(normal.addr(), ports.data.0);
                rom.read_bytes(16, &mut record);
                assert_eq!(Trb::from_bytes(&record), Trb::link(ports.descriptors.0));
                window.read_bytes(0, &mut payload);
                data.write_bytes(0, &payload);
                let ep = Offload {
                    number: link.physical,
                    max_packet: link.max_packet,
                    max_burst: 1,
                    streams: false,
                    interrupt: 0,
                };
                usb.run(gadget.enable_offload(&usb, ep)).unwrap();
                usb.run(gadget.start_offload(&usb, ep.number, link.descriptors.0, false))
                    .unwrap();
            }
            (Resource::Endpoint(link), false) => usb
                .run(gadget.disable_offload(&usb, link.physical))
                .unwrap(),
            (Resource::Access, _) => {}
        }
        true
    };
    miu.run(c.bind(&miu, &mut op)).unwrap();
    let words = [0x0001_0203, 0x8081_8283, 0xa5a5_a5a5, 0xffff_ffff];
    trace.with_device(|d, cx| assert_eq!(d.offer(cx, &words), words.len()));
    miu.run(c.set_alt(&miu, &mut op, 3, 1, Speed::Super))
        .unwrap();
    usb.with_device(|m, _| {
        assert!(m.started(5));
        assert!(m.pending_bulk_in(5).is_none());
        m.bulk_in(5);
    });
    usb.advance(ms(1));
    usb.with_device(|m, _| {
        let bytes = m.pending_bulk_in(5).unwrap();
        assert_eq!(bytes.len(), TRANSFER as usize);
        for (i, word) in words.into_iter().enumerate() {
            assert_eq!(&bytes[4 * i..4 * i + 4], &word.to_le_bytes());
        }
        assert!(bytes[16..].iter().all(|&b| b == 0));
    });
    miu.run(c.stop(&miu, &mut op)).unwrap();
    assert!(!gadget.is_enabled(5));
    miu.with_device(|m, _| assert!(m.valid() && m.released()));
    usb.with_device(Dwc3Model::detach);
    for event in events.batch(&usb).unwrap() {
        usb.run(gadget.handle(&usb, event)).unwrap();
    }
    usb.run(gadget.disconnect(&usb, &mut events, &mut |_| {}))
        .unwrap();
    events.cleanup().unwrap();
    child.exit(&usb);
    usb.with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
}
