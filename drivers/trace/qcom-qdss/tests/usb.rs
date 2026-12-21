//! QDSS software USB delivery through a live, noncontiguous ETR and a
//! normal DWC3 gadget endpoint. No BAM path or reserved endpoint.
use coresight_tmc::{Config as Capture, Controller as Sink, Storage, wire::PAGE};
use coresight_tmc_model::{Model as Tmc, ModelConfig};
use dwc3::{
    DrMode, Endpoint, EventBuffer, Handled, Properties, Request, RoleChange, Status,
    regs::EVENT_BUFFERS_SIZE, wire::trb::RING_BYTES,
};
use dwc3_model::{Dwc3Model, HostResult};
use hw::{BusAddr, DmaBuffer, Segment, time::ms};
use qcom_qdss::{
    Controller,
    function::Function,
    stream::{Config, Wake},
};
use qcom_qdss_model::{Model as Csr, ModelConfig as Layout};
use sim::{DMA_BASE, Sim};
use usb::Speed;

const PERIOD: usize = Config::LINUX.period as usize;

#[test]
fn trace_to_bulk_in() {
    let trace = Sim::new(Tmc::new(ModelConfig::etr600()), BusAddr(0x000c_0000_0000));
    let csr = Sim::new(Csr::default(), DMA_BASE);
    let mut pages = (0..(2 * PERIOD / PAGE))
        .map(|_| trace.alloc(PAGE, PAGE as u64))
        .collect::<Vec<_>>();
    pages.reverse();
    let storage = Storage::Scatter {
        table: trace.alloc(PAGE, PAGE as u64),
        pages: &mut pages,
    };
    let mut etr = Sink::external(trace.mmio(), Capture::QDSS, storage).unwrap();
    let mut counter = Controller::new(csr.mmio(), Layout::default().features).unwrap();
    trace.run(etr.start(&trace)).unwrap();
    counter.start(&csr).unwrap();
    // The stream starts partway through a page and wraps partway
    // through the last request.
    trace.with_device(|m, cx| m.offer(cx, &[0x9999_9999; 12]));
    let initial = etr.position().unwrap();
    assert_eq!(initial.offset, 48);

    let usb = Sim::new(
        Dwc3Model::new(dwc3_model::ModelConfig::default()),
        BusAddr(0x0004_0000_0000),
    );
    let props = Properties::LINUX.dr_mode(DrMode::Peripheral);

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
    let function = Function {
        interface: 2,
        string: 0,
        endpoint: 1,
        control: None,
    };
    let mut ep = Endpoint::<_, 4>::new(
        usb.alloc(RING_BYTES, 64),
        function.data(Speed::Super).unwrap(),
        0,
    )
    .unwrap();
    usb.run(gadget.enable(&usb, &mut ep)).unwrap();
    let mut buf = usb.alloc(PERIOD, 64);
    counter.connect(&csr, initial, Config::LINUX).unwrap();

    let mut scratch = vec![0; PERIOD];
    let mut sent = 0u32;
    for (seq, n) in [(1, PAGE + 16), (2, PERIOD - PAGE - 16), (3, PERIOD)] {
        let data = (sent..sent + (n as u32) / 4).collect::<Vec<_>>();
        sent += data.len() as u32;
        assert_eq!(trace.with_device(|m, cx| m.offer(cx, &data)), data.len());
        let edges = csr.with_device(|m, _| m.produce(n as u64));
        let reader = counter.reader().unwrap();
        assert_eq!(reader.on_irq(edges as u32), 0);
        let wake = if seq == 1 {
            assert!(reader.packet(Wake::Ready, PERIOD).unwrap().is_none());
            Wake::Timeout(etr.position().unwrap())
        } else {
            Wake::Ready
        };
        let packet = reader.packet(wake, PERIOD).unwrap().unwrap();
        assert_eq!(packet.bytes(), n);
        etr.read_live(&trace, packet.start(), &mut scratch[..n])
            .unwrap();
        buf.write_bytes(0, &scratch[..n]);
        buf.sync_for_device(0, n);
        let segments = [Segment::new(buf.bus_addr(), n as u32)];
        ep.queue(&usb, &Request::new(&segments, seq)).unwrap();
        packet.commit();
        gadget.kick(&usb, &mut ep).unwrap();
        assert!(reader.packet(Wake::Ready, PERIOD).unwrap().is_none());

        if seq == 3 {
            // Withhold USB until the ETR has overwritten even this
            // request's last page. Only the staged copy can survive.
            assert_eq!(etr.position().unwrap(), initial);
            let lap = vec![u32::MAX; 2 * PERIOD / 4];
            assert_eq!(trace.with_device(|m, cx| m.offer(cx, &lap)), lap.len());
            let edges = csr.with_device(|m, _| m.produce((2 * PERIOD) as u64));
            assert_eq!(reader.on_irq(edges as u32), PERIOD as u64);
        }
        usb.with_device(|m, _| m.bulk_in(3));
        let mut done = vec![];
        let mut incoming = vec![];
        for _ in 0..8 {
            usb.tick();
            for event in events.batch(&usb).unwrap() {
                if let Handled::Endpoint(e) = usb.run(gadget.handle(&usb, event)).unwrap() {
                    ep.on_event(&e, &mut |c| done.push(c));
                }
            }
            if let Some(r) = usb.with_device(|m, _| m.take_result()) {
                incoming.push(r);
            }
            if !done.is_empty() && !incoming.is_empty() {
                break;
            }
            usb.advance(ms(1));
        }
        assert_eq!(done.len(), 1);
        assert_eq!(
            (done[0].cookie, done[0].actual, done[0].status),
            (seq, n as u32, Status::Ok)
        );
        assert_eq!(
            incoming,
            [HostResult::BulkIn {
                ep: 3,
                data: data.into_iter().flat_map(u32::to_le_bytes).collect()
            }]
        );
        buf.sync_for_cpu(0, n);
    }
    counter.disconnect(&csr).unwrap();
    counter.stop(&csr).unwrap();
    trace.run(etr.stop(&trace)).unwrap();
    usb.run(gadget.disable(&usb, &mut ep, &mut |_| panic!("unexpected request")))
        .unwrap();
    usb.run(gadget.disconnect(&usb, &mut events, &mut |_| {}))
        .unwrap();
    child.exit(&usb);
    let records = trace.records();
    assert_eq!(
        probe::audit::fences(&records, &coresight_tmc::regs::MAP).count(),
        0
    );
    assert_eq!(
        probe::audit::sync(&records, &coresight_tmc::regs::MAP).count(),
        0
    );
}
