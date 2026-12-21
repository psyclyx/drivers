//! Send a two-fragment frame and recycle its completion on WASI.
use hw::{DmaBuffer, Segment, time::ms};
use qcom_gsi::{
    Buffers, Channel, ChannelKind, Config, Controller, EventRing, Part, Queues, RingBuffers, Slot,
};
use qcom_gsi_model::Model;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut slots = [Slot::new(); 8];
    let mut c = Controller::new(s.mmio(), Config::LINUX);
    let mut q = Queues::new(
        s.mmio(),
        EventRing::new(0),
        Buffers {
            events: s.alloc(128, 128),
            update: Some(s.alloc(8, 8)),
            channels: [RingBuffers {
                channel: Channel::new(1, ChannelKind::Transmit, 4),
                ring: s.alloc(128, 128),
                slots: &mut slots,
            }],
        },
    )
    .unwrap();
    s.run_within(ms(500), async {
        c.handoff(&s).await.unwrap();
        c.setup(&s, &mut q).await.unwrap();
        c.start(&s, &mut q).await.unwrap();
        let mut data = s.alloc(64, 64);
        data.write_bytes(0, b"zero copy");
        data.sync_for_device(0, 9);
        let parts = [
            Part::Data(Segment::new(data.bus_addr(), 5)),
            Part::Data(Segment::new(data.bus_addr_at(5), 4)),
        ];
        q.submit(&s, 0, &parts, 42, true).unwrap();
        let ready = c.service().unwrap().ready;
        let done = q.poll(&s).unwrap().unwrap();
        assert_eq!(done.transaction.tag, 42);
        s.with_device(|m, _| assert_eq!(m.tx.front().unwrap().packet, b"zero copy"));
        println!(
            "event mask {ready:#x}, {} transferred bytes",
            done.transaction.bytes
        );
        c.release(&s, &mut q).await.unwrap();
        c.shutdown(&s).unwrap();
    })
    .expect("bounded");
}
