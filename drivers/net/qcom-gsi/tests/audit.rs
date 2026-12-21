//! DMA and removal oracles at every AP MMIO boundary.
mod common;
use common::{config, ring};
use hw::{DmaBuffer, Segment, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_gsi::{
    Buffers, ChannelKind, Controller, Error, EventRing, Part, Queues, Remote, RemoteOp, Slot,
    regs::GSI,
};
use qcom_gsi_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            enabled: false,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mmio = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(ms(100), async {
            let mut c = Controller::new(&mmio, config());
            c.prepare(&s, 0x8000)?;
            c.enable(&s)?;
            c.handoff(&s).await?;
            c.parameters(Some(false), None)?;
            c.remote(&s, Remote::new(2, 1, RemoteOp::Allocate)).await?;
            let mut rx = [Slot::new(); 8];
            let mut tx = [Slot::new(); 8];
            let mut q = Queues::new(
                &mmio,
                EventRing::new(2),
                Buffers {
                    events: s.alloc(256, 256),
                    update: None,
                    channels: [
                        ring(&s, 3, ChannelKind::Receive, &mut rx),
                        ring(&s, 4, ChannelKind::Transmit, &mut tx),
                    ],
                },
            )?;
            c.setup(&s, &mut q).await?;
            c.start(&s, &mut q).await?;
            let mut output = s.alloc(16, 16);
            output.write_bytes(0, b"frame");
            output.sync_for_device(0, 5);
            let input = s.alloc(16, 16);
            input.sync_for_device(0, 16);
            q.submit(
                &s,
                0,
                &[Part::Data(Segment::new(input.bus_addr(), 16))],
                7,
                true,
            )?;
            q.submit(
                &s,
                1,
                &[Part::Data(Segment::new(output.bus_addr(), 5))],
                8,
                true,
            )?;
            c.service()?;
            s.with_device(|m, cx| {
                if let Some(packet) = m.tx.pop_front() {
                    assert!(m.deliver(cx, 3, 0, &packet.packet, 0));
                }
            });
            c.service()?;
            let count = q.drain(&s, 8, |done| assert!(done.code.success()))?;
            if count == 2 {
                input.sync_for_cpu(0, 5);
                assert_eq!(input.read_u8(0), b'f');
            }
            c.stop(&s, &mut q).await?;
            c.start(&s, &mut q).await?;
            c.release(&s, &mut q).await?;
            c.remote(&s, Remote::new(2, 1, RemoteOp::Halt)).await?;
            c.shutdown(&s)?;
            assert_eq!(count, 2);
            Ok(())
        })
        .expect("bounded GSI shutdown");
    (s, result)
}
#[test]
fn duplex_and_surprise_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GSI).next(), None);
    assert_eq!(audit::sync(&trace, GSI).next(), None);
    println!("duplex removal over {} accesses", plan.accesses());
    assert!(plan.accesses() > 200);
    for k in 0..=plan.accesses() {
        let lost = Removal::after(k);
        match run(&lost).1 {
            Ok(()) => assert_eq!(lost.lost_reads(), 0, "after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "after {k}"),
        }
    }
}
