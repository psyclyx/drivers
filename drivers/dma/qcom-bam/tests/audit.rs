//! Every MMIO removal boundary during local and remote ownership.
mod common;
use common::*;
use dma::bam::{Descriptor, Flags, Pipe};
use hw::{BusAddr, DmaBuffer, Segment, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_bam::{Controller, Error, Owner, Result};
use qcom_bam_model::ModelConfig;

fn exercise(plan: &Removal, owner: Owner) -> Result<()> {
    let mut cfg = config();
    cfg.owner = owner;
    cfg.dma_bits = 36;
    let s = world_with(
        ModelConfig {
            enabled: owner != Owner::Local,
            ..MODEL
        },
        HIGH,
    );
    let mut slots = Slots::<8>::new();
    let mut input = s.alloc(16, 4);
    let output = s.alloc(64, 4);
    let n = s
        .run_within(ms(50), async {
            let mmio = Faulty::new(s.mmio(), plan);
            let mut c = Controller::new(&mmio, slots.buffers(&s), cfg)?;
            c.start(&s).await?;
            let irq = c.irq_handle();
            input.write_bytes(0, &[0x42; 16]);
            input.sync_for_device(0, 16);
            let command = |addr: BusAddr, len| Descriptor::new(Segment::new(addr, len), Flags::INT);
            s.with_device(|m, _| m.target.send(&[0x84; 17]));
            c.submit(&s, Pipe::Producer, &[command(output.bus_addr(), 64)])?;
            c.submit(&s, Pipe::Consumer, &[command(input.bus_addr(), 16)])?;
            c.on_irq(irq.take_irq()?)?;
            c.drain(&s, Pipe::Consumer).await?;
            for pipe in Pipe::BOTH {
                let event = c.poll(&s, pipe)?.unwrap();
                assert_eq!(event.bytes, 16 + pipe.index() as u16);
            }
            output.sync_for_cpu(0, 17);
            assert_eq!(output.read_u8(16), 0x84);
            c.pause(&s).await?;
            c.resume(&s).await?;
            c.stop(&s).await
        })
        .expect("bounded operation");
    let records = s.records();
    assert_eq!(audit::fences(&records, LAYOUT.map()).next(), None);
    assert_eq!(audit::sync(&records, LAYOUT.map()).next(), None);
    n
}
#[test]
fn surprise_removal_and_cache_maintenance() {
    for owner in [Owner::Local, Owner::Remote, Owner::Granted] {
        let clean = Removal::after(u64::MAX);
        exercise(&clean, owner).unwrap();
        println!("{owner:?} {} accesses", clean.accesses());
        assert!(clean.accesses() > 45);
        for k in 0..=clean.accesses() {
            let plan = Removal::after(k);
            match exercise(&plan, owner) {
                Ok(()) => assert_eq!(plan.lost_reads(), 0, "{owner:?} k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "{owner:?} k={k}"),
            }
        }
    }
}
