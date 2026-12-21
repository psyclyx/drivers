//! Translate a DMA read, invalidate its mapping and terminate a fault.
use hw::{DmaBuffer, Mmio};
use iommu::{Access, Invalidate, Prot};
use sim::{DMA_BASE, Sim};
use smmu_v2::{Config, Controller, Domain, Error, Policy, Query, Resume, Stream, Tbu};
use smmu_v2_model::{BYTES, FIRST, LOCK_BASE, Model, TBU_BASE, TCU_BASE};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    s.run(async {
        let mut c = Controller::new(m.window(0), Config::v500(BYTES));
        c.start(&s).await?;
        let mut domain = Domain::<_, 3>::new(s.alloc(4096, 4096), c.domain(1)?).unwrap();
        for _ in 0..2 {
            assert!(domain.give(s.alloc(4096, 4096)).is_ok());
        }
        let mut data = s.alloc(4096, 4096);
        data.write_u8(9, 67);
        data.sync_for_device(9, 1);
        domain
            .map(&s, 0x2000, data.bus_addr().0, 4096, Prot::READ)
            .unwrap();
        let stream = Stream { id: FIRST, mask: 7 };
        c.attach(
            &s,
            stream,
            &domain,
            Policy {
                stall: true,
                actlr: Some(3),
                ..Policy::DEFAULT
            },
        )
        .await?;
        let mut tbu = Tbu::probe(
            m.window(TBU_BASE),
            m.window(LOCK_BASE),
            &m.window(TCU_BASE),
            FIRST,
            1024,
        )?;
        let q = Query {
            sid: FIRST + 1,
            iova: 0x2009,
            access: Access::Read,
            privileged: false,
            instruction: false,
        };
        let address = c.ecats(&s, &mut tbu, q).await?;
        assert_eq!(address, data.bus_addr().0 + 9);
        let mut byte = [0];
        s.with_device(|model, cx| model.dma(cx, q, &mut byte))
            .unwrap();
        assert_eq!(byte, [67]);
        let flush = domain.unmap(0x2000, 4096).unwrap();
        c.invalidate(&s, &flush).await?;
        domain.flushed(flush);
        assert!(s.with_device(|d, cx| d.translate(cx, q)).is_err());
        let event = c.irq_handle()?.take_irq(1)?.unwrap();
        c.on_irq(&s, event, Resume::Terminate)?;
        c.detach(&s, stream).await?;
        c.stop(&s).await?;
        println!(
            "{} byte read through stream {:#x}, PA {address:#x}, fault {:#x} after unmap",
            byte.len(),
            q.sid,
            event.status
        );
        Ok::<(), Error>(())
    })
    .unwrap();
}
