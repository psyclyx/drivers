//! Grant a 64 KiB read, then revoke it and capture the fault.
use gs_s2mpu::{Config, Controller, Domain, Granule, Permission};
use gs_s2mpu_model::{Abort, Model, REQUEST};
use hw::DmaBuffer;
use iommu::Invalidate;
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), &[], Config::EMBEDDED);
    let mut domain = Domain::new(7, Granule::K64);
    let mut data = s.alloc(65536, 65536);
    data.write_u8(0, 42);
    data.sync_for_device(0, 1);
    let addr = data.bus_addr().0;
    let q = gs_s2mpu_model::Request {
        pa: addr,
        ..REQUEST
    };
    assert!(domain.give((addr >> 30) as u8, s.alloc(8192, 8192)).is_ok());
    s.run(async {
        c.start(&s).await.unwrap();
        c.attach(&s, q.vid, &domain).await.unwrap();
        let mut value = [0];
        for p in [Permission::Read, Permission::None] {
            let flush = domain.protect(addr, 65536, p).unwrap();
            c.invalidate(&s, &flush).await.unwrap();
            domain.complete(flush).unwrap();
            let result = s.with_device(|m, cx| m.dma(cx, q, &mut value));
            if p == Permission::Read {
                result.unwrap();
            } else {
                assert_eq!(result, Err(Abort::Permission));
            }
        }
        assert_eq!(value, [42]);
        let e = c.irq_handle().unwrap().take_irq().unwrap().unwrap();
        let (domain, fault) = c.on_irq(e).unwrap();
        assert_eq!(domain, Some(7));
        println!(
            "Read {} before revocation, then {:?} fault on stream {} at {:#x}",
            value[0],
            fault.reason,
            e.sid(),
            e.address
        );
        c.stop(&s).await.unwrap();
    });
}
