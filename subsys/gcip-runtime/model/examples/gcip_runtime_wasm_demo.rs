//! Install, translate and release an accelerator payload on WASI.
use gcip::image::Target;
use gcip_runtime::{Access, Domain, Grant, Lease, Power};
use gcip_runtime_model::Platform;
use hw::{BusAddr, Segment};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Platform::default();
    let mut power = Power::default();
    let context = Domain::Client(2);
    let mut lease = Lease::<1>::new(Target::Dsp, context);
    lease
        .payload(&[Grant::new(4096, 8192, 4096, Access::Read).unwrap()])
        .unwrap();
    h.run(power.enable(&h, &mut p, 500)).unwrap();
    h.run(lease.bind(&h, &mut p)).unwrap();
    let command = Segment::new(BusAddr(4160), 128);
    assert!(lease.allows(command, false));
    assert_eq!(p.translate(context, command, false), Some(8256));
    assert_eq!(p.translate(context, command, true), None);
    h.run(lease.release(&h, &mut p)).unwrap();
    h.run(power.disable(&h, &mut p)).unwrap();
    assert!(p.idle());
    println!(
        "GCIP domain released after {} resource operations",
        p.changes().len()
    );
}
