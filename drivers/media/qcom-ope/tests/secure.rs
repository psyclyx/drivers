//! Device-only OPE acquisition, direct completion and domain mismatches.
mod common;
use common::{buffers, copy, world};
use hw::{
    Barrier, BusAddr, DmaBuffer, Fence, Segment,
    dma::memory::{Memory, Protected},
    time::us,
};
use probe::metrics::Counters;
use qcom_ope::{Config, Controller, Fault, Frame, Invalid, regs as r};
use qcom_ope_model::OpeModel;
use sim::Sim;

fn span(d: &impl DmaBuffer) -> Segment {
    Segment::new(d.bus_addr(), d.len() as u32)
}

#[test]
fn assign_wait_borrow_then_recover_cpu_access() {
    let s = world();
    let (mut input, output) = buffers(&s);
    input.write_bytes(0, &[0xa3; 16]);
    input.sync_for_device(0, 16);
    s.fence(Fence::DmaWrite);
    let source = span(&input);
    let target = span(&output);
    s.with_device(|m, _| m.map_protected(source, target));
    let mut c = Controller::secure(
        s.mmio(),
        Protected::new(input, source),
        Protected::new(output, target),
        Config::default(),
    )
    .ok()
    .unwrap();
    assert!(c.layout().is_protected());
    s.run(c.start(&s)).unwrap();
    let mark = s.records().len();
    let j = c.submit(&s, Frame::new(&[copy()])).unwrap();
    assert_eq!(s.with_device(|m, _| m.word(r::RD_SECURITY)), 1);
    assert!(s.run_within(us(5), c.wait(&s, j)).is_none());
    assert_eq!(c.protected_view(&s, j).err(), Some(Invalid::Busy.into()));
    s.run(c.wait(&s, j)).unwrap();
    let borrowed = c.protected_view(&s, j).unwrap();
    assert_eq!(borrowed.iova(), target.addr);
    assert_eq!(borrowed.bytes(), target.len as usize);
    assert!(borrowed.is_protected());
    let count = Counters::<16>::of(&s.records()[mark..]);
    assert_eq!((count.dma_reads, count.dma_writes), (0, 0));
    c.release(j).unwrap();
    assert_eq!(c.protected_view(&s, j).err(), Some(Invalid::Job.into()));
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    let (_, output) = c.into_buffers();
    let d = output.into_inner();
    s.fence(Fence::DmaRead);
    d.sync_for_cpu(0, 16);
    let mut data = [0; 16];
    d.read_bytes(0, &mut data);
    assert_eq!(data, [0xa3; 16]);
}

fn mismatch<D: Memory, O: Memory>(s: &Sim<OpeModel>, mut c: Controller<impl hw::Mmio, D, O>) {
    s.run(c.start(s)).unwrap();
    let j = c.submit(s, Frame::new(&[copy()])).unwrap();
    assert_eq!(s.run(c.wait(s, j)), Err(Fault::Read(1 << 16).into()));
    assert_eq!(s.with_device(|m, _| m.stripes()), 0);
    assert_eq!(c.job(), Some(j));
    assert!(c.release(j).is_err());
    s.run(c.recover(s)).unwrap();
    s.run(c.stop(s)).unwrap();
}
#[test]
fn read_security_and_external_grant_must_agree() {
    let s = world();
    let (input, output) = buffers(&s);
    let source = span(&input);
    let target = span(&output);
    let c = Controller::secure(
        s.mmio(),
        Protected::new(input, source),
        Protected::new(output, target),
        Config::default(),
    )
    .ok()
    .unwrap();
    mismatch(&s, c);

    let (input, output) = buffers(&s);
    s.with_device(|m, _| m.map_protected(span(&input), span(&output)));
    let c = Controller::new(s.mmio(), input, output, Config::default()).unwrap();
    mismatch(&s, c);
}

#[test]
fn reject_mixed_domains_and_bad_ranges_without_consuming_leases() {
    let s = world();
    let (i, o) = buffers(&s);
    let source = span(&i);
    let target = span(&o);
    let mark = s.records().len();
    let cfg = Config::default();
    let (err, i, o) = Controller::secure(s.mmio(), i, o, cfg).err().unwrap();
    assert_eq!(err, Invalid::Protection.into());
    let (err, i, o) = Controller::secure(s.mmio(), Protected::new(i, source), o, cfg)
        .err()
        .unwrap();
    assert_eq!(err, Invalid::Protection.into());
    let (err, i, o) = Controller::secure(s.mmio(), i.into_inner(), Protected::new(o, target), cfg)
        .err()
        .unwrap();
    assert_eq!(err, Invalid::Protection.into());
    let (err, i, o) = Controller::secure(s.mmio(), Protected::new(i, target), o, cfg)
        .err()
        .unwrap();
    assert_eq!(err, Invalid::Overlap.into());
    let (err, i, o) = Controller::secure(
        s.mmio(),
        Protected::new(i.into_inner(), Segment::new(BusAddr(1 << 32), 64)),
        o,
        cfg,
    )
    .err()
    .unwrap();
    assert_eq!(err, Invalid::Buffer.into());
    assert_eq!(s.records().len(), mark);
    let (i, o) = (i.into_inner(), o.into_inner());
    assert_eq!(span(&i), source);
    assert_eq!(span(&o), target);
    let mut ordinary = Controller::new(s.mmio(), i, o, cfg).unwrap();
    s.run(ordinary.start(&s)).unwrap();
    let j = ordinary.submit(&s, Frame::new(&[copy()])).unwrap();
    assert_eq!(
        ordinary.protected_view(&s, j).err(),
        Some(Invalid::Protection.into())
    );
    s.run(ordinary.stop(&s)).unwrap();
}
