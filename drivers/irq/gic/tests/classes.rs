//! Shared SPIs and the classes of CPUs that take them, as on the SM8850:
//! class 0 and class 1 are its two clusters.
mod common;
use common::*;
use gic::regs::Irouter;
use gic::{Class, ClassRegs, Error, Invalid, Unsupported};
use gic_model::{GicModel, ModelConfig, ModelCpuIf, REDIST_BASE, REDIST_STRIDE};
use hw::Window;

/// Two PEs, one in each class.
fn pair(iidr: u32) -> (World, Rdist, Cpu) {
    let model = ModelConfig {
        cpus: 2,
        iidr,
        ..ModelConfig::default()
    };
    let mut w = world(model);
    let prio = bring_up(&mut w);
    let at = REDIST_BASE + REDIST_STRIDE;
    let rd = gic::Redistributor::new(Window::new(w.sim.mmio(), at), w.cfg).unwrap();
    let mut cpu = gic::CpuInterface::new(ModelCpuIf::new(&w.sim, 1), &w.cfg);
    cpu.enable_sre().unwrap();
    w.sim.run(rd.wake(&w.sim)).unwrap();
    w.sim.run(rd.init(&w.sim, &prio)).unwrap();
    cpu.init(prio.group0);
    w.sim
        .with_device(|m: &mut GicModel, _| m.set_cpu_class(1, 1));
    (w, rd, cpu)
}
fn share(w: &World, intid: u32) {
    let any = Irouter::IRM.mask();
    w.sim.run(w.dist.route(&w.sim, intid, any)).unwrap();
    w.dist.enable(intid).unwrap();
}

#[test]
fn a_class_takes_its_interrupts() {
    // GIC-600, GIC-700 of any revision, and the virtual one.
    for (iidr, regs) in [
        (0x0201_143b, ClassRegs::Bits),
        (0x0402_043b, ClassRegs::Bits),
        (0x4700_0070, ClassRegs::Set),
    ] {
        let (w, _, _) = pair(iidr);
        assert_eq!(w.dist.classes(), Some(regs));
        for intid in [40, 41] {
            share(&w, intid);
        }
        let raise = |intid, on| w.sim.with_device(|m, _| m.set_line(0, intid, on));
        for (class, cpu) in [(Class::Zero, 0), (Class::One, 1), (Class::Both, 0)] {
            w.dist.set_class(40, class).unwrap();
            raise(40, true);
            assert_eq!(w.sim.asserted_vectors(), [cpu], "{iidr:#x} {class:?}");
            raise(40, false);
        }
        // Its neighbour in the register is left alone.
        w.dist.set_class(40, Class::One).unwrap();
        raise(41, true);
        assert_eq!(w.sim.asserted_vectors(), [0]);
    }
}
#[test]
fn a_cpu_that_leaves_takes_none() {
    let (w, rd, cpu) = pair(0x0400_043b);
    share(&w, 50);
    w.rd.take_shared(false).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 50, true));
    assert_eq!(w.sim.asserted_vectors(), [1]);
    assert_eq!(cpu.ack(), Some(50));
    cpu.eoi(50);
    w.rd.take_shared(true).unwrap();
    assert_eq!(w.sim.asserted_vectors(), [0]);
    rd.take_shared(true).unwrap();
}
#[test]
fn refusals() {
    let (w, _, _) = pair(0x0400_043b);
    let r = w.dist.set_class(40, Class::One);
    assert_eq!(r, Err(Invalid::NotShared { intid: 40 }.into()));
    let r = w.dist.set_class(27, Class::One);
    assert_eq!(r, Err(Invalid::NotRoutable { intid: 27 }.into()));
    share(&w, 40);
    w.sim.with_device(|m, _| m.vanish());
    assert_eq!(w.dist.set_class(40, Class::One), Err(Error::Gone));
    assert_eq!(w.rd.take_shared(false), Err(Error::Gone));
    // Another GIC has no classes.
    let (w, _, _) = pair(0x0000_043b);
    let r = w.dist.set_class(40, Class::One);
    assert_eq!(r, Err(Unsupported::Classes.into()));
}
/// The class of each CPU comes from the secure channel, and the classes of
/// the SPIs from this driver. Neither works without the other.
#[test]
fn firmware_sorts_the_cpus() {
    use probe::Removal;
    use qcom_scm_model::{Model, fixture};
    use scm_model::gic::Classes;
    use std::sync::{Arc, Mutex};
    let (w, _, _) = pair(0x0402_043b);
    // The model numbers its CPUs by the lowest affinity level.
    w.sim.with_device(|m, _| m.set_cpu_class(1, 0));
    share(&w, 40);
    w.dist.set_class(40, Class::One).unwrap();
    w.sim.with_device(|m, _| m.set_line(0, 40, true));
    assert!(w.sim.asserted_vectors().is_empty(), "nobody is in class 1");

    let classes = Arc::new(Mutex::new(Classes::new([0, 1])));
    let monitor = Arc::clone(&classes);
    let s = sim::Sim::new(Model::default(), sim::DMA_BASE);
    s.with_device(|m, _| m.respond_with(move |_, r| monitor.lock().unwrap().accept(r)));
    let plan = Removal::after(u64::MAX);
    let sort = fixture::exercise(&s, &plan, async |fw| {
        for cpu in 0..2 {
            let r = scm::service::gic_cpu_class(cpu, cpu);
            fw.call(&s, &r).await.map_err(fixture::kind)?;
        }
        Ok(())
    });
    s.run_within(hw::time::ms(1000), sort).unwrap().unwrap();
    w.sim.with_device(|m, _| {
        for (cpu, class) in &classes.lock().unwrap().cpus {
            m.set_cpu_class(*cpu as usize, (*class).into());
        }
    });
    assert_eq!(w.sim.asserted_vectors(), [1]);
    w.dist.set_class(40, Class::Zero).unwrap();
    assert_eq!(w.sim.asserted_vectors(), [0]);
}
