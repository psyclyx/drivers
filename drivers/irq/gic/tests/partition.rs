//! Per-CPU routing of a shared private interrupt.
mod common;
use common::{bring_up, world};
use gic::{
    Error, Invalid, Trigger,
    partition::{Cpu, Partition, Partitions},
    wire::intid::EPPI_BASE_INTID,
};
use gic_model::{Fault, ModelConfig};
use proptest::prelude::*;

fn group(members: &[Cpu], owner: u8) -> Partition<'_, u8> {
    Partition {
        members,
        trigger: Trigger::Level,
        owner,
    }
}

#[test]
fn membership_must_be_unambiguous_and_private() {
    let a = Cpu::new([0, 2, 0, 4]);
    let b = Cpu::new([0, 2, 0, 5]);
    let x = [a];
    let y = [b];
    let entries = [group(&x, 0), group(&y, 1)];
    for id in [0, 15, 32, 1020, 1055, 1120, 4096, 8192] {
        assert!(Partitions::new(id, &entries).is_err());
    }
    assert!(Partitions::<u8>::new(16, &[]).is_err());
    assert!(Partitions::new(31, &[group(&[], 1)]).is_err());
    assert!(Partitions::new(16, &[group(&[a, a], 1)]).is_err());
    assert!(Partitions::new(16, &[group(&[a, b], 1), group(&[b], 2)]).is_err());
    for id in [16, 31, EPPI_BASE_INTID, 1119] {
        let table = Partitions::new(id, &entries).unwrap();
        assert_eq!(table.lookup(a.packed()).unwrap().owner, 0);
        assert_eq!(table.lookup(b.packed()).unwrap().owner, 1);
        assert!(table.lookup(0).is_none());
    }
}

#[test]
fn no_access_for_unassigned_or_absent_interrupts() {
    let w = world(ModelConfig::default());
    let x = [Cpu::from_mpidr(0)];
    let y = [Cpu::from_mpidr(1)];
    let other = [group(&y, 2)];
    let own = [group(&x, 1)];
    let n = w.sim.records().len();
    assert!(
        Partitions::new(27, &other)
            .unwrap()
            .bind(&w.rd)
            .unwrap()
            .is_none()
    );
    assert!(matches!(
        Partitions::new(EPPI_BASE_INTID, &own).unwrap().bind(&w.rd),
        Err(Error::Invalid(Invalid::NotHere { .. }))
    ));
    assert_eq!(w.sim.records().len(), n);
}

#[test]
fn fixed_trigger_refuses_enable() {
    let mut w = world(ModelConfig::default());
    bring_up(&mut w);
    let own = [Partition {
        members: &[Cpu::from_mpidr(0)],
        trigger: Trigger::Edge,
        owner: (),
    }];
    let table = Partitions::new(23, &own).unwrap();
    let local = table.bind(&w.rd).unwrap().unwrap();
    w.sim
        .with_device(|m, _| m.inject(Fault::FixedPpiConfig(23)));
    w.rd.enable(23).unwrap();
    assert_eq!(
        w.sim.run(local.enable(&w.sim, 0x80)),
        Err(Error::Invalid(Invalid::TriggerNotAccepted { intid: 23 }))
    );
    assert!(!w.rd.is_enabled(23).unwrap());
}

proptest! {
    #[test]
    fn selection_uses_all_affinity_bytes(a in any::<[u8;4]>(),b in any::<[u8;4]>(), q in any::<[u8;4]>()) {
        let x=[Cpu::new(a)];let y=[Cpu::new(b)];
        let entries=[group(&x,0),group(&y,1)];
        let table=Partitions::new(19,&entries);
        prop_assert_eq!(table.is_ok(),a!=b);
        if let Ok(table)=table {
            for levels in [a,b,q] {
                let got=table.lookup(u32::from_le_bytes(levels)).map(|p|p.owner);
                prop_assert_eq!(got,if levels==a {Some(0)}else if levels==b {Some(1)}else{None});
            }
        }
    }
}

#[test]
fn clustered_targets_match_redistributors_spis_and_sgis() {
    use gic::{CpuInterface, Distributor, Priorities, Redistributor, rdist};
    use gic_model::{GicModel, ModelCpuIf, REDIST_BASE, REDIST_STRIDE};
    use hw::Window;
    use sim::{DMA_BASE, Sim};

    // Identical Aff0, different Aff1 and Aff3. The order of the frames is
    // unrelated to the order of the firmware groups.
    let ids = [Cpu::new([1, 7, 2, 3]), Cpu::new([1, 4, 2, 9])];
    let cfg = ModelConfig {
        cpus: ids.len(),
        ..ModelConfig::default()
    };
    assert!(GicModel::with_affinities(cfg, &ids[..1]).is_none());
    assert!(GicModel::with_affinities(cfg, &[ids[0]; 2]).is_none());
    assert!(GicModel::with_affinities(ModelConfig::gicv2(), &ids[..1]).is_none());

    let entries = [group(&ids[1..], 5), group(&ids[..1], 8)];
    let table = Partitions::new(24, &entries).unwrap();
    let sim = Sim::new(GicModel::with_affinities(cfg, &ids).unwrap(), DMA_BASE);
    let settings = common::config(cfg);
    let dist = Distributor::new(sim.mmio(), settings).unwrap();
    let region = Window::new(sim.mmio(), REDIST_BASE);
    let [a, b] = core::array::from_fn(|pe| {
        let mut cpu = CpuInterface::new(ModelCpuIf::new(&sim, pe), &settings);
        cpu.enable_sre().unwrap();
        let prio = Priorities::new(cpu.has_group0(), dist.security_disabled());
        if pe == 0 {
            sim.run(dist.init(&sim, &prio, ids[0].affinity())).unwrap();
        }
        let off = rdist::find(
            &region,
            ids.len() * REDIST_STRIDE,
            None,
            false,
            ids[pe].affinity(),
        )
        .unwrap();
        assert_eq!(off, pe * REDIST_STRIDE);
        let rd = Redistributor::new(Window::new(sim.mmio(), REDIST_BASE + off), settings).unwrap();
        sim.run(rd.wake(&sim)).unwrap();
        sim.run(rd.init(&sim, &prio)).unwrap();
        cpu.init(prio.group0);
        let local = table.bind(&rd).unwrap().unwrap();
        sim.run(local.enable(&sim, 0x80)).unwrap();
        sim.with_device(|m, _| m.set_line(pe, 24, true));
        let intid = cpu.ack().unwrap();
        assert_eq!(local.dispatch(intid), Some(&[8, 5][pe]));
        sim.with_device(|m, _| m.set_line(pe, 24, false));
        cpu.eoi(intid);
        rd.enable(6).unwrap();
        cpu
    });
    dist.enable(44).unwrap();
    for (from, to, id) in [(&a, &b, ids[1]), (&b, &a, ids[0])] {
        sim.run(dist.route(&sim, 44, id.affinity())).unwrap();
        dist.set_pending(44, true).unwrap();
        assert_eq!(from.ack(), None);
        assert_eq!(to.ack(), Some(44));
        to.eoi(44);
        from.send_sgi(&sim, &[id.affinity()], 6).unwrap();
        assert_eq!(from.ack(), None);
        assert_eq!(to.ack(), Some(6));
        to.eoi(6);
    }
}
