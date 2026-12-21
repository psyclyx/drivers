//! Two PMU overflow sources share one INTID on disjoint CPU sets.
use arm_pmu::{Config, Controller, Event, regs::CPU_CYCLES};
use arm_pmu_model::{Model, ModelConfig, Port};
use core::num::NonZeroU64;
use gic::{
    CpuInterface, Distributor, Firmware, Priorities, Redistributor, Trigger,
    partition::{Cpu, Partition, Partitions},
};
use gic_model::{GicModel, ModelCpuIf, REDIST_BASE, REDIST_STRIDE};
use hw::{Window, time::us};
use sim::{DMA_BASE, Sim};

#[test]
fn per_cpu_overflow_and_local_mask() {
    let cfg = gic_model::ModelConfig {
        cpus: 2,
        ..gic_model::ModelConfig::default()
    };
    let gic = Sim::new(GicModel::new(cfg), DMA_BASE);
    let policy = gic::Config::for_iidr(cfg.iidr, &Firmware::default(), false);
    let dist = Distributor::new(gic.mmio(), policy).unwrap();
    let cpus = [Cpu::from_mpidr(0), Cpu::from_mpidr(1)];
    let rd = cpus.map(|cpu| {
        let region = Window::new(gic.mmio(), REDIST_BASE);
        let off =
            gic::rdist::find(&region, 2 * REDIST_STRIDE, None, false, cpu.affinity()).unwrap();
        Redistributor::new(Window::new(gic.mmio(), REDIST_BASE + off), policy).unwrap()
    });
    let mut interfaces = [0, 1].map(|i| CpuInterface::new(ModelCpuIf::new(&gic, i), &policy));
    for interface in &mut interfaces {
        interface.enable_sre().unwrap();
    }
    let prio = Priorities::new(interfaces[0].has_group0(), dist.security_disabled());
    gic.run(dist.init(&gic, &prio, cpus[0].affinity())).unwrap();
    for (redistributor, interface) in rd.iter().zip(&mut interfaces) {
        gic.run(redistributor.wake(&gic)).unwrap();
        gic.run(redistributor.init(&gic, &prio)).unwrap();
        interface.init(prio.group0);
    }
    let monitors = [4, 6].map(|counters| {
        Sim::new(
            Model::new(ModelConfig {
                counters,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        )
    });
    let mut control = [0, 1].map(|i| {
        let mut pmu = Controller::new(Port(monitors[i].mmio()), Config::CORE);
        pmu.start(&monitors[i]).unwrap();
        pmu.add(Event {
            period: NonZeroU64::new(10),
            ..Event::raw(CPU_CYCLES)
        })
        .unwrap();
        pmu
    });
    let groups = [1, 0].map(|i| Partition {
        members: core::slice::from_ref(&cpus[i]),
        trigger: Trigger::Level,
        owner: control[i].irq_handle().unwrap(),
    });
    let table = Partitions::new(23, &groups).unwrap();
    let routes = rd.each_ref().map(|r| table.bind(r).unwrap().unwrap());
    for route in &routes {
        gic.run(route.enable(&gic, 0xa0)).unwrap();
        assert!(route.dispatch(24).is_none());
    }
    gic.run(routes[0].mask(&gic)).unwrap();
    for (i, m) in monitors.iter().enumerate() {
        m.advance(us(10));
        assert!(m.irq_asserted());
        gic.with_device(|d, _| d.set_line(i, 23, m.irq_asserted()));
    }
    assert_eq!(interfaces[0].ack(), None);
    for i in [1, 0] {
        if i == 0 {
            assert!(monitors[0].irq_asserted());
            gic.run(routes[0].enable(&gic, 0xa0)).unwrap();
        }
        let id = interfaces[i].ack().unwrap();
        let pending = routes[i].dispatch(id).unwrap().take_irq().unwrap();
        assert!(!monitors[i].irq_asserted());
        gic.with_device(|d, _| d.set_line(i, id, false));
        interfaces[i].eoi(id);
        assert_eq!(control[i].on_irq(pending).unwrap().sampled, 1 << 31);
        assert_eq!(interfaces[i].ack(), None);
        gic.run(routes[i].mask(&gic)).unwrap();
        control[i].stop(&monitors[i]).unwrap();
    }
}
