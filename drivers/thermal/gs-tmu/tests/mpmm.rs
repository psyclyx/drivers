//! MPMM control through the thermal firmware and read-only cluster MMIO.
use core::pin::pin;
use gs_tmu::{
    Controller, Error, Fault, Invalid,
    mpmm::{
        Bank, CLUSTER0_BIG_MPMM, CLUSTER0_LIT_MPMM, CLUSTER0_MID_MPMM, CLUSTER0_MPMMEN, Cluster,
        SYSREG, Status,
    },
};
use gs_tmu_model::{Interrupted, Plugin};
use hw::{Mmio, exec::step};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Interruption, Sim};
use syscon::Direct;

#[test]
fn mailbox() {
    let mut fw = gs_acpm_model::Firmware::new(Plugin::new(3));
    fw.add(3, gs_acpm::Kind::Queue, 8, 4, true);
    let sim = Sim::new(fw, DMA_BASE);
    let mut acpm = gs_acpm_model::bind(sim.mmio(), gs_acpm_model::CONFIG).unwrap();
    acpm.start(&sim).unwrap();
    let mut port = acpm.channel::<4, _>(3, &sim).unwrap();
    let mut ctl = Controller::new(3).unwrap();
    sim.run(ctl.start(&mut port, &sim)).unwrap();
    let middle = Cluster::new(Bank::Middle, 0x1c).unwrap();
    let mut zone = ctl.zone(&mut port, &sim, 1).unwrap();
    sim.run(zone.mpmm(0x321, 0x123, middle.local(0x1c).unwrap()))
        .unwrap();
    sim.with_device(|fw, _| {
        assert_eq!(fw.service.sensors[0].mpmm_enabled, 0);
        assert_eq!(fw.service.sensors[1].mpmm_levels, [0x321, 0x123]);
        assert_eq!(fw.service.sensors[1].mpmm_enabled, 7);
        assert_eq!(fw.service.sensors[2].mpmm_enabled, 0);
        let last = fw.service.log.last().unwrap();
        assert_eq!(&last[1..], &[0x01_07_40, 0, 0]);
    });
    sim.run(zone.mpmm(40, 30, 0)).unwrap();
    sim.with_device(|fw, _| assert_eq!(fw.service.sensors[1].mpmm_enabled, 0));
    sim.run(ctl.stop(&mut port, &sim)).unwrap();
    acpm.stop(&sim).unwrap();
}

#[test]
fn retry_each_command() {
    for cut in 1..=6 {
        let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut ctl = Controller::new(2).unwrap();
        let mut fw = Plugin::new(2);
        sim.run(ctl.start(&mut fw, &sim)).unwrap();
        let mut interruption = Interruption::new(cut);
        {
            let mut p = Interrupted {
                plugin: &mut fw,
                interruption: &mut interruption,
            };
            let mut z = ctl.zone(&mut p, &sim, 1).unwrap();
            assert!(step(pin!(z.mpmm(200, 201, 0b110))).is_pending());
        }
        assert!(interruption.hit());
        assert_eq!(fw.sensors[1].mpmm_enabled, if cut == 6 { 0b110 } else { 0 });
        sim.run(ctl.zone(&mut fw, &sim, 1).unwrap().mpmm(200, 201, 0b110))
            .unwrap();
        assert_eq!(fw.sensors[1].mpmm_levels, [200, 201]);
        assert_eq!(fw.sensors[1].mpmm_enabled, 0b110);
    }
    for n in 0..3 {
        let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut ctl = Controller::new(1).unwrap();
        let mut fw = Plugin::new(1);
        sim.run(ctl.start(&mut fw, &sim)).unwrap();
        fw.fail = Some((fw.log.len() + n, 0xfe));
        assert_eq!(
            sim.run(ctl.zone(&mut fw, &sim, 0).unwrap().mpmm(1, 2, 0xfe)),
            Err(Error::Device(Fault::Status(-2)))
        );
        assert_eq!(fw.sensors[0].mpmm_enabled, 0);
        sim.run(ctl.zone(&mut fw, &sim, 0).unwrap().mpmm(1, 2, 0xfe))
            .unwrap();
        assert_eq!(fw.sensors[0].mpmm_enabled, 0xfe);
    }
}

#[test]
fn registers() {
    assert_eq!(
        Cluster::new(Bank::Little, 0),
        Err(Error::Invalid(Invalid::Governor))
    );
    assert!(Cluster::new(Bank::Middle, 0x101).is_err());
    assert!(Cluster::new(Bank::Big, 0xa0).unwrap().local(0x40).is_err());
    for (bank, reg) in [
        (Bank::Little, CLUSTER0_LIT_MPMM),
        (Bank::Middle, CLUSTER0_MID_MPMM),
        (Bank::Big, CLUSTER0_BIG_MPMM),
    ] {
        let sim = Sim::new(FlatRegs::new(0x2000), DMA_BASE);
        let mmio = sim.mmio();
        mmio.write(reg, 0x10d);
        mmio.write(CLUSTER0_MPMMEN, 0xeb);
        let cpus = Cluster::new(bank, 0x70).unwrap();
        for cut in 0..=2 {
            let plan = Removal::after(cut);
            let provider = Direct::new(Faulty::new(sim.mmio(), &plan), 0x2000);
            let actual = cpus.status(&provider);
            if cut < 2 {
                assert_eq!(actual, Err(Error::Gone));
            } else {
                assert_eq!(
                    actual,
                    Ok(Status {
                        level: 0x10d,
                        enabled: 6
                    })
                );
                assert_eq!(plan.accesses(), 2);
            }
        }
        let trace = sim.records();
        assert_eq!(audit::fences(&trace, SYSREG).count(), 0);
        assert_eq!(audit::sync(&trace, SYSREG).count(), 0);
    }
}

proptest! {
    #[test]
    fn relative(shift in 0u32..=24, cluster in 1u8..=u8::MAX, subset:u8) {
        let map=u32::from(cluster)<<shift;
        let c=Cluster::new(Bank::Middle,map).unwrap();
        let physical=(u32::from(subset)<<shift) & map;
        let expected=(subset & cluster) >> cluster.trailing_zeros();
        prop_assert_eq!(c.local(physical),Ok(expected));
    }
    #[test]
    fn messages(release:u16,throttle:u16,mask:u8) {
        let sim=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut p=Controller::new(2).unwrap();
        let mut fw=Plugin::new(2);
        sim.run(p.start(&mut fw,&sim)).unwrap();
        sim.run(p.zone(&mut fw,&sim,1).unwrap().mpmm(release,throttle,mask)).unwrap();
        let expected=[
          [0,0x01_00_38,u32::from(release),0],
          [0,0x01_00_39,u32::from(throttle),0],
          [0,0x01_00_40 | u32::from(mask)<<8,0,0]
        ];
        prop_assert_eq!(&fw.log[fw.log.len()-3..],&expected);
    }
}
