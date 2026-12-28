//! Synthetic resource policy.
#![allow(dead_code)]
use hw::{Bound, time::us};
use qcom_dsprm::{
    Application, Config, Controller, Corner, Partition, Priority, Profile, Qos, Table, Thermal,
    Timeouts,
};
use qcom_dsprm_model::{Host, Model};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const fn fast() -> Timeouts {
    let bound = Bound::new(us(1000), us(20));
    Timeouts {
        version: bound,
        command: bound,
        vote: bound,
        stats: bound,
    }
}
pub(crate) const fn config() -> Config {
    Config {
        cx_limit: true,
        qos: Some(Qos {
            latency_us: 68,
            max_hold_ms: 15,
            ticks_per_ms: 1000,
        }),
        timeouts: fast(),
    }
}
pub(crate) const fn table() -> Table<'static> {
    Table {
        partitions: &[
            Partition {
                id: 1,
                size: 1024,
                flags: 1,
            },
            Partition {
                id: 0,
                size: 300,
                flags: 2,
            },
        ],
        applications: &[
            Application {
                id: 255,
                partition: 0,
            },
            Application {
                id: 3,
                partition: 1,
            },
        ],
    }
}
pub(crate) const fn profile() -> Profile<'static> {
    Profile {
        table: Some(table()),
        corner: Corner::Nominal,
        active: true,
        camera: true,
        priority: Some(Priority::Balanced),
        thermal: Thermal { hvx: 3, cdsp: 1 },
        ..Profile::EMPTY
    }
}
pub(crate) fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub(crate) fn online() -> (Sim<FlatRegs>, Controller<'static>, Model, Host) {
    let s = world();
    let mut host = Host::default();
    let mut remote = Model::default();
    let mut c = Controller::new(config(), Profile::EMPTY).unwrap();
    s.run(c.start(&mut remote, &s, &mut host)).unwrap();
    (s, c, remote, host)
}
