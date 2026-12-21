//! Shared synthetic table with one data record and one CPU capture slot.
use qcom_memdump::{Config, Record, regs, wire};
use qcom_memdump_model::Model;
use sim::{Sim, SimDma};
pub(crate) const RECORDS: [Record<'static>; 2] = [
    Record {
        id: 0x160,
        name: "sample",
        bytes: 64,
    },
    Record {
        id: wire::CPUSS,
        name: "cpu",
        bytes: 512,
    },
];
pub(crate) const CFG: Config<'static> = Config {
    imem_bytes: regs::WINDOW,
    records: &RECORDS,
};
pub(crate) fn region(s: &Sim<Model>) -> SimDma<Model> {
    s.alloc(wire::required(&RECORDS).unwrap(), 4096)
}
