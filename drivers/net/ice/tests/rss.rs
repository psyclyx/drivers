//! RSS on the PF VSI (`ice_vsi_cfg_rss_lut_key()`, `ice_set_rss_lut()`,
//! `ice_set_rss_key()` and their getters): the default table and key at
//! VSI creation, caller tables, and what the model refuses.

mod common;

use common::*;
use ice::ctrl::{DEFAULT_RSS_KEY, RssInfo};
use ice::error::{Error, Fault, Invalid};
use ice::wire::aq::opc;
use ice::wire::rss::{self, KEY_SIZE, LutType};
use ice_model::{Fault as MFault, ModelConfig};
use libie::AqRc;
use libie::cq::Data;

#[test]
fn the_pf_vsi_gets_the_default_table_and_key() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up_with(&sim, &mut ctrl, 4);
    assert_eq!(
        ctrl.detected().rss,
        Some(RssInfo {
            lut: LutType::Pf,
            queues: 4
        })
    );
    let num = ctrl.vsi().unwrap().num;
    let (lut, key) = sim.with_device(|m, _| {
        (
            m.rss_lut(num).map(<[u8]>::to_vec),
            m.rss_key(num).map(<[u8]>::to_vec),
        )
    });
    let lut = lut.expect("a table");
    assert_eq!(lut.len(), 2048);
    assert!(
        lut.iter()
            .enumerate()
            .all(|(i, q)| usize::from(*q) == i % 4)
    );
    assert_eq!(key.as_deref(), Some(&DEFAULT_RSS_KEY[..]));
    // and read back through firmware
    let mut back = vec![0u8; 2048];
    sim.run(ctrl.read_rss_lut(&sim, &mut back)).unwrap();
    assert_eq!(back, lut);
    assert_eq!(sim.run(ctrl.read_rss_key(&sim)).unwrap(), DEFAULT_RSS_KEY);
}

#[test]
fn the_configured_queue_count_bounds_the_table() {
    let m = ModelConfig::default();
    let mut c = config(&m);
    c.rss_queues = 2;
    c.rss_key = [0x5A; KEY_SIZE];
    let (sim, mut ctrl) = world_with(m, c);
    bring_up_with(&sim, &mut ctrl, 4);
    assert_eq!(ctrl.detected().rss.unwrap().queues, 2);
    let num = ctrl.vsi().unwrap().num;
    sim.with_device(|m, _| {
        let lut = m.rss_lut(num).unwrap();
        assert!(
            lut.iter()
                .enumerate()
                .all(|(i, q)| usize::from(*q) == i % 2)
        );
        assert_eq!(m.rss_key(num), Some(&[0x5A; KEY_SIZE][..]));
    });
}

#[test]
fn caller_tables_and_keys() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up_with(&sim, &mut ctrl, 4);
    let lut: Vec<u8> = (0..2048u32).map(|i| (3 - i % 4) as u8).collect();
    sim.run(ctrl.set_rss_lut(&sim, &lut)).unwrap();
    let key = [0x11; KEY_SIZE];
    sim.run(ctrl.set_rss_key(&sim, &key)).unwrap();
    let num = ctrl.vsi().unwrap().num;
    sim.with_device(|m, _| {
        assert_eq!(m.rss_lut(num), Some(&lut[..]));
        assert_eq!(m.rss_key(num), Some(&key[..]));
    });
    // the table is exactly the PF table's size
    let e = sim.run(ctrl.set_rss_lut(&sim, &lut[..512])).unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::RssTable {
            want: 2048,
            have: 512
        })
    ));
    // firmware refuses entries naming queues the VSI does not have
    let bad = vec![4u8; 2048];
    let e = sim.run(ctrl.set_rss_lut(&sim, &bad)).unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            opcode: opc::SET_RSS_LUT,
            rc: AqRc::Einval
        })
    ));
}

#[test]
fn the_model_refuses_unknown_vsis_and_wrong_sizes() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up_with(&sim, &mut ctrl, 2);
    let lut = [0u8; 2048];
    let e = sim
        .run(ctrl.command(&sim, rss::set_lut(700, LutType::Pf), Data::Write(&lut)))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            rc: AqRc::Enoent,
            ..
        })
    ));
    let num = ctrl.vsi().unwrap().num;
    // a VSI table for a VSI whose context selects the PF table
    let e = sim
        .run(ctrl.command(
            &sim,
            rss::set_lut(num, LutType::Vsi),
            Data::Write(&lut[..64]),
        ))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            rc: AqRc::Einval,
            ..
        })
    ));
    let e = sim
        .run(ctrl.command(
            &sim,
            rss::set_lut(num, LutType::Pf),
            Data::Write(&lut[..1024]),
        ))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            rc: AqRc::Einval,
            ..
        })
    ));
}

#[test]
fn safe_mode_has_no_rss() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.run(ctrl.add_vsi(&sim, 0, 2)).unwrap();
    assert!(!ctrl.rss_enabled());
    assert_eq!(ctrl.detected().rss, None);
    let e = sim.run(ctrl.set_rss_key(&sim, &[0; KEY_SIZE])).unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::RssDisabled)));
    assert!(!sim.with_device(|m, _| m.commands().contains(&opc::SET_RSS_LUT)));
}

#[test]
fn a_refused_table_does_not_fail_the_vsi() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.run(ctrl.load_package(&sim, &ice_model::pkg::default_package()))
        .unwrap();
    sim.with_device(|m, _| {
        m.inject(MFault::Command {
            opcode: opc::SET_RSS_LUT,
            rc: AqRc::Enospc,
        });
    });
    sim.run(ctrl.add_vsi(&sim, 0, 2))
        .expect("Linux ignores ice_vsi_cfg_rss_lut_key()");
    assert_eq!(ctrl.detected().rss, None);
    assert!(
        sim.events()
            .iter()
            .any(|e| e.to_lowercase().contains("rss")),
        "the ignored result is an event"
    );
}
