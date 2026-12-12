//! MAC/VLAN filters and promiscuous modes against the model's filter
//! table (`i40e_rm_default_mac_filter()`, `i40e_sync_vsi_filters()`,
//! `i40e_set_promiscuous()`).

mod common;

use common::*;
use hw::ByteSource;
use i40e::Error;
use i40e::adminq::Indirect;
use i40e::ctrl::{Filter, FilterState, MacAddr, RxMode};
use i40e::wire::aq::{AqRc, opc};
use i40e::wire::filter::{self, ELEM_SIZE, MacVlan, RemoveElem, promisc};
use i40e_model::{Fault as MFault, ModelConfig};

const OTHER: [u8; 6] = [0x02, 0x00, 0x00, 0x00, 0x00, 0x09];

fn commands(sim: &S, opcode: u16) -> u32 {
    sim.with_device(|m, _| m.commands.get(&opcode).copied().unwrap_or(0))
}

/// A frame tagged `vid` (802.1Q) to `dst`.
fn tagged(dst: [u8; 6], vid: u16) -> Vec<u8> {
    let mut f = dst.to_vec();
    f.extend_from_slice(&PEER);
    f.extend_from_slice(&[0x81, 0x00]);
    f.extend_from_slice(&vid.to_be_bytes());
    f.extend_from_slice(&[0x88, 0xB5]);
    f.extend([0u8; 60]);
    f
}

fn offer(sim: &S, f: &[u8]) -> bool {
    sim.with_device(|m, cx| m.inject_frame(cx, f))
}

#[test]
fn setup_switch_removes_the_nvm_default_filter() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).expect("reset");
    sim.run(ctrl.init_adminq(&sim)).expect("aq");
    sim.run(ctrl.discover(&sim)).expect("caps");
    sim.run(ctrl.read_mac_addr(&sim)).expect("mac");
    assert_eq!(
        sim.with_device(|m, _| m.filters().to_vec()),
        [MacVlan::any_vlan(MacAddr(MAC))]
    );
    let l = ctrl.hmc_layout().expect("layout");
    ctrl.init_hmc(&sim, sim.alloc(l.fpm_size as usize, 4096))
        .expect("hmc");
    sim.run(ctrl.setup_switch(&sim)).expect("switch");
    // Both ways firmware might hold it: VLAN 0 (ENOENT here), then any.
    assert_eq!(commands(&sim, opc::REMOVE_MACVLAN), 2);
    assert!(sim.with_device(|m, _| m.filters().is_empty()));
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("ignored") && e.contains("0x0251")),
        "the ENOENT is an ignored result: {:?}",
        sim.events()
    );
}

#[test]
fn the_default_filters_take_our_address_and_broadcast() {
    let (sim, ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| {
        assert_eq!(m.filters(), [MacVlan::any_vlan(MacAddr(MAC))]);
        assert_eq!(m.promisc(), promisc::BROADCAST);
    });
    assert!(!ctrl.filter_mode().overflow);
    assert!(inject(&sim, &mut rx, &test_frame(100)).is_some());
    let mc = frame([0x01, 0x00, 0x5e, 0, 0, 1], PEER, 0x0800, &[0; 50]);
    assert!(!offer(&sim, &mc), "unfiltered multicast is dropped");
}

#[test]
fn vlan_filters_take_only_their_vlan() {
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let mut f = [
        Filter::new(MacAddr(OTHER), Some(100)),
        Filter::new(MacAddr([0x01, 0x00, 0x5e, 0, 0, 7]), None),
    ];
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut f, RxMode::default()))
        .expect("sync");
    assert_eq!((r.added, r.failed, r.commands), (2, 0, 1));
    assert!(f.iter().all(|f| f.state == FilterState::Active));
    sim.with_device(|m, _| {
        assert!(m.filters().contains(&MacVlan {
            addr: MacAddr(OTHER),
            vlan: Some(100)
        }));
    });
    assert!(offer(&sim, &tagged(OTHER, 100)));
    assert!(rx.receive(&sim).is_some());
    assert!(!offer(&sim, &tagged(OTHER, 200)));
    assert!(!offer(&sim, &frame(OTHER, PEER, 0x0800, &[0; 50])));
    assert!(offer(
        &sim,
        &frame([0x01, 0x00, 0x5e, 0, 0, 7], PEER, 0x0800, &[0; 50])
    ));
}

#[test]
fn removal_is_counted_and_an_absent_entry_is_enoent() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    let mut f = [
        Filter::new(MacAddr(OTHER), None),
        Filter::new(MacAddr([0x02, 0, 0, 0, 0, 0x0A]), None),
    ];
    sim.run(ctrl.sync_filters(&sim, &mut f, RxMode::default()))
        .expect("add");
    // The second disappears behind the driver's back.
    sim.with_device(|m, _| assert_eq!(m.filters().len(), 3));
    let e = RemoveElem::for_filter(MacVlan::any_vlan(MacAddr([0x02, 0, 0, 0, 0, 0x0A])));
    ctrl.admin_queue().stage(0, &e.encode()).expect("stage");
    let seid = ctrl.vsi().expect("vsi").seid;
    let c = sim
        .run(ctrl.admin(
            &sim,
            filter::remove_macvlan(seid, 1),
            Indirect::Staged(ELEM_SIZE as u16),
        ))
        .expect("remove");
    assert_eq!(c.rc(), AqRc::Ok);
    for x in &mut f {
        x.remove();
    }
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut f, RxMode::default()))
        .expect("remove");
    assert_eq!(
        (r.removed, r.remove_error),
        (2, None),
        "ENOENT is not an error"
    );
    assert!(f.iter().all(|f| f.state == FilterState::Removed));
    sim.with_device(|m, _| assert_eq!(m.filters(), [MacVlan::any_vlan(MacAddr(MAC))]));
    // The element itself carries firmware's verdict.
    ctrl.admin_queue().stage(0, &e.encode()).expect("stage");
    let c = sim
        .run(ctrl.admin(
            &sim,
            filter::remove_macvlan(seid, 1),
            Indirect::Staged(ELEM_SIZE as u16),
        ))
        .expect("remove");
    assert_eq!(c.rc(), AqRc::Enoent);
    let mut raw = [0u8; ELEM_SIZE];
    ctrl.admin_queue().response().read_into(0, &mut raw);
    assert_ne!(RemoveElem::decode(&raw).error_code, 0);
}

#[test]
fn a_new_filter_removed_before_sync_never_reaches_firmware() {
    let mut f = Filter::new(MacAddr(OTHER), None);
    f.remove();
    assert_eq!(f.state, FilterState::Removed);
    let mut f = Filter::new(MacAddr(OTHER), None);
    f.state = FilterState::Active;
    f.remove();
    assert_eq!(f.state, FilterState::Remove);
}

#[test]
fn a_full_table_forces_overflow_promiscuous_until_it_drains() {
    let cfg = ModelConfig {
        filter_capacity: 8,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(cfg);
    // The caller's whole list: the defaults (already active) and ten more.
    let mut list: Vec<Filter> = i40e::default_filters(MacAddr(MAC)).to_vec();
    for f in &mut list {
        f.state = FilterState::Active;
    }
    for k in 0..10u8 {
        list.push(Filter::new(MacAddr([0x02, 0, 0, 0, 1, k]), None));
    }
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut list, RxMode::default()))
        .expect("sync");
    assert_eq!((r.added, r.failed, r.active), (7, 3, 9));
    assert!(r.overflow && ctrl.filter_mode().overflow);
    assert_eq!(ctrl.filter_mode().threshold, 6);
    sim.with_device(|m, _| {
        assert_eq!(m.filters().len(), 8);
        let p = m.promisc();
        assert_eq!(
            p & (promisc::UNICAST | promisc::MULTICAST | promisc::RX_ONLY),
            promisc::UNICAST | promisc::MULTICAST | promisc::RX_ONLY
        );
    });
    // Overflow promiscuous: an address no filter names still arrives.
    assert!(offer(
        &sim,
        &frame([0x02, 0, 0, 0, 1, 9], PEER, 0x88B5, &[0; 50])
    ));
    assert!(rx.receive(&sim).is_some());
    assert_eq!(
        list.iter()
            .filter(|f| f.state == FilterState::Failed)
            .count(),
        3
    );
    // Drop the failed ones and five active ones: below the threshold.
    let mut dropped = 0;
    for f in list.iter_mut().skip(2) {
        if f.state == FilterState::Failed || dropped < 5 {
            if f.state == FilterState::Active {
                dropped += 1;
            }
            f.remove();
        }
    }
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut list, RxMode::default()))
        .expect("drain");
    assert_eq!((r.active, r.overflow), (4, false));
    assert_eq!(r.remove_error, None);
    sim.with_device(|m, _| {
        assert_eq!(m.filters().len(), 3);
        assert_eq!(m.promisc() & (promisc::UNICAST | promisc::MULTICAST), 0);
    });
    assert!(!offer(
        &sim,
        &frame([0x02, 0, 0, 0, 1, 9], PEER, 0x88B5, &[0; 50])
    ));
}

#[test]
fn a_long_list_goes_in_buffer_sized_batches() {
    let cfg = ModelConfig {
        filter_capacity: 400,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(cfg);
    let before = commands(&sim, opc::ADD_MACVLAN);
    let mut list: Vec<Filter> = (0..300u16)
        .map(|k| {
            let [a, b] = k.to_be_bytes();
            Filter::new(MacAddr([0x02, 0, 0, 2, a, b]), Some(k % 7))
        })
        .collect();
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut list, RxMode::default()))
        .expect("sync");
    // 4096-byte buffer: 256 elements, then 44.
    assert_eq!((r.added, r.commands), (300, 2));
    assert_eq!(commands(&sim, opc::ADD_MACVLAN) - before, 2);
    for f in &mut list {
        f.remove();
    }
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut list, RxMode::default()))
        .expect("sync");
    assert_eq!((r.removed, r.commands), (300, 2));
    sim.with_device(|m, _| assert_eq!(m.filters().len(), 1));
}

#[test]
fn promiscuous_and_allmulti_gate_delivery() {
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let foreign = frame(OTHER, PEER, 0x88B5, &[0; 50]);
    let mc = frame([0x01, 0x00, 0x5e, 0, 0, 1], PEER, 0x0800, &[0; 50]);
    assert!(!offer(&sim, &foreign) && !offer(&sim, &mc));

    let r = sim
        .run(ctrl.sync_filters(
            &sim,
            &mut [],
            RxMode {
                promisc: false,
                allmulti: true,
            },
        ))
        .expect("allmulti");
    assert_eq!((r.commands, r.mode_error), (1, None));
    assert!(!offer(&sim, &foreign));
    assert!(offer(&sim, &mc));
    assert!(rx.receive(&sim).is_some());

    let r = sim
        .run(ctrl.sync_filters(
            &sim,
            &mut [],
            RxMode {
                promisc: true,
                allmulti: true,
            },
        ))
        .expect("promisc");
    // No main VEB: unicast and multicast promiscuous (i40e_set_promiscuous()).
    assert_eq!(r.commands, 2);
    assert!(ctrl.filter_mode().promisc);
    assert!(offer(&sim, &foreign));
    assert!(rx.receive(&sim).is_some());

    sim.run(ctrl.sync_filters(&sim, &mut [], RxMode::default()))
        .expect("off");
    assert!(!offer(&sim, &foreign) && !offer(&sim, &mc));
    // Nothing changed: nothing sent.
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut [], RxMode::default()))
        .expect("again");
    assert_eq!(r.commands, 0);
}

#[test]
fn the_default_vsi_takes_what_no_filter_does() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    let seid = ctrl.vsi().expect("vsi").seid;
    let foreign = frame(OTHER, PEER, 0x88B5, &[0; 50]);
    assert!(!offer(&sim, &foreign));
    sim.run(ctrl.command(&sim, filter::set_default_vsi(seid, true), Indirect::None))
        .expect("default vsi");
    assert!(offer(&sim, &foreign));
    sim.run(ctrl.command(&sim, filter::set_default_vsi(seid, false), Indirect::None))
        .expect("clear");
    assert!(!offer(&sim, &foreign));
}

#[test]
fn a_refused_broadcast_forces_overflow() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| {
        m.inject(MFault::AdminError {
            opcode: opc::SET_VSI_PROMISCUOUS_MODES,
            rc: AqRc::Eperm,
        });
    });
    sim.run(ctrl.reset(&sim)).expect("reset");
    sim.run(ctrl.init_adminq(&sim)).expect("aq");
    sim.run(ctrl.discover(&sim)).expect("caps");
    let mac = sim.run(ctrl.read_mac_addr(&sim)).expect("mac");
    let l = ctrl.hmc_layout().expect("layout");
    ctrl.init_hmc(&sim, sim.alloc(l.fpm_size as usize, 4096))
        .expect("hmc");
    sim.run(ctrl.setup_switch(&sim)).expect("switch");
    let mut f = i40e::default_filters(MacAddr(mac));
    let r = sim
        .run(ctrl.sync_filters(&sim, &mut f, RxMode::default()))
        .expect("sync");
    assert_eq!(f[0].state, FilterState::Active);
    assert_eq!(f[1].state, FilterState::Failed);
    assert!(r.overflow);
    assert_eq!(r.mode_error, Some(AqRc::Eperm));
    assert!(!ctrl.filter_mode().promisc);
}

#[test]
fn filters_before_the_switch_are_refused_and_a_departed_device_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut f = [Filter::new(MacAddr(OTHER), None)];
    assert!(matches!(
        sim.run(ctrl.sync_filters(&sim, &mut f, RxMode::default())),
        Err(Error::Invalid(_))
    ));
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        sim.run(ctrl.sync_filters(&sim, &mut f, RxMode::default())),
        Err(Error::Gone)
    );
    assert_eq!(f[0].state, FilterState::New);
}
