//! Bring-up against the model: the reset and ready handshake, the HBM
//! handshake through enumeration, the register sequence Linux emits.

mod common;

use common::*;
use mei::regs::{H_CSR, Hcsr};
use mei::wire::hbm::{Request, Version, cap};
use mei::{Features, HbmState, State, Uuid};
use mei_model::{ECHO_UUID, ModelConfig};

#[test]
fn start_negotiates_and_enumerates() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let v = bring_up(&sim, &mut ctrl);
    assert_eq!(v, Version::HOST);
    assert_eq!(ctrl.state(), State::Enabled);
    assert_eq!(ctrl.hbm_state(), HbmState::Started);
    assert_eq!(ctrl.detected().hbuf_depth, 128);
    assert!(ctrl.detected().d0i3);
    assert!(ctrl.features().contains(Features::VT));
    assert!(!ctrl.features().contains(Features::DR));
    assert_eq!(ctrl.clients().len(), 4);
    assert!(ctrl.clients().by_uuid(&ECHO_UUID).is_some());
    assert_eq!(ctrl.clients().by_uuid(&Uuid::MKHIF_FIX).unwrap().addr, 7);
    // The HBM dialogue, in Linux's order.
    let log = sim.with_device(|m, _| m.hbm_log.clone());
    assert_eq!(
        log,
        [
            Request::HostVersion(Version::HOST),
            Request::Capabilities(cap::VT),
            Request::Enumerate(3),
            Request::Properties(3),
            Request::Properties(5),
            Request::Properties(7),
            Request::Properties(9),
        ]
    );
    assert_eq!(sim.with_device(|m, _| m.stats.resets), 1);
    // `mei_me_hw_reset()` wrote H_RST | H_IG with every status bit set.
    let t = sim.trace();
    let w: Vec<Hcsr> = writes(&t, H_CSR.offset)
        .into_iter()
        .map(|(_, v)| Hcsr(v as u32))
        .collect();
    let rst = w
        .iter()
        .position(|h| h.is_set(Hcsr::H_RST))
        .expect("H_RST written");
    assert!(
        w[rst].is_set(Hcsr::H_IG) && w[rst].is_set(Hcsr::H_IS) && w[rst].is_set(Hcsr::H_D0I3C_IS)
    );
    // Released (H_RST clear, H_IG), then host ready.
    let rel = rst
        + 1
        + w[rst + 1..]
            .iter()
            .position(|h| !h.is_set(Hcsr::H_RST))
            .unwrap();
    assert!(w[rel].is_set(Hcsr::H_IG) && !w[rel].is_set(Hcsr::H_RDY));
    assert!(w[rel + 1].is_set(Hcsr::H_RDY) && w[rel + 1].is_set(Hcsr::H_IE));
    assert!(find_write(&t, H_CSR.offset, |v| v & 0x8 != 0).unwrap() > rst);
}
