//! SerDes links: the 5704S's hardware autonegotiation and the 5703S's
//! software state machine on the TBI port (`tg3_setup_fiber_phy()`), the
//! MII SerDes of the 5714S and of a 5720 fiber port
//! (`tg3_setup_fiber_mii_phy()`), the timer's TBI poll, forced links and
//! link loss.

mod common;

use common::*;
use eth::pause::FcMode;
use eth::{Duplex, Speed};
use hw::time::ms;
use tg3::ctrl::LinkEvent;
use tg3::phy::PhyFlags;
use tg3::regs::{self, mac_mode, sg_dig};
use tg3_model::{Chip, ConfigSpace, ModelConfig};

fn poll(l: &mut Live) -> LinkEvent {
    let pci = ConfigSpace(&l.sim);
    l.sim
        .run(l.ctrl.poll_link(&l.sim, &pci))
        .expect("poll_link")
}

#[test]
fn the_5704s_negotiates_in_hardware() {
    let l = live(model(Chip::Bcm5704S));
    let phy = *l.ctrl.phy().unwrap();
    assert!(phy.flags.contains(PhyFlags::PHY_SERDES));
    assert_eq!(phy.id, 0);
    let link = *l.ctrl.link();
    assert!(link.up);
    assert_eq!(link.speed, Some(Speed::M1000));
    assert_eq!(link.duplex, Some(Duplex::Full));
    // We advertised symmetric PAUSE, the partner is PAUSE capable.
    assert_eq!(link.flowctrl, FcMode::Full);
    let (sg, mode, led) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::SG_DIG_CTRL.offset),
            m.reg(regs::MAC_MODE.offset),
            m.reg(regs::MAC_LED_CTRL.offset),
        )
    });
    assert_eq!(
        sg,
        sg_dig::USING_HW_AUTONEG | sg_dig::COMMON_SETUP | sg_dig::PAUSE_CAP
    );
    assert_eq!(mode & mac_mode::PORT_MODE_MASK, mac_mode::PORT_MODE_TBI);
    assert_ne!(led & regs::led_ctrl::MBPS_1000_ON, 0);
}

#[test]
fn the_5703s_negotiates_in_software() {
    let l = live(model(Chip::Bcm5703S));
    let link = *l.ctrl.link();
    assert!(link.up);
    assert_eq!(link.speed, Some(Speed::M1000));
    assert_eq!(link.flowctrl, FcMode::Full);
    // Our last configuration word: full duplex, symmetric PAUSE,
    // acknowledged; SEND_CONFIGS off again.
    let (word, mode) = l.sim.with_device(|m, _| {
        (
            m.reg(regs::MAC_TX_AUTO_NEG.offset),
            m.reg(regs::MAC_MODE.offset),
        )
    });
    assert_eq!(word, 0x2000 | 0x8000 | 0x40);
    assert_eq!(mode & mac_mode::SEND_CONFIGS, 0);
    // The run is visible as one bounded wait.
    let ev = l.sim.events();
    assert!(ev.iter().any(|e| format!("{e:?}").contains("FiberAneg")));
}

#[test]
fn a_tbi_link_lost_and_found_is_polled() {
    for chip in [Chip::Bcm5704S, Chip::Bcm5703S] {
        let mut l = live(model(chip));
        l.sim.with_device(|m, cx| m.set_link(cx, false));
        let mut down = false;
        for _ in 0..3 {
            l.sim.advance(ms(1000));
            if poll(&mut l) == LinkEvent::Down {
                down = true;
                break;
            }
        }
        assert!(down, "{chip:?}: link loss not seen");
        assert!(!l.ctrl.link().up);
        l.sim.with_device(|m, cx| m.set_link(cx, true));
        let mut up = false;
        for _ in 0..5 {
            l.sim.advance(ms(1000));
            if matches!(poll(&mut l), LinkEvent::Up { .. }) {
                up = true;
                break;
            }
        }
        assert!(up, "{chip:?}: link not back");
        // And traffic flows again.
        let r = l.inject(&udp_frame(64)).expect("received");
        l.repost(&r);
    }
}

#[test]
fn a_forced_tbi_link_comes_up_without_negotiating() {
    let sim = sim::Sim::new(
        tg3_model::Tg3Model::new(model(Chip::Bcm5703S)),
        sim::DMA_BASE,
    );
    let mut config = config_for(&sim);
    config.link.autoneg = false;
    config.link.flowctrl = FcMode::None;
    let mut ctrl = world_with(&sim, config);
    bring_up(&sim, &mut ctrl);
    let (mut sb, mut tx, mut rx) = rings(&sim, &ctrl);
    let bufs = rx_buffers(&sim, PENDING);
    rx.fill(bufs.iter().map(hw::DmaBuffer::bus_addr));
    let pci = ConfigSpace(&sim);
    sim.run(ctrl.up(&sim, &pci, &mut sb, &mut tx, &mut rx))
        .expect("up");
    assert!(ctrl.link().up);
    assert_eq!(ctrl.link().speed, Some(Speed::M1000));
    assert_eq!(ctrl.link().flowctrl, FcMode::None);
}

#[test]
fn the_5714s_mii_serdes_follows_its_partner() {
    let mut l = live(model(Chip::Bcm5714S));
    assert_eq!(l.ctrl.link().speed, Some(Speed::M1000));
    assert_eq!(l.ctrl.link().duplex, Some(Duplex::Full));
    // The 1000BASE-X advertisement went to the PHY.
    let adv = l.sim.with_device(|m, _| m.phy_reg(eth::mii::MII_ADVERTISE));
    assert_eq!(
        adv & (eth::mii::ADVERTISE_1000XFULL | eth::mii::ADVERTISE_1000XPAUSE),
        eth::mii::ADVERTISE_1000XFULL | eth::mii::ADVERTISE_1000XPAUSE
    );
    // Link loss reaches the status block; check_link sees it.
    l.sim.with_device(|m, cx| m.set_link(cx, false));
    let s = l.sb.read(&l.sim);
    assert!(s.link_changed());
    l.sb.ack_link_change(&l.sim);
    let pci = ConfigSpace(&l.sim);
    assert_eq!(
        l.sim.run(l.ctrl.check_link(&l.sim, &pci)),
        Ok(LinkEvent::Down)
    );
    // The timer's parallel detection gives autonegotiation its time.
    assert_eq!(poll(&mut l), LinkEvent::NoChange);
    l.sim.with_device(|m, cx| m.set_link(cx, true));
    assert_eq!(l.wait_link(), Ok(true));
}

#[test]
fn a_5720_fiber_port_uses_the_serdes_phy_address() {
    let l = live(ModelConfig {
        serdes: true,
        ..model(Chip::Bcm5720)
    });
    let phy = *l.ctrl.phy().unwrap();
    assert_eq!(phy.addr, 8);
    assert!(phy.flags.contains(PhyFlags::MII_SERDES));
    assert!(!phy.flags.contains(PhyFlags::EEE_CAP));
    assert!(l.ctrl.link().up);
    assert_eq!(l.ctrl.link().speed, Some(Speed::M1000));
    // tg3_phy_reset() stops before the copper-only steps on a 5717-class
    // SerDes: no auto power-down shadow writes reached the PHY.
    let apd = l
        .sim
        .with_device(|m, _| m.phy_reg(tg3::phy::reg::MII_TG3_MISC_SHDW));
    assert_eq!(apd, 0);
}
