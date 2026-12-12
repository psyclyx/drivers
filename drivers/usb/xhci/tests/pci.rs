//! The chipset work in the xHC's PCI configuration space
//! (`Controller::init_pci`): Intel EHCI→xHCI port routing
//! (`usb_enable_intel_xhci_ports()`) and the ASMedia flow-control write
//! (`usb_asmedia_modifyflowcontrol()`), against the model's configuration
//! space.

#![allow(clippy::std_instead_of_core, clippy::missing_panics_doc)]

mod common;

use hw::PciId;
use sim::Sim;
use xhci::ctrl::{Config, Controller, PortRouting};
use xhci::quirks::{Quirks, vendor};
use xhci::regs::asmedia::{
    ASMT_FLOWCTL_ADDR, ASMT_FLOWCTL_DATA, ASMT_PSEUDO_DATA, ASMT_WRITEREG_CMD,
};
use xhci::{Error, PciSetup};
use xhci_model::pci::{PciParams, XhciPciConfig};
use xhci_model::{ModelConfig, XhciModel};

type S = Sim<XhciModel>;

fn world(quirks: Quirks, companion: bool) -> (S, Controller<sim::SimMmio<XhciModel>>) {
    let sim = Sim::new(XhciModel::new(ModelConfig::default()), sim::DMA_BASE);
    let cfg = Config {
        timeouts: common::fast(),
        intel_ehci_companion: companion,
        ..Config::new(quirks)
    };
    let ctrl = Controller::new(sim.mmio(), cfg).unwrap();
    (sim, ctrl)
}

/// Panther Point: 4 SuperSpeed terminations and 4 USB 2.0 ports routable.
fn panther_point() -> PciParams {
    PciParams {
        usb3prm: 0x0f,
        usb2prm: 0x0f,
        ..PciParams::new(PciId::new(vendor::INTEL, 0x1e31))
    }
}

#[test]
fn intel_ports_are_routed_to_xhci() {
    let (sim, ctrl) = world(Quirks::INTEL_HOST, true);
    let pci = XhciPciConfig::new(panther_point());
    let r = sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    let want = PortRouting {
        superspeed: 0x0f,
        usb2: 0x0f,
    };
    assert_eq!(
        r,
        PciSetup {
            routing: Some(want)
        }
    );
    assert_eq!((pci.pssen(), pci.xusb2pr()), (0x0f, 0x0f));
    assert_eq!(pci.asmedia_transfers(), [] as [(u32, u32); 0]);
}

/// Only what the routing masks allow moves.
#[test]
fn intel_routing_follows_the_masks() {
    let (sim, ctrl) = world(Quirks::INTEL_HOST, true);
    let pci = XhciPciConfig::new(PciParams {
        usb3prm: 0x05,
        usb2prm: 0x3c,
        ..panther_point()
    });
    let r = sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    assert_eq!(
        r.routing,
        Some(PortRouting {
            superspeed: 0x05,
            usb2: 0x3c
        })
    );
}

#[test]
fn intel_ports_stay_without_a_companion_or_on_the_sony_vaio() {
    let (sim, ctrl) = world(Quirks::INTEL_HOST, false);
    let pci = XhciPciConfig::new(panther_point());
    assert_eq!(sim.run(ctrl.init_pci(&sim, &pci)).unwrap().routing, None);
    assert_eq!((pci.pssen(), pci.xusb2pr()), (0, 0));

    let (sim, ctrl) = world(Quirks::INTEL_HOST, true);
    let pci = XhciPciConfig::new(PciParams {
        subsystem: PciId::new(0x104d, 0x90a8),
        ..panther_point()
    });
    assert_eq!(sim.run(ctrl.init_pci(&sim, &pci)).unwrap().routing, None);
    assert_eq!((pci.pssen(), pci.xusb2pr()), (0, 0));
}

#[test]
fn other_vendors_are_not_switched() {
    let (sim, ctrl) = world(Quirks::NONE, true);
    let pci = XhciPciConfig::new(PciParams {
        id: PciId::new(0x1b36, 0x000d),
        ..panther_point()
    });
    assert_eq!(sim.run(ctrl.init_pci(&sim, &pci)).unwrap().routing, None);
    assert_eq!((pci.pssen(), pci.xusb2pr()), (0, 0));
}

fn asm1042a(busy: Option<u32>) -> XhciPciConfig {
    XhciPciConfig::new(PciParams {
        asmedia_busy_reads: busy,
        ..PciParams::new(PciId::new(vendor::ASMEDIA, 0x1142))
    })
}

#[test]
fn asmedia_flow_control_is_two_indirect_writes() {
    let (sim, ctrl) = world(Quirks::ASMEDIA_MODIFY_FLOWCONTROL, false);
    let pci = asm1042a(Some(3));
    assert_eq!(
        sim.run(ctrl.init_pci(&sim, &pci)),
        Ok(PciSetup { routing: None })
    );
    assert_eq!(
        pci.asmedia_transfers(),
        [
            (ASMT_WRITEREG_CMD, ASMT_FLOWCTL_ADDR),
            (ASMT_FLOWCTL_DATA, ASMT_PSEUDO_DATA)
        ]
    );
}

#[test]
fn asmedia_without_the_quirk_writes_nothing() {
    let (sim, ctrl) = world(Quirks::NONE, false);
    let pci = asm1042a(Some(0));
    sim.run(ctrl.init_pci(&sim, &pci)).unwrap();
    assert_eq!(pci.asmedia_transfers(), [] as [(u32, u32); 0]);
}

/// A write bit that never clears: Linux warns and gives up; so does the
/// driver, reporting the ignored wait, and bring-up goes on.
#[test]
fn asmedia_stuck_write_bit_is_ignored() {
    let (sim, ctrl) = world(Quirks::ASMEDIA_MODIFY_FLOWCONTROL, false);
    let pci = asm1042a(None);
    assert_eq!(
        sim.run(ctrl.init_pci(&sim, &pci)),
        Ok(PciSetup { routing: None })
    );
    // The first transfer went out; the second waited out its bound.
    assert_eq!(
        pci.asmedia_transfers(),
        [(ASMT_WRITEREG_CMD, ASMT_FLOWCTL_ADDR)]
    );
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("AsmediaWrite") && e.contains("ignored")),
        "{:?}",
        sim.events()
    );
}

/// A configuration space that reads all ones is `Gone` at once, without
/// any write.
#[test]
fn departed_function_is_gone() {
    for (q, companion, params) in [
        (Quirks::ASMEDIA_MODIFY_FLOWCONTROL, false, asm1042a(Some(1))),
        (
            Quirks::INTEL_HOST,
            true,
            XhciPciConfig::new(panther_point()),
        ),
    ] {
        let (sim, ctrl) = world(q, companion);
        params.vanish();
        let start = sim.now();
        assert_eq!(sim.run(ctrl.init_pci(&sim, &params)), Err(Error::Gone));
        assert_eq!(sim.now(), start);
        assert_eq!(params.asmedia_transfers(), [] as [(u32, u32); 0]);
        assert_eq!((params.pssen(), params.xusb2pr()), (0, 0));
    }
}

/// Surprise removal at every configuration access of `init_pci`: it ends
/// `Gone` or `Ok`, never hangs or panics, and an `Ok` read nothing of a
/// departed function (the routing it reports is what the chipset holds).
#[test]
fn removal_sweep() {
    use std::time::Duration;
    let asm: fn() -> XhciPciConfig = || asm1042a(Some(1));
    let intel: fn() -> XhciPciConfig = || XhciPciConfig::new(panther_point());
    for (q, companion, params) in [
        (Quirks::ASMEDIA_MODIFY_FLOWCONTROL, false, asm),
        (Quirks::INTEL_HOST, true, intel),
    ] {
        let mut gone = 0;
        for k in 0..40 {
            let (sim, ctrl) = world(q, companion);
            let pci = params();
            pci.vanish_after(k);
            match sim.run_within(Duration::from_secs(1), ctrl.init_pci(&sim, &pci)) {
                None => panic!("hung with removal at access {k}"),
                Some(Err(Error::Gone)) => gone += 1,
                Some(Err(e)) => panic!("removal at {k}: {e:?}"),
                Some(Ok(s)) => {
                    if let Some(r) = s.routing {
                        assert_eq!((r.superspeed, r.usb2), (0x0f, 0x0f), "at {k}");
                    }
                }
            }
        }
        assert!(gone > 0);
    }
}
