//! DisplayPort control messages on the same PHY used for power.
use charger::{
    Error, Fault, Invalid,
    alt::Retries,
    pd::{Port, Tx},
};
use charger_model::{Model, config, frame};
use dp::alt::{CONFIGURE, Pin, STATUS_UPDATE, SVID};
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::{
    Frame, Header, Reset, Revision, Roles, Sop, data,
    vdm::{self, Kind, Vdm, Version},
};

fn response(id: u8, cmd: u8, objects: &[u32]) -> Frame {
    let host = Header {
        kind: data::VDM,
        id,
        roles: Roles {
            host: false,
            source: false,
            revision: Revision::R3,
        },
    };
    let v = Vdm {
        kind: if cmd == vdm::ATTENTION {
            Kind::Init
        } else {
            Kind::Ack
        },
        position: u8::from(cmd >= vdm::ENTER),
        version: Version::V2,
        command: cmd,
        svid: if cmd <= vdm::SVIDS { vdm::USB_PD } else { SVID },
    };
    frame(v.message(host, objects).unwrap())
}
fn discovery(phy: &mut Model) {
    phy.inject(response(0, vdm::IDENTITY, &[(1 << 26) | 0x8711, 8, 1]));
    phy.inject(response(1, vdm::SVIDS, &[0x1600_2601; 6]));
    phy.inject(response(2, vdm::SVIDS, &[u32::from(SVID) << 16]));
    phy.inject(response(3, vdm::MODES, &[0x000c_0045]));
}
#[test]
fn dp_discovery_entry_configuration_and_exit() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::default();
    discovery(&mut phy);
    phy.inject(response(4, vdm::ENTER, &[]));
    phy.inject(response(5, STATUS_UPDATE, &[0x92]));
    phy.inject(response(6, CONFIGURE, &[]));
    phy.inject(response(7, CONFIGURE, &[]));
    phy.inject(response(0, vdm::EXIT, &[]));
    let mut bus = ();
    let mut w = p.worker(&mut phy, &mut bus, &h);
    h.run(w.attach(true, true, true)).unwrap();
    let (mode, pin) = h.run(w.display(&[Pin::D, Pin::C], Retries::LINUX)).unwrap();
    assert_eq!(pin, Pin::D);
    h.run(w.enter_display(mode)).unwrap();
    let status = h.run(w.display_status(mode)).unwrap();
    assert!(status.sink() && status.hpd() && status.multifunction());
    assert_eq!(
        h.run(w.configure_display(mode, Some(Pin::F))),
        Err(Error::Invalid(Invalid::Mode))
    );
    h.run(w.configure_display(mode, Some(pin))).unwrap();
    let attention = response(7, vdm::ATTENTION, &[0x182]);
    assert!(mode.attention(&attention).unwrap().irq());
    h.run(w.configure_display(mode, None)).unwrap();
    h.run(w.exit_display(mode)).unwrap();
    let Tx::Message(f) = phy.sent[6] else {
        panic!("DP configure")
    };
    assert_eq!(f.message.object(1), Some(pin.configure_sink()));
    assert_eq!(phy.sent.len(), 9);
}
#[test]
fn cable_discovery_uses_separate_sequence() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::default();
    let mut f = response(0, vdm::IDENTITY, &[3 << 27, 8, 1, 2 << 5]);
    f.target = Sop::Prime;
    phy.inject(f);
    phy.inject(response(0, vdm::IDENTITY, &[1 << 26, 1, 1]));
    let mut bus = ();
    let mut w = p.worker(&mut phy, &mut bus, &h);
    h.run(w.attach(true, true, true)).unwrap();
    let (id, _) = h.run(w.identity(Sop::Prime)).unwrap();
    assert_eq!(id.cable_ma(), Some(5000));
    h.run(w.identity(Sop::Partner)).unwrap();
    h.run(w.reset(Reset::Cable)).unwrap();
    for tx in &phy.sent[..2] {
        let Tx::Message(f) = tx else { panic!("packet") };
        assert_eq!(f.message.header().id, 0);
    }
}
#[test]
fn stale_mode_response_is_not_an_ack() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::default();
    phy.inject(response(0, vdm::SVIDS, &[0]));
    h.run(p.worker(&mut phy, &mut (), &h).attach(true, true, true))
        .unwrap();
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).identity(Sop::Partner)),
        Err(Error::Device(Fault::Vendor))
    );
}
