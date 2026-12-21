//! Concrete DWC3, gadget, xHCI, combo PHY and wake integrations.
#[path = "common/children.rs"]
mod children;
mod common;
use children::{Children, combo};
use common::{DEVICE, HOST, WAKE, clean, world};
use dp::alt::Pin;
use dp::{Link, Rate};
use dwc3_exynos::{Request, Resource as R, Route};
use exynos_usbdrd as phy;

#[test]
fn shared_phy_real_children_and_wake() {
    let (s, mut c) = world();
    let (p, mut phy) = combo();
    let mut children = Children::new(&s);
    let mut op = async |req: Request| {
        children.apply(&s, &p, &mut phy, req).await;
        match (req.resource, req.enable) {
            (R::Display, true) => {
                let pin = req.route.display.unwrap();
                let display = phy::Display {
                    pin,
                    link: Link::new(Rate::Hbr2, pin.lanes()),
                    boost: false,
                };
                p.run(phy.configure_dp(&p, display)).unwrap();
                p.run(phy.activate_dp(&p)).unwrap();
                assert_eq!(phy.mux(), display.mux());
            }
            (R::Display, false) => p.run(phy.leave_dp(&p)).unwrap(),

            _ => {}
        }
        true
    };
    s.run(c.start(&s, &mut op, DEVICE)).unwrap();
    s.run(c.switch(&s, &mut op, Some(HOST))).unwrap();
    s.run(c.suspend(&s, &mut op, WAKE)).unwrap();
    s.run(c.resume(&s, &mut op, true)).unwrap();
    s.run(c.suspend(&s, &mut op, WAKE)).unwrap();
    s.with_device(|m, _| m.core_mut().xhci_mut().gate_power());
    p.with_device(|m, _| {
        m.wake(phy::Line::Wake);
        m.wake(phy::Line::SuperSpeed);
    });
    s.run(c.resume(&s, &mut op, false)).unwrap();
    let mixed = Route {
        display: Some(Pin::D),
        ..HOST
    };
    s.run(c.switch(&s, &mut op, Some(mixed))).unwrap();
    let dp = Route { usb: None, ..mixed };
    s.run(c.switch(&s, &mut op, Some(dp))).unwrap();
    s.run(c.switch(&s, &mut op, Some(DEVICE))).unwrap();
    s.run(c.stop(&s, &mut op)).unwrap();
    assert_eq!(
        children.wakeups,
        [phy::Wakeup::HighSpeed, phy::Wakeup::SuperSpeed]
    );
    assert_eq!(
        children.roles,
        [dwc3::Role::Device, dwc3::Role::Host, dwc3::Role::Device]
    );
    p.with_device(|m, _| {
        assert_eq!(m.votes(), 0);
        assert_eq!(m.violations(), 0);
    });
    clean(&s);
}
