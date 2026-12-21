//! Real TCPCI hidden windows under the common PD policy worker.
use charger::{
    Error, Fault, Mode as SourceMode, Point, Source,
    pd::{Arbitration, Event, Lines, Port, Pps, State},
};
use charger_model::{Partner, config};
use hw::time::s;
use i2c_model::SimI2c;
use max77759::{Controller, Mode, Orientation, Rp, charging::Attachment, policy::Link, regs};
use max77759_model::{ADDRESS, CONFIG, Port as Model, Target};
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::{Completion, Message, control, data};
fn target(b: &mut SimI2c) -> &mut Model {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}
fn setup() -> (Sim<FlatRegs>, SimI2c, Controller) {
    let hal = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut model = Model::new(0x59, 2);
    model.vbus(5000);
    model.regs[regs::CC_STATUS as usize] = 0x13;
    let mut peer = Partner::default();
    peer.advertise();
    model.partner = Some(peer);
    let mut b = SimI2c::new(model.bus());
    let mut ctrl = Controller::new(CONFIG);
    hal.run(ctrl.start(&mut b, &hal)).unwrap();
    hal.run(ctrl.role(&mut b, &hal, Mode::Sink)).unwrap();
    let status = hal.run(ctrl.status(&mut b, &hal)).unwrap();
    assert_eq!(
        status.attachment(),
        Attachment::RemoteSource(Orientation::Cc1, Rp::A3)
    );
    hal.run(ctrl.orient(&mut b, &hal, Orientation::Cc1))
        .unwrap();
    (hal, b, ctrl)
}
#[test]
fn negotiate_pps_and_renew_through_tcpc() {
    let (hal, mut b, mut ctrl) = setup();
    let mut events = Vec::new();
    let mut link = Link {
        controller: &mut ctrl,
        line: Orientation::Cc1,
        cable: false,
        notify: |event| events.push(event),
    };
    let mut p = Port::new(config()).unwrap();
    let mut w = p.worker(&mut link, &mut b, &hal);
    hal.run(w.attach(false, false, false)).unwrap();
    hal.run(w.discover(false)).unwrap();
    let fixed = w.port().best_fixed(0).unwrap();
    hal.run(w.request(fixed)).unwrap();
    let mut src = Pps::new(&mut p, &mut link, 3, fixed).unwrap();
    let point = Point {
        uv: 8_860_000,
        ua: 1_700_000,
    };
    assert_eq!(
        hal.run(src.set(&mut b, &hal, SourceMode::Programmable(point))),
        Ok(point)
    );
    hal.advance(s(9));
    assert_eq!(hal.run(src.check(&mut b, &hal)), Ok(point));
    assert_eq!(
        hal.run(src.set(&mut b, &hal, SourceMode::Fixed))
            .unwrap()
            .uv,
        9_000_000
    );
    assert_eq!(target(&mut b).tx.len(), 4);
    assert_eq!(
        events
            .iter()
            .filter(|e| e.tx == Some(Completion::Sent) && e.rx.is_some())
            .count(),
        4
    );
    assert_eq!(target(&mut b).word(regs::ALERT), 0);
}
#[test]
fn receive_preempts_submission_and_bc_changes_survive() {
    let (hal, mut b, mut ctrl) = setup();
    let mut events = Vec::new();
    let mut link = Link {
        controller: &mut ctrl,
        line: Orientation::Cc1,
        cable: false,
        notify: |event| events.push(event),
    };
    let mut p = Port::new(config()).unwrap();
    hal.run(
        p.worker(&mut link, &mut b, &hal)
            .attach(false, false, false),
    )
    .unwrap();
    hal.run(p.worker(&mut link, &mut b, &hal).discover(false))
        .unwrap();
    let fixed = p.best_fixed(0).unwrap();
    let model = target(&mut b);
    let peer = model.partner.as_mut().unwrap();
    let alert = Message::data(peer.header(data::ALERT), &[1 << 27]).unwrap();
    assert!(model.receive(charger_model::frame(alert)));
    model.set(regs::VENDOR_ALERT, 1);
    model.set(regs::VENDOR_BC_STATUS1, 2);
    model.alert(regs::VENDOR);
    assert_eq!(
        hal.run(p.worker(&mut link, &mut b, &hal).request(fixed)),
        Err(Error::Device(Fault::Discard))
    );
    assert!(
        matches!(hal.run(p.worker(&mut link,&mut b,&hal).poll()),Ok(Some(Event::Alert(a))) if a.fault())
    );
    assert_eq!(events.last().unwrap().bc, Some(max77759::Bc(2)));
    assert_eq!(target(&mut b).tx.len(), 0);
}
#[test]
fn source_collision_avoidance_preserves_inactive_contact() {
    let (hal, mut b, mut ctrl) = setup();
    hal.run(ctrl.vconn(&mut b, &hal, true)).unwrap();
    hal.run(ctrl.attached_role(&mut b, &hal, Some(Rp::A3)))
        .unwrap();
    let mut link = Link {
        controller: &mut ctrl,
        line: Orientation::Cc1,
        cable: true,
        notify: |_| {},
    };
    assert!(
        hal.run(link.arbitrate(&mut b, &hal, Arbitration::Block))
            .unwrap()
    );
    assert_eq!(target(&mut b).regs[regs::ROLE_CTRL as usize], 0x1d);
    assert!(
        hal.run(link.arbitrate(&mut b, &hal, Arbitration::Release))
            .unwrap()
    );
    assert_eq!(target(&mut b).regs[regs::ROLE_CTRL as usize], 0x2d);
    assert!(
        hal.run(link.controller.status(&mut b, &hal))
            .unwrap()
            .vconn()
    );
}
#[test]
fn priority_loss_on_overflow() {
    let (hal, mut b, mut ctrl) = setup();
    let mut link = Link {
        controller: &mut ctrl,
        line: Orientation::Cc1,
        cable: false,
        notify: |_| {},
    };
    let mut p = Port::new(config()).unwrap();
    hal.run(
        p.worker(&mut link, &mut b, &hal)
            .attach(false, false, false),
    )
    .unwrap();
    target(&mut b).alert(regs::OVERFLOW);
    assert_eq!(
        hal.run(p.worker(&mut link, &mut b, &hal).query(control::GET_STATUS)),
        Err(Error::Device(Fault::Lost))
    );
    assert_eq!(p.state(), State::Failed);
}

#[test]
fn threshold_restored_on_reject_then_updated_on_success() {
    let (hal, mut b, mut ctrl) = setup();
    let mut link = Link {
        controller: &mut ctrl,
        line: Orientation::Cc1,
        cable: false,
        notify: |_| {},
    };
    let mut p = Port::new(config()).unwrap();
    hal.run(
        p.worker(&mut link, &mut b, &hal)
            .attach(false, false, false),
    )
    .unwrap();
    hal.run(p.worker(&mut link, &mut b, &hal).discover(false))
        .unwrap();
    let fixed = p.best_fixed(0).unwrap();
    let reg = regs::VBUS_SINK_DISCONNECT_THRESH;
    assert_eq!(target(&mut b).word(reg), 3500 / 25);
    hal.run(p.worker(&mut link, &mut b, &hal).request(fixed))
        .unwrap();
    let old = max77759::wire::disconnect(Some(9000), false, false).unwrap() / 25;
    assert_eq!(target(&mut b).word(reg), old);
    let req = p
        .programmable(
            3,
            Point {
                uv: 8_500_000,
                ua: 2_000_000,
            },
        )
        .unwrap();
    target(&mut b)
        .partner
        .as_mut()
        .unwrap()
        .script
        .push_back(charger_model::Reaction::Reject);
    assert_eq!(
        hal.run(p.worker(&mut link, &mut b, &hal).request(req)),
        Err(Error::Device(Fault::Reject))
    );
    assert_eq!(target(&mut b).word(reg), old);
    hal.run(p.worker(&mut link, &mut b, &hal).request(req))
        .unwrap();
    assert_eq!(
        target(&mut b).word(reg),
        max77759::wire::disconnect(Some(8500), true, false).unwrap() / 25
    );
    assert_eq!(
        target(&mut b)
            .writes
            .iter()
            .filter(|(addr, v)| *addr == reg && *v == 0)
            .count(),
        3
    );
}
