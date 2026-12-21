//! Source transitions and dual-role sequencing.
use charger::{
    Error, Fault, Invalid,
    pd::{Arbitration, Change, Decision, Event, Interrupt, Port, Report, State, Swap, Tx},
};
use charger_model::{Model, Partner, config, frame};
use hw::time::ms;
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::{Frame, Header, Message, Revision, Roles, control, data};

fn header(source: bool, id: u8, kind: u8) -> Header {
    Header {
        roles: Roles {
            source,
            host: source,
            revision: Revision::R3,
        },
        kind,
        id,
    }
}
fn ctrl(source: bool, id: u8, kind: u8) -> Frame {
    frame(Message::control(header(source, id, kind)).unwrap())
}
fn request(id: u8, units: u32) -> Frame {
    frame(
        Message::data(
            header(false, id, data::REQUEST),
            &[(1 << 28) | (units << 10) | units],
        )
        .unwrap(),
    )
}
fn last(phy: &Model) -> Message {
    let Some(Tx::Message(f)) = phy.sent.last() else {
        panic!("message expected")
    };
    f.message
}
fn source() -> (Sim<FlatRegs>, Port, Model) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::default();
    h.run(p.worker(&mut phy, &mut (), &h).attach(true, true, true))
        .unwrap();
    (h, p, phy)
}
fn sink() -> (Sim<FlatRegs>, Port, Model) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Port::new(config()).unwrap();
    let mut phy = Model::source(Partner::default());
    h.run(p.worker(&mut phy, &mut (), &h).attach(false, false, false))
        .unwrap();
    h.run(p.worker(&mut phy, &mut (), &h).discover(false))
        .unwrap();
    let req = p.best_fixed(0).unwrap();
    h.run(p.worker(&mut phy, &mut (), &h).request(req)).unwrap();
    phy.partner = None;
    (h, p, phy)
}
#[test]
fn source_returns_ready_only_after_confirmed_output() {
    let (h, mut p, mut phy) = source();
    phy.inject(request(0, 100));
    let Event::Request(c) = h.run(p.worker(&mut phy, &mut (), &h).advertise()).unwrap() else {
        panic!("valid proposal")
    };
    assert_eq!(c.point().unwrap().ua, 1_000_000);
    assert_eq!(p.contract(h.now()), None);
    let mut applied = None;
    let start = h.now();
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .answer(Decision::Accept, &mut async |(), contract| {
                applied = Some(contract);
                true
            }),
    )
    .unwrap();
    assert_eq!(applied, Some(c));
    assert!(h.now().since(start) >= ms(35));
    assert_eq!(phy.sent.len(), 3);
    assert!(last(&phy).is_control(control::PS_RDY));
    assert_eq!(p.contract(h.now()), Some(c));
    phy.inject(request(1, 200));
    h.run(p.worker(&mut phy, &mut (), &h).advertise()).unwrap();
    assert_eq!(phy.arbitration, [Arbitration::Release, Arbitration::Block]);
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .answer(Decision::Wait, &mut async |(), _| panic!("no transition")),
    )
    .unwrap();
    assert!(last(&phy).is_control(control::WAIT));
    assert_eq!(p.contract(h.now()), Some(c));
    assert_eq!(
        phy.arbitration,
        [
            Arbitration::Release,
            Arbitration::Block,
            Arbitration::Release
        ]
    );
}
#[test]
fn source_declines_out_of_limit_request() {
    let (h, mut p, mut phy) = source();
    phy.inject(request(0, 301));
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).advertise()),
        Ok(Event::InvalidRequest)
    );
    assert!(last(&phy).is_control(control::REJECT));
    assert_eq!(p.contract(h.now()), None);
    phy.inject(request(1, 250));
    assert!(matches!(
        h.run(p.worker(&mut phy, &mut (), &h).poll()),
        Ok(Some(Event::Request(_)))
    ));
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).soft_reset()),
        Err(Error::Invalid(Invalid::Pending))
    );
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .answer(Decision::Reject, &mut async |(), _| false),
    )
    .unwrap();
    assert!(last(&phy).is_control(control::REJECT));
}
#[test]
fn failed_or_late_supply_never_confirms() {
    for slow in [false, true] {
        let (h, mut p, mut phy) = source();
        phy.inject(request(0, 250));
        h.run(p.worker(&mut phy, &mut (), &h).advertise()).unwrap();
        let r = h.run(p.worker(&mut phy, &mut (), &h).answer(
            Decision::Accept,
            &mut async |(), _| {
                if slow {
                    h.sleep(ms(500)).await;
                }
                slow
            },
        ));
        assert_eq!(r, Err(Error::Device(Fault::Power)));
        assert!(last(&phy).is_control(control::ACCEPT));
        assert_eq!(p.state(), State::Failed);
        assert_eq!(p.contract(h.now()), None);
    }
}
#[test]
fn data_swap_changes_header_only_after_accept() {
    let (h, mut p, mut phy) = sink();
    phy.inject(ctrl(true, 3, control::ACCEPT));
    let mut changes = Vec::new();
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .swap(Swap::Data, &mut async |_, (), change| {
                changes.push(change);
                true
            }),
    )
    .unwrap();
    assert_eq!(changes, [Change::Host(true)]);
    assert!(p.roles().host);
    assert!(!last(&phy).header().roles.host);
    assert_eq!(phy.roles.last(), Some(&p.roles()));
    assert!(p.contract(h.now()).is_some());
}
#[test]
fn inbound_swap_and_refusal() {
    let (h, mut p, mut phy) = sink();
    phy.inject(ctrl(true, 3, control::PR_SWAP));
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).poll()),
        Ok(Some(Event::Swap(Swap::Power)))
    );
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .answer_swap(Decision::Reject, &mut async |_, (), _| false),
    )
    .unwrap();
    assert!(last(&phy).is_control(control::REJECT));
    assert!(!p.roles().source);
    phy.inject(ctrl(true, 4, control::VCONN_SWAP));
    h.run(p.worker(&mut phy, &mut (), &h).poll()).unwrap();
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .answer_swap(Decision::Accept, &mut async |_, (), v| {
                v == Change::Vconn(true)
            }),
    )
    .unwrap();
    assert!(p.vconn());
    assert!(last(&phy).is_control(control::PS_RDY));
    phy.inject(ctrl(true, 5, control::ACCEPT));
    phy.inject(ctrl(true, 6, control::PS_RDY));
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .swap(Swap::Vconn, &mut async |_, (), v| v == Change::Vconn(false)),
    )
    .unwrap();
    assert!(!p.vconn());
}
#[test]
fn power_role_transfer_in_both_directions() {
    let (h, mut p, mut phy) = sink();
    phy.inject(ctrl(true, 3, control::ACCEPT));
    let mut off = header(true, 4, control::PS_RDY);
    off.roles.source = false;
    phy.inject(frame(Message::control(off).unwrap()));
    let mut events = Vec::new();
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .swap(Swap::Power, &mut async |_, (), v| {
                events.push(v);
                true
            }),
    )
    .unwrap();
    assert_eq!(events, [Change::SinkOff, Change::SourceOn]);
    assert!(p.roles().source);
    assert!(last(&phy).header().roles.source);
    assert_eq!(p.contract(h.now()), None);
    assert_eq!(p.offers(), None);
    let (h, mut p, mut phy) = source();
    phy.inject(request(0, 50));
    h.run(p.worker(&mut phy, &mut (), &h).advertise()).unwrap();
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .answer(Decision::Accept, &mut async |(), _| true),
    )
    .unwrap();
    phy.inject(ctrl(false, 1, control::ACCEPT));
    let mut on = header(false, 2, control::PS_RDY);
    on.roles.source = true;
    phy.inject(frame(Message::control(on).unwrap()));
    events.clear();
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .swap(Swap::Power, &mut async |_, (), v| {
                events.push(v);
                true
            }),
    )
    .unwrap();
    assert_eq!(events, [Change::SourceOff, Change::SinkOn]);
    assert!(!p.roles().source);
    assert!(!last(&phy).header().roles.source);
    assert_eq!(p.contract(h.now()), None);
}
#[test]
fn fast_handoff_requires_hardware_interrupt() {
    let (h, mut p, mut phy) = sink();
    assert_eq!(
        h.run(
            p.worker(&mut phy, &mut (), &h)
                .swap(Swap::Fast, &mut async |_, (), _| true)
        ),
        Err(Error::Invalid(Invalid::State))
    );
    phy.incoming.push_back(Report {
        interrupt: Some(Interrupt::Fast),
        ..Report::default()
    });
    assert_eq!(
        h.run(p.worker(&mut phy, &mut (), &h).poll()),
        Err(Error::Device(Fault::Fast))
    );
    assert_eq!(p.state(), State::Fast);
    phy.inject(ctrl(true, 3, control::ACCEPT));
    let mut off = header(true, 4, control::PS_RDY);
    off.roles.source = false;
    phy.inject(frame(Message::control(off).unwrap()));
    h.run(
        p.worker(&mut phy, &mut (), &h)
            .swap(Swap::Fast, &mut async |_, (), v| v == Change::FastSource),
    )
    .unwrap();
    assert!(p.roles().source);
    assert_eq!(p.state(), State::Ready);
}
#[test]
fn status_responders_validate_data_blocks() {
    use usb_pd::status::{Alert, Pps};
    let (h, mut p, mut phy) = source();
    let mut bus = ();
    let mut w = p.worker(&mut phy, &mut bus, &h);
    assert!(
        h.run(w.respond_query(control::GET_PPS_STATUS, &[1, 2, 3]))
            .is_err()
    );
    h.run(w.respond_query(control::GET_PPS_STATUS, &[0xfa, 0, 30, 0]))
        .unwrap();
    assert_eq!(Pps::parse(&last(&phy)).unwrap().mv(), Some(5000));
    h.run(p.worker(&mut phy, &mut (), &h).alert(Alert(1 << 26)))
        .unwrap();
    assert!(Alert::parse(&last(&phy)).unwrap().fault());
}
