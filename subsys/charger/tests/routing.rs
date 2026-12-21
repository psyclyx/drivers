//! A powered USB host and DP sink, with a separately addressed cable.
use charger::{
    Error, Fault, Invalid, Unsupported, Wait,
    alt::{Action, Config, Display, Retries, State},
    pd::{Event, Port, Swap, Tx},
};
use charger_model::{
    Model, Partner, config,
    display::{Display as Peer, Fault as Inject},
};
use dp::alt::{CONFIGURE, Capability, Pin, STATUS_UPDATE};
use hw::{
    Kind, NopHal,
    testing::assert_send,
    time::{ms, us},
    wait,
};
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::Sop::{Partner as P, Prime as C};
use usb_pd::{
    Reset, Sop,
    vdm::{self, Vdm, Version},
};
type H = Sim<FlatRegs>;
const ORDER: [Pin; 4] = [Pin::C, Pin::D, Pin::E, Pin::F];
const DIRECT: Config = Config {
    source: Capability(0x3c46),
    preference: &ORDER,
    active_cable: false,
    retries: Retries::LINUX,
};
const ACTIVE: Config = Config {
    active_cable: true,
    ..DIRECT
};
const HIGH: Action = Action::Hotplug {
    high: true,
    irq: false,
};
const PULSE: Action = Action::Hotplug {
    high: true,
    irq: true,
};
const LOW: Action = Action::Hotplug {
    high: false,
    irq: false,
};
fn setup(vconn: bool) -> (H, Port, Model) {
    let hal = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut source = Partner::default();
    source.roles.host = false;
    source.display = Some(Peer::new(&[0x000c_0045], 0x82));
    source.cable = Some(Peer::new(&[0x000c_0004], 0));
    let mut phy = Model::source(source);
    let mut port = Port::new(config()).unwrap();
    {
        let mut bus = ();
        let mut worker = port.worker(&mut phy, &mut bus, &hal);
        hal.run(worker.attach(false, true, vconn)).unwrap();
        hal.run(worker.discover(false)).unwrap();
        let fixed = worker.port().best_fixed(0).unwrap();
        hal.run(worker.request(fixed)).unwrap();
    }
    (hal, port, phy)
}
fn sink(phy: &mut Model) -> &mut Peer {
    phy.partner.as_mut().unwrap().display.as_mut().unwrap()
}
fn cable(phy: &mut Model) -> &mut Peer {
    phy.partner.as_mut().unwrap().cable.as_mut().unwrap()
}
fn notice(
    hal: &H,
    port: &mut Port,
    phy: &mut Model,
    session: &mut Display<'_>,
    status: u32,
    actions: &mut Vec<Action>,
) {
    assert!(phy.partner.as_mut().unwrap().attention(status));
    let mut bus = ();
    let mut worker = port.worker(phy, &mut bus, hal);
    let Some(Event::Packet(frame)) = hal.run(worker.poll()).unwrap() else {
        panic!("expected Attention")
    };
    hal.run(
        worker.display_attention(session, &frame, &mut async |_, (), action| {
            actions.push(action);
            Ok(())
        }),
    )
    .unwrap();
}
fn commands(phy: &Model) -> Vec<(Sop, u8)> {
    phy.sent
        .iter()
        .filter_map(|t| {
            let Tx::Message(f) = t else {
                return None;
            };
            Vdm::parse(&f.message).ok().map(|v| (f.target, v.command))
        })
        .collect()
}
#[test]
fn cable_mode_positions_and_interrupts_follow_both_acks() {
    let (hal, mut port, mut phy) = setup(true);
    *sink(&mut phy) = Peer::new(&[0x0004_0045, 0x0018_0045], 0x192);
    *cable(&mut phy) = Peer::new(&[0x0020_0004, 0x0018_0004], 0);
    cable(&mut phy).version = Version::V1;
    let mut actions = vec![];
    let mut session = hal
        .run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(ACTIVE),
        )
        .unwrap();
    assert_eq!(
        (
            session.partner().position,
            session.cable().unwrap().position
        ),
        (2, 2)
    );
    assert_eq!(session.cable().unwrap().version, Version::V1);
    hal.run(port.worker(&mut phy, &mut (), &hal).start_display(
        &mut session,
        &mut async |p, (), action| {
            if let Action::Display(pin) = action {
                assert_eq!(sink(p).pin, Some(pin));
                assert_eq!(cable(p).pin, Some(pin));
            }
            actions.push(action);
            Ok(())
        },
    ))
    .unwrap();
    assert_eq!(actions, [Action::Isolate, Action::Display(Pin::D), PULSE]);
    assert_eq!(session.state(), State::Active);
    assert_eq!(session.pin(), Some(Pin::D));
    assert!(session.hpd() && port.in_mode());
    for status in [0x82, 0x182, 0x102, 0x82] {
        notice(
            &hal,
            &mut port,
            &mut phy,
            &mut session,
            status,
            &mut actions,
        );
    }
    assert_eq!(actions[3..], [PULSE, LOW, HIGH]);
    for kind in [Swap::Data, Swap::Vconn] {
        assert_eq!(
            hal.run(
                port.worker(&mut phy, &mut (), &hal)
                    .swap(kind, &mut async |_, (), _| true)
            ),
            Err(Invalid::Role.into())
        );
    }
    assert_eq!(
        hal.run(port.worker(&mut phy, &mut (), &hal).reset(Reset::Cable)),
        Err(Invalid::Role.into())
    );
    notice(&hal, &mut port, &mut phy, &mut session, 0x22, &mut actions);
    assert_eq!(session.state(), State::Entered);
    assert_eq!(actions[6..], [LOW, Action::Isolate, Action::Usb]);
    assert_eq!(sink(&mut phy).pin, None);
    assert_eq!(cable(&mut phy).pin, None);
    notice(&hal, &mut port, &mut phy, &mut session, 0x82, &mut actions);
    assert_eq!(session.pin(), Some(Pin::E));
    notice(&hal, &mut port, &mut phy, &mut session, 0x40, &mut actions);
    assert_eq!(session.state(), State::Closed);
    assert!(!port.in_mode());
    assert_eq!(
        actions[9..],
        [
            Action::Isolate,
            Action::Display(Pin::E),
            HIGH,
            LOW,
            Action::Isolate,
            Action::Usb
        ]
    );
    assert_eq!(sink(&mut phy).entered, None);
    assert_eq!(cable(&mut phy).entered, None);
    assert_eq!(
        commands(&phy)[6..],
        [
            (C, vdm::ENTER),
            (P, vdm::ENTER),
            (P, STATUS_UPDATE),
            (C, CONFIGURE),
            (P, CONFIGURE),
            (C, CONFIGURE),
            (P, CONFIGURE),
            (C, CONFIGURE),
            (P, CONFIGURE),
            (P, vdm::EXIT),
            (C, vdm::EXIT)
        ]
    );
}

#[test]
fn cable_and_local_policy_must_intersect() {
    let (hal, mut port, mut phy) = setup(false);
    let bad = Config {
        source: Capability(0x3c45),
        ..DIRECT
    };
    assert!(matches!(
        hal.run(port.worker(&mut phy, &mut (), &hal).discover_display(bad)),
        Err(Error::Invalid(Invalid::Mode))
    ));
    assert!(matches!(
        hal.run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(ACTIVE)
        ),
        Err(Error::Invalid(Invalid::Role))
    ));
    assert_eq!(commands(&phy), []);
    let (hal, mut port, mut phy) = setup(true);
    *cable(&mut phy) = Peer::new(&[0x0020_0004], 0);
    assert!(matches!(
        hal.run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(ACTIVE)
        ),
        Err(Error::Unsupported(Unsupported::Mode))
    ));
    assert_eq!(commands(&phy).len(), 6);
    assert!(!port.in_mode());
}

#[test]
fn delayed_busy_is_bounded_and_partial_entry_is_exited() {
    let (hal, mut port, mut phy) = setup(true);
    let mut session = hal
        .run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(ACTIVE),
        )
        .unwrap();
    let before = hal.now();
    sink(&mut phy)
        .faults
        .extend([(vdm::ENTER, Inject::Busy); 3]);
    let mut bus = ();
    let mut worker = port.worker(&mut phy, &mut bus, &hal);
    assert_eq!(
        hal.run(
            worker.start_display(&mut session, &mut async |_, (), _| panic!(
                "routing before enter"
            ))
        ),
        Err(Fault::Wait.into())
    );
    assert_eq!(hal.now().since(before), ms(200));
    assert!(worker.port().in_mode());
    let mut actions = vec![];
    hal.run(
        worker.stop_display(&mut session, &mut async |_, (), action| {
            actions.push(action);
            Ok(())
        }),
    )
    .unwrap();
    assert_eq!(commands(&phy).last(), Some(&(Sop::Prime, vdm::EXIT)));
    assert_eq!(sink(&mut phy).entered, None);
    assert_eq!(cable(&mut phy).entered, None);
    assert_eq!(actions, [Action::Isolate, Action::Usb]);
}

#[test]
fn configure_timeout_leaves_isolated_until_explicit_exit() {
    let (hal, mut port, mut phy) = setup(true);
    sink(&mut phy)
        .faults
        .push_back((CONFIGURE, Inject::Silence));
    let mut actions = vec![];
    let mut bus = ();
    let mut worker = port.worker(&mut phy, &mut bus, &hal);
    let mut session = hal.run(worker.discover_display(ACTIVE)).unwrap();
    let r = hal.run(
        worker.start_display(&mut session, &mut async |_, (), action| {
            actions.push(action);
            Ok(())
        }),
    );
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Vendor,
            ..
        })
    ));
    assert_eq!(actions, [Action::Isolate]);
    assert_eq!(session.state(), State::Changing);
    assert!(!session.hpd());
    assert_eq!(
        hal.run(worker.release_display(&mut session, &mut async |_, (), _| Ok(()))),
        Err(Invalid::State.into())
    );
    hal.run(
        worker.stop_display(&mut session, &mut async |_, (), action| {
            actions.push(action);
            Ok(())
        }),
    )
    .unwrap();
    assert_eq!(actions, [Action::Isolate, Action::Isolate, Action::Usb]);
    assert_eq!(cable(&mut phy).entered, None);
}

#[test]
fn lost_sink_status_and_failed_routing_do_not_publish_hpd() {
    let (hal, mut port, mut phy) = setup(false);
    sink(&mut phy).status = 0;
    let mut session = hal
        .run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(DIRECT),
        )
        .unwrap();
    hal.run(
        port.worker(&mut phy, &mut (), &hal)
            .start_display(&mut session, &mut async |_, (), _| panic!("sink absent")),
    )
    .unwrap();
    assert_eq!(session.state(), State::Entered);
    sink(&mut phy).status = 0x182;
    let mut actions = vec![];
    let mut bus = ();
    let mut worker = port.worker(&mut phy, &mut bus, &hal);
    let r = hal.run(
        worker.refresh_display(&mut session, &mut async |_, (), action| {
            actions.push(action);
            if let Action::Display(_) = action {
                Err(Kind::Device)
            } else {
                Ok(())
            }
        }),
    );
    assert_eq!(r, Err(Fault::Route(Kind::Device).into()));
    assert!(session.pin().is_none() && !session.hpd());
    assert_eq!(actions, [Action::Isolate, Action::Display(Pin::C)]);
    assert_eq!(
        hal.run(worker.stop_display(&mut session, &mut async |_, (), _| Err(Kind::Gone))),
        Err(Error::Gone)
    );
    assert!(worker.port().in_mode());
    hal.run(worker.stop_display(&mut session, &mut async |_, (), _| Ok(())))
        .unwrap();
}

#[test]
fn cancelled_hpd_and_cancelled_vdm_recover_on_distinct_paths() {
    for during_hpd in [true, false] {
        let (hal, mut port, mut phy) = setup(false);
        if !during_hpd {
            sink(&mut phy)
                .faults
                .push_back((CONFIGURE, Inject::Silence));
        }
        let mut actions = vec![];
        let mut bus = ();
        let mut worker = port.worker(&mut phy, &mut bus, &hal);
        let mut session = hal.run(worker.discover_display(DIRECT)).unwrap();
        let r = hal.run_within(
            us(1),
            worker.start_display(&mut session, &mut async |_, (), action| {
                actions.push(action);
                if action == HIGH {
                    wait::delay(&hal, us(4)).await;
                }
                Ok(())
            }),
        );
        assert!(r.is_none());
        assert_eq!(session.state(), State::Changing);
        if during_hpd {
            hal.run(
                worker.stop_display(&mut session, &mut async |_, (), action| {
                    actions.push(action);
                    Ok(())
                }),
            )
            .unwrap();
            assert_eq!(actions[2..], [HIGH, LOW, Action::Isolate, Action::Usb]);
        } else {
            hal.run(worker.reset(Reset::Hard)).unwrap();
            hal.run(
                worker.release_display(&mut session, &mut async |_, (), action| {
                    actions.push(action);
                    Ok(())
                }),
            )
            .unwrap();
            assert_eq!(actions, [Action::Isolate, Action::Isolate]);
        }
        assert_eq!(session.state(), State::Closed);
        assert!(!worker.port().in_mode());
    }
}

#[test]
fn stale_discovery_cannot_start_on_a_new_attachment() {
    let (hal, mut port, mut phy) = setup(false);
    let mut session = hal
        .run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(DIRECT),
        )
        .unwrap();
    port.detach(&hal);
    let mut phy = Model::source({
        let mut p = Partner::default();
        p.roles.host = false;
        p
    });
    let mut bus = ();
    let mut worker = port.worker(&mut phy, &mut bus, &hal);
    hal.run(worker.attach(false, true, false)).unwrap();
    hal.run(worker.discover(false)).unwrap();
    let fixed = worker.port().best_fixed(0).unwrap();
    hal.run(worker.request(fixed)).unwrap();
    assert_eq!(
        hal.run(worker.start_display(&mut session, &mut async |_, (), _| Ok(()))),
        Err(Invalid::State.into())
    );
    assert_eq!(commands(&phy), []);
}

#[test]
fn removal_at_each_display_phy_operation() {
    let run = |remove: Option<usize>| {
        let (hal, mut port, mut phy) = setup(true);
        let before = phy.accesses;
        phy.remove_at = remove.map(|v| v + before);
        let result: charger::Result<()> = hal.run(async {
            let mut bus = ();
            let mut worker = port.worker(&mut phy, &mut bus, &hal);
            let mut session = worker.discover_display(ACTIVE).await?;
            worker
                .start_display(&mut session, &mut async |_, (), _| Ok(()))
                .await?;
            worker
                .stop_display(&mut session, &mut async |_, (), _| Ok(()))
                .await
        });
        (result, phy.accesses - before)
    };
    let (ok, n) = run(None);
    ok.unwrap();
    println!("{n} PHY operations");
    for k in 1..=n {
        assert_eq!(run(Some(k)), (Err(Error::Gone), k));
    }
}

fn measure(label: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{label} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn command_placement() {
    let (hal, mut port, mut phy) = setup(true);
    let mut session = hal
        .run(
            port.worker(&mut phy, &mut (), &hal)
                .discover_display(ACTIVE),
        )
        .unwrap();
    let mut bus = ();
    let mut worker = port.worker(&mut phy, &mut bus, &NopHal);
    measure("discover_display", worker.discover_display(ACTIVE));
    measure(
        "start_display",
        worker.start_display(&mut session, &mut async |_, (), _| Ok(())),
    );
    measure(
        "refresh_display",
        worker.refresh_display(&mut session, &mut async |_, (), _| Ok(())),
    );
    measure(
        "stop_display",
        worker.stop_display(&mut session, &mut async |_, (), _| Ok(())),
    );
}
