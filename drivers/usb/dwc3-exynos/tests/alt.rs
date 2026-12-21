//! A TCPCI PD host drives a negotiated Type-C link. All controllers
//! use separate virtual hardware clocks and synthetic resources.
#[path = "common/children.rs"]
mod children;
mod common;
use charger::{
    alt::{Action, Config, Retries, State},
    pd::{Event, Port},
};
use charger_model::{Partner, display::Display as Peer};
use children::{Children, Combo, combo};
use common::{HOST, clean, world};
use dp::{
    Link, Rate,
    alt::{Capability, Pin},
    dpcd,
};
use dwc3_exynos::{Request, Resource, Route};
use exynos_dp::{Controller as Source, Depth, Request as Operation, Video};
use exynos_dp_model::{LinkModel, ModelConfig};
use exynos_usbdrd::{Display, Mux};
use exynos_usbdrd_model::PhyModel;
use fb::Edid;
use hw::Kind;
use i2c_model::SimI2c;
use max77759::{Controller as Tcpc, Mode, Orientation, aux, policy::Link as Pd, regs};
use max77759_model::{ADDRESS, CONFIG, Port as Model, Target};
use regulator::{Level, Manager};
use s2mpg14::{
    Chip::S2mpg14 as Main,
    Rail,
    supply::{Levels, Power, Switch, Voltage},
};
use sim::{DMA_BASE, FlatRegs, Sim, SimMmio};
use usb::wire::ch9::Speed;

type Clock = Sim<FlatRegs>;
type Phy = Sim<PhyModel>;
type Connector<'a> = Pd<'a, fn(max77759::Irq)>;

struct Panel {
    link: Sim<LinkModel>,
    ctrl: Source<SimMmio<LinkModel>>,
    pin: Pin,
}
impl Panel {
    fn new(pin: Pin) -> Self {
        let link = Sim::new(LinkModel::new(ModelConfig::default()), DMA_BASE);
        let source = Link::new(Rate::Hbr3, pin.lanes());
        let ctrl = Source::new(link.mmio(), exynos_dp::Config::new(pin, source)).unwrap();
        Self { link, ctrl, pin }
    }
    fn reservation<'a>(
        p: &'a Phy,
        phy: &'a mut Combo,
        s: &'a Sim<LinkModel>,
        pin: Pin,
    ) -> impl AsyncFnMut(Operation) -> bool + 'a {
        async move |op| {
            match op {
                Operation::Configure(link) => p
                    .run(phy.configure_dp(
                        p,
                        Display {
                            pin,
                            link,
                            boost: false,
                        },
                    ))
                    .unwrap(),
                Operation::Activate => p.run(phy.activate_dp(p)).unwrap(),
                Operation::Drive(levels) => p.run(phy.drive(p, levels)).unwrap(),
                Operation::Reserve(lanes, false) => {
                    assert_eq!(lanes, pin);
                    p.run(phy.leave_dp(p)).unwrap();
                }
                Operation::Reserve(lanes, true) => assert_eq!(lanes, pin),
                Operation::Power(_) => {}
            }
            s.with_device(|m, cx| m.resource(cx.now(), op))
        }
    }
    fn prepare(&mut self, p: &Phy, phy: &mut Combo) {
        let s = &self.link;
        let mut op = Self::reservation(p, phy, s, self.pin);
        s.run(self.ctrl.start(s, &mut op)).unwrap();
    }
    fn hotplug(&mut self, p: &Phy, phy: &mut Combo, high: bool, irq: bool) {
        let s = &self.link;
        if !high {
            assert!(!irq);
            self.ctrl.stop_video(s).unwrap();
            return;
        }
        if self.ctrl.state() != exynos_dp::State::Running {
            s.run(self.ctrl.probe(s)).unwrap();
            let mut block = [0; 128];
            s.run(self.ctrl.read_edid(s, 0, &mut block)).unwrap();
            let mode = Edid::new(&block[..]).unwrap().preferred_mode().unwrap();
            let trained = s
                .run(
                    self.ctrl
                        .train(s, &mut Self::reservation(p, phy, s, self.pin)),
                )
                .unwrap();
            assert_eq!(trained.link.lanes, self.pin.lanes());
            assert_eq!(trained.link, phy.display().unwrap().link);
            s.run(self.ctrl.video(s, Video::rgb(mode, Depth::Eight), None))
                .unwrap();
        }
        if irq {
            s.with_device(|m, _| {
                m.sink_mut()
                    .write(dpcd::DEVICE_SERVICE_IRQ_VECTOR_ESI0, &[4, 0, 0]);
            });
            let service = s.run(self.ctrl.service(s)).unwrap();
            assert_eq!(service.action, exynos_dp::Action::Stable);
            assert!(service.authentication());
            assert_eq!(s.run(self.ctrl.service(s)).unwrap().irq, 0);
        }
    }
    fn end(mut self, p: &Phy, phy: &mut Combo) {
        let s = &self.link;
        assert_ne!(self.ctrl.state(), exynos_dp::State::Running);
        s.run(
            self.ctrl
                .stop(s, &mut Self::reservation(p, phy, s, self.pin)),
        )
        .unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.held(), (false, None));
            assert!(m.violations().is_empty(), "{:?}", m.violations());
        });
    }
}

struct Data {
    s: common::S,
    wrapper: common::C,
    usb: Children,
    p: Phy,
    phy: Combo,
    display: Option<Panel>,
}
impl Data {
    fn new() -> Self {
        let (s, wrapper) = world();
        let (p, phy) = combo();
        let usb = Children::new(&s);
        Self {
            s,
            wrapper,
            usb,
            p,
            phy,
            display: None,
        }
    }
    fn route(&mut self, route: Option<Route>) {
        let Self {
            s,
            wrapper,
            usb,
            p,
            phy,
            display,
        } = self;
        let mut op = async |req: Request| {
            usb.apply(s, p, phy, req).await;
            if req.resource == Resource::Display {
                if req.enable {
                    let pin = req.route.display.unwrap();
                    let mut panel = Panel::new(pin);
                    panel.prepare(p, phy);
                    assert!(display.replace(panel).is_none());
                } else {
                    display.take().unwrap().end(p, phy);
                }
            }
            true
        };
        s.run(wrapper.switch(s, &mut op, route)).unwrap();
        assert_eq!(wrapper.route(), route);
        if let Some(route) = route {
            assert_eq!(wrapper.pipe_enabled(), route.pipe());
            assert_eq!(phy.display().map(|v| v.pin), route.display);
            if route.display.is_some() {
                assert_eq!(phy.mux(), if route.four() { Mux::Dp } else { Mux::UsbDp });
                assert_eq!(
                    route.effective().unwrap().maximum,
                    if route.four() {
                        Speed::High
                    } else {
                        Speed::Super
                    }
                );
            }
        } else {
            clean(s);
            p.with_device(|m, _| {
                assert_eq!(m.violations(), 0);
                assert_eq!(m.votes(), 0);
            });
        }
    }
}

fn target(b: &mut SimI2c) -> &mut Model {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}
fn peer(b: &mut SimI2c) -> &mut Partner {
    target(b).partner.as_mut().unwrap()
}

fn connect(h: &Clock, line: Orientation, cable: bool) -> (SimI2c, Tcpc, Port) {
    let mut source = Partner::default();
    source.roles.host = false;
    source.display = Some(Peer::new(&[0x000c_0045], 0x92));
    source.cable = cable.then(|| Peer::new(&[0x000c_0004], 0));
    source.advertise();
    let mut model = Model::default();
    model.vbus(5000);
    model.regs[regs::CC_STATUS as usize] = if line == Orientation::Cc1 { 0x13 } else { 0x1c };
    model.partner = Some(source);
    let mut bus = SimI2c::new(model.bus());
    let mut ctrl = Tcpc::new(CONFIG);
    h.run(ctrl.start(&mut bus, h)).unwrap();
    h.run(ctrl.role(&mut bus, h, Mode::Sink)).unwrap();
    h.run(ctrl.orient(&mut bus, h, line)).unwrap();
    h.run(ctrl.vconn(&mut bus, h, cable)).unwrap();
    let mut port = Port::new(charger_model::config()).unwrap();
    {
        let mut phy = Pd {
            controller: &mut ctrl,
            line,
            cable,
            notify: |_| {},
        };
        let mut w = port.worker(&mut phy, &mut bus, h);
        h.run(w.attach(false, true, cable)).unwrap();
        h.run(w.discover(false)).unwrap();
        let fixed = w.port().best_fixed(0).unwrap();
        h.run(w.request(fixed)).unwrap();
    }
    (bus, ctrl, port)
}

const RAIL: Rail = Rail::Ldo(7);
const LOW: Voltage = Voltage {
    min_uv: 2_010_000,
    max_uv: 3_350_000,
    rate: Some(1000),
};
const TABLE: [Voltage; 2] = [
    LOW,
    Voltage {
        min_uv: 3_045_000,
        ..LOW
    },
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Scenario {
    Direct,
    Cable,
    PowerFault,
}
fn exercise(line: Orientation, scenario: Scenario) {
    let cable = scenario == Scenario::Cable;
    let detach = cable;
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut bus, mut tcpc, mut port) = connect(&h, line, cable);
    let mut pd: Connector<'_> = Pd {
        controller: &mut tcpc,
        line,
        cable,
        notify: |_| {},
    };
    let mut pmic = s2mpg14::Controller::new(s2mpg14_model::config(Main));
    let mut supply_bus = SimI2c::new(s2mpg14_model::bus(Main));
    h.run(pmic.start(&mut supply_bus, &h)).unwrap();
    let mut power = Power {
        pmic: &mut pmic,
        bus: &mut supply_bus,
    };
    let mut votes = Manager::<2>::new();
    let mut levels = Levels::new(
        Switch::new(Main, RAIL, s2mpg14::Mode::Normal).unwrap(),
        &TABLE,
    )
    .unwrap();
    h.run(votes.port(&mut levels, 0).unwrap().level(&mut power, &h, 1))
        .unwrap();
    let mut sbu = aux::Mux::new(aux::Config::internal(2)).unwrap();
    let host = Route {
        orientation: line,
        ..HOST
    };
    let mut data = Data::new();
    data.route(Some(host));
    let cfg = Config {
        preference: &[Pin::C, Pin::D],
        source: Capability(0x0c46),
        active_cable: cable,
        retries: Retries::LINUX,
    };
    let mut mode = h
        .run(port.worker(&mut pd, &mut bus, &h).discover_display(cfg))
        .unwrap();
    if scenario == Scenario::PowerFault {
        // Drop the selector write that would raise the shared supply.
        s2mpg14_model::bank(&mut power.bus.bus, s2mpg14::bank::PM).ignore =
            Some(Main.descriptor(RAIL).unwrap().selector);
    }
    let mut applied = Vec::new();
    let mut route = async |link: &mut Connector<'_>, b: &mut SimI2c, action: Action| {
        votes
            .recover(&mut levels, &mut power, &h)
            .await
            .map_err(|e| e.kind())?;
        let mut vote = votes.port(&mut levels, 1).unwrap();
        let mut pins = ();
        let mut mux = sbu.bind(&mut pins, &mut vote, &mut power);
        match action {
            Action::Isolate => {
                let attached = link
                    .controller
                    .status(b, &h)
                    .await
                    .map_err(|e| e.kind())?
                    .present();
                data.route(host.isolated().filter(|_| attached));
                mux.isolate(link.controller, b, &h)
                    .await
                    .map_err(|e| e.kind())?;
            }
            Action::Display(pin) => {
                let source = peer(b);
                assert_eq!(source.display.as_ref().unwrap().pin, Some(pin));
                if cable {
                    assert_eq!(source.cable.as_ref().unwrap().pin, Some(pin));
                }
                mux.enable(link.controller, b, &h, line)
                    .await
                    .map_err(|e| e.kind())?;
                data.route(Some(Route {
                    display: Some(pin),
                    ..host
                }));
            }
            Action::Usb => data.route(Some(host)),
            Action::Hotplug { high, irq } => {
                assert_eq!(sbu.state(), aux::State::Active(line));
                data.display
                    .as_mut()
                    .unwrap()
                    .hotplug(&data.p, &mut data.phy, high, irq);
            }
        }
        let dp = data.display.is_some();
        let bits = if !dp {
            0
        } else if line == Orientation::Cc1 {
            0x80
        } else {
            0xc0
        };
        assert_eq!(target(b).regs[regs::VENDOR_SBUSW_CTRL as usize], bits);
        let uv = power
            .pmic
            .voltage(power.bus, &h, RAIL)
            .await
            .map_err(|e| e.kind())?
            .uv;
        assert_eq!(uv, if dp { 3_050_000 } else { 2_025_000 });
        applied.push(action);
        Ok::<(), Kind>(())
    };
    let result = h.run(
        port.worker(&mut pd, &mut bus, &h)
            .start_display(&mut mode, &mut route),
    );
    if scenario == Scenario::PowerFault {
        assert_eq!(result, Err(charger::Fault::Route(Kind::Device).into()));
        assert_eq!(mode.state(), State::Changing);
        assert!(mode.pin().is_none() && !mode.hpd());
        assert_eq!(peer(&mut bus).display.as_ref().unwrap().pin, Some(Pin::D));
        h.run(
            port.worker(&mut pd, &mut bus, &h)
                .stop_display(&mut mode, &mut route),
        )
        .unwrap();
        assert_eq!(peer(&mut bus).display.as_ref().unwrap().entered, None);
        assert_eq!(applied, [Action::Isolate, Action::Isolate, Action::Usb]);
    } else {
        result.unwrap();
        assert_eq!(mode.pin(), Some(Pin::D));
        assert!(mode.hpd());
        let statuses: &[u32] = if detach {
            &[0x182]
        } else {
            &[0x182, 0x22, 0x82, 0x40]
        };
        for &status in statuses {
            assert!(peer(&mut bus).attention(status));
            let mut worker = port.worker(&mut pd, &mut bus, &h);
            let Some(Event::Packet(frame)) = h.run(worker.poll()).unwrap() else {
                panic!("Attention")
            };
            h.run(worker.display_attention(&mut mode, &frame, &mut route))
                .unwrap();
            if status == 0x82 {
                assert_eq!(mode.pin(), Some(Pin::C));
            }
        }
        if detach {
            target(&mut bus).regs[regs::CC_STATUS as usize] = 0;
            target(&mut bus).vbus(0);
            let n = target(&mut bus).tx.len();
            port.detach(&h);
            h.run(
                port.worker(&mut pd, &mut bus, &h)
                    .release_display(&mut mode, &mut route),
            )
            .unwrap();
            assert_eq!(target(&mut bus).tx.len(), n);
        }
    }
    assert_eq!(mode.state(), State::Closed);
    assert_eq!(sbu.state(), aux::State::Isolated);
    assert_eq!(votes.demand(), 1);
    assert_eq!(
        applied.contains(&Action::Hotplug {
            high: true,
            irq: true
        }),
        scenario != Scenario::PowerFault
    );
    assert_eq!(
        applied.last(),
        Some(&if detach { Action::Isolate } else { Action::Usb })
    );
    assert_eq!(
        data.usb.roles.len(),
        if scenario == Scenario::Direct { 7 } else { 3 }
    );
    assert!(data.usb.roles.iter().all(|r| *r == dwc3::Role::Host));
    data.route(None);
    h.run(votes.port(&mut levels, 0).unwrap().level(&mut power, &h, 0))
        .unwrap();
    assert_eq!(
        h.run(power.pmic.mode(power.bus, &h, RAIL)).unwrap(),
        s2mpg14::Mode::Off
    );
    h.run(tcpc.stop(&mut bus, &h)).unwrap();
}

#[test]
fn powered_host_direct_partner_changes_assignments() {
    exercise(Orientation::Cc1, Scenario::Direct);
}
#[test]
fn active_cable_reverse_orientation_and_detach() {
    exercise(Orientation::Cc2, Scenario::Cable);
}
#[test]
fn power_failure_keeps_usb_and_exits_unusable_assignment() {
    exercise(Orientation::Cc1, Scenario::PowerFault);
}
