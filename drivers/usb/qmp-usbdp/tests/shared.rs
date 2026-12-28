//! The SM8850's combo PHY with its two drivers: this one for USB and the
//! common block, `qcom-dp` for the DP PLL and lanes at 0x3000. One model
//! joins both halves, their shared power domain and the common block.
#![allow(clippy::decimal_bitwise_operands)]
use hw::{Window, time::ms};
use qcom_dp::{Fault, Lanes, Pin, Rate, Request};
use qcom_dp_model::{Board, Monitor, PHY, link};
use qmp_usbdp::{
    Config, Controller, Error, Mode, Orientation, Resource, Route, State, Unsupported, Wake, Write,
};
use qmp_usbdp_model::{ModelConfig, QmpModel};
use sim::{Ctx, DMA_BASE, Device, Interruption, Sim, SimMmio, Width};

/// The DP half in the PHY's window. linux: `dp_pll` in `dp_display@9ad2000`.
const DP_HALF: usize = 0x3000;
/// The DP controller, placed behind the PHY here.
const LINK: usize = 0x8000;
const PROGRAM: &[Write] = &[Write::new(0x1000, 0xc0), Write::new(0x2144, 0)];

struct Combo {
    usb: QmpModel,
    dp: Board,
    errors: Vec<&'static str>,
}
impl Combo {
    fn new() -> Self {
        Self {
            usb: QmpModel::new(ModelConfig {
                layout: qmp_usbdp::Layout::SM8850,
                ..ModelConfig::default()
            }),
            dp: Board::new(Monitor::new(link(Rate::Hbr3, Lanes::Four))),
            errors: vec![],
        }
    }
    /// Whatever stops the common block stops the DP half.
    fn couple(&mut self) {
        if !self.usb.dp_usable() {
            self.dp.phy_lost();
        }
    }
    fn vote(&mut self, resource: Resource, on: bool) -> bool {
        if self.usb.held(resource) == on {
            return true;
        }
        let done = self.usb.resource(resource, on);
        self.couple();
        done
    }
    fn request(&mut self, cx: &Ctx, request: Request) -> bool {
        if let Request::Power(on) = request {
            self.usb.power_peer(on);
        }
        self.dp.resource(cx.now(), request)
    }
    #[track_caller]
    fn clean(&self) {
        assert_eq!(self.usb.violations(), 0);
        assert_eq!(self.dp.errors, [""; 0]);
        assert_eq!(self.errors, [""; 0]);
    }
}
impl Device for Combo {
    fn mmio_read(&mut self, cx: &mut Ctx, at: usize, width: Width) -> u64 {
        if at >= LINK {
            self.dp.mmio_read(cx, at - LINK, width)
        } else if at >= DP_HALF {
            if !self.usb.dp_usable() {
                self.errors.push("DP half used without the common block");
            }
            self.dp.mmio_read(cx, at - DP_HALF + PHY, width)
        } else {
            self.usb.mmio_read(cx, at, width)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, at: usize, width: Width, value: u64) {
        if at >= LINK {
            self.dp.mmio_write(cx, at - LINK, width, value);
        } else if at >= DP_HALF {
            if !self.usb.dp_usable() {
                self.errors.push("DP half used without the common block");
            }
            let place = at - DP_HALF;
            // The lane swap of the PLL and of the common block must agree.
            if place == qcom_dp::regs::DP_PHY_MODE.offset && (value == 0x4c) != self.usb.flipped() {
                self.errors.push("halves disagree about the orientation");
            }
            self.dp.mmio_write(cx, place + PHY, width, value);
        } else {
            self.usb.mmio_write(cx, at, width, value);
            self.couple();
        }
    }
}

type S = Sim<Combo>;
type Usb = Controller<'static, SimMmio<Combo>>;
type Dp = qcom_dp::Controller<Window<SimMmio<Combo>>, Window<SimMmio<Combo>>>;

fn world(pin: Pin, flipped: bool) -> (S, Usb, Dp) {
    let s = Sim::new(Combo::new(), DMA_BASE);
    let usb = Controller::new(s.mmio(), Config::sm8850(PROGRAM)).unwrap();
    let dp = qcom_dp::Controller::new(
        Window::new(s.mmio(), LINK),
        Window::new(s.mmio(), DP_HALF),
        qcom_dp::Config::canoe(pin, flipped),
    )
    .unwrap();
    (s, usb, dp)
}
#[track_caller]
fn go<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(10_000), f).expect("bounded")
}
fn votes(s: &S) -> impl AsyncFnMut(Resource, bool) -> bool {
    async move |resource, on| s.with_device(|m, _| m.vote(resource, on))
}
/// The Type-C owner's side of the display requests.
fn requests(s: &S, flipped: bool) -> impl AsyncFnMut(Request) -> bool {
    async move |request| {
        if request == Request::Exclusive {
            // USB has to leave first.
            if s.with_device(|m, _| m.usb.usb_running()) {
                return false;
            }
            return s.with_device(|m, cx| m.request(cx, request))
                && qcom_dp::exclusive(&s.mmio(), flipped).is_ok();
        }
        s.with_device(|m, cx| m.request(cx, request))
    }
}
const fn route(mode: Mode, flipped: bool) -> Route {
    Route {
        mode,
        orientation: if flipped {
            Orientation::Reverse
        } else {
            Orientation::Normal
        },
    }
}
#[track_caller]
fn train(s: &S, dp: &mut Dp, flipped: bool, lanes: Lanes) {
    let mut op = requests(s, flipped);
    go(s, dp.start(s, &mut op)).unwrap();
    go(s, dp.probe(s)).unwrap();
    let t = go(s, dp.train(s, &mut op)).unwrap();
    assert_eq!((t.link.lanes, t.link.rate), (lanes, Rate::Hbr3));
    linked(s, dp);
}
/// The trained link still runs, seen from the driver and the sink.
#[track_caller]
fn linked(s: &S, dp: &mut Dp) {
    assert!(s.with_device(|m, cx| m.dp.phy_running(cx.now())));
    let lanes = dp.trained().unwrap().link.lanes;
    assert!(go(s, dp.status(s)).unwrap().equalized(lanes));
    s.with_device(|m, _| m.clean());
}

#[test]
fn usb_comes_and_goes_beside_a_two_lane_display() {
    for flipped in [false, true] {
        let (s, mut usb, mut dp) = world(Pin::D, flipped);
        let mut set = votes(&s);
        go(&s, usb.start(&s, &mut set, route(Mode::UsbCombo, flipped))).unwrap();
        usb.share_dp(true).unwrap();
        train(&s, &mut dp, flipped, Lanes::Two);
        assert!(usb.usb_ready().unwrap());

        // Bus suspend drops the USB votes, not the display's.
        for wake in [Wake::SuperSpeed, Wake::HostIdle] {
            go(&s, usb.suspend(&s, &mut set, wake)).unwrap();
            linked(&s, &mut dp);
            go(&s, usb.resume(&s, &mut set)).unwrap();
            assert!(usb.usb_ready().unwrap());
        }
        // A role change restarts USB under the running link.
        for _ in 0..2 {
            go(&s, usb.stop(&s, &mut set)).unwrap();
            linked(&s, &mut dp);
            let shared = route(Mode::ExternalDp, flipped);
            go(&s, usb.start(&s, &mut set, shared)).unwrap();
            assert!(usb.usb_ready().unwrap());
            linked(&s, &mut dp);
        }
        // The display leaves first, then USB takes the block down.
        go(&s, dp.stop(&s, &mut requests(&s, flipped))).unwrap();
        assert!(usb.usb_ready().unwrap());
        usb.share_dp(false).unwrap();
        assert_eq!(usb.route(), Some(route(Mode::UsbCombo, flipped)));
        go(&s, usb.stop(&s, &mut set)).unwrap();
        s.with_device(|m, _| {
            m.clean();
            assert!(!m.usb.dp_usable());
            assert_eq!(m.usb.votes(), []);
            assert_eq!(m.dp.held, qcom_dp_model::Held::NONE);
        });
    }
}

#[test]
fn an_unannounced_stop_would_take_the_display_down() {
    let (s, mut usb, mut dp) = world(Pin::D, false);
    let mut set = votes(&s);
    go(&s, usb.start(&s, &mut set, route(Mode::UsbCombo, false))).unwrap();
    train(&s, &mut dp, false, Lanes::Two);
    go(&s, usb.stop(&s, &mut set)).unwrap();
    s.with_device(|m, cx| {
        assert!(!m.dp.phy_running(cx.now()));
        assert!(m.dp.errors.contains(&"PHY lost under a running link"));
    });
}

#[test]
fn a_four_lane_display_takes_the_phy_and_gives_it_back() {
    for flipped in [false, true] {
        let (s, mut usb, mut dp) = world(Pin::C, flipped);
        let mut set = votes(&s);
        let combo = route(Mode::UsbCombo, flipped);
        go(&s, usb.start(&s, &mut set, combo)).unwrap();
        // USB still runs, so its owner refuses.
        assert_eq!(
            go(&s, dp.start(&s, &mut requests(&s, flipped))),
            Err(Fault::Provider(Request::Exclusive).into())
        );
        assert!(usb.usb_ready().unwrap());
        go(&s, dp.stop(&s, &mut requests(&s, flipped))).unwrap();

        go(&s, usb.stop(&s, &mut set)).unwrap();
        train(&s, &mut dp, flipped, Lanes::Four);
        // The lanes are gone: USB finds that out without touching them.
        assert_eq!(
            go(
                &s,
                usb.start(&s, &mut set, route(Mode::ExternalDp, flipped))
            ),
            Err(Error::Unsupported(Unsupported::Route))
        );
        go(&s, usb.stop(&s, &mut set)).unwrap();
        linked(&s, &mut dp);

        go(&s, dp.stop(&s, &mut requests(&s, flipped))).unwrap();
        go(&s, usb.start(&s, &mut set, combo)).unwrap();
        assert!(usb.usb_ready().unwrap());
        // And back to two lanes with the same plug.
        usb.share_dp(true).unwrap();
        let mut two = qcom_dp::Controller::new(
            Window::new(s.mmio(), LINK),
            Window::new(s.mmio(), DP_HALF),
            qcom_dp::Config::canoe(Pin::D, flipped),
        )
        .unwrap();
        train(&s, &mut two, flipped, Lanes::Two);
        go(&s, two.stop(&s, &mut requests(&s, flipped))).unwrap();
        usb.share_dp(false).unwrap();
        go(&s, usb.stop(&s, &mut set)).unwrap();
        s.with_device(|m, _| m.clean());
    }
}

#[test]
fn an_interrupted_usb_restart_never_reaches_the_display() {
    let run = |nth| {
        let (s, mut usb, mut dp) = world(Pin::D, true);
        go(
            &s,
            usb.start(&s, &mut votes(&s), route(Mode::UsbCombo, true)),
        )
        .unwrap();
        usb.share_dp(true).unwrap();
        train(&s, &mut dp, true, Lanes::Two);
        let mut cut = Interruption::new(nth);
        let mut set = async |resource, on| {
            cut.around(|| s.with_device(|m, _| m.vote(resource, on)))
                .await
        };
        let outcome = s.run_within(ms(50), async {
            usb.suspend(&s, &mut set, Wake::Receiver).await?;
            usb.resume(&s, &mut set).await?;
            usb.stop(&s, &mut set).await?;
            usb.start(&s, &mut set, route(Mode::ExternalDp, true)).await
        });
        if let Some(result) = outcome {
            result.unwrap();
        }
        linked(&s, &mut dp);
        go(&s, usb.stop(&s, &mut votes(&s))).unwrap();
        assert_eq!(usb.state(), State::Stopped);
        linked(&s, &mut dp);
        go(&s, dp.stop(&s, &mut requests(&s, true))).unwrap();
        s.with_device(|m, _| m.clean());
        cut.count()
    };
    let boundaries = run(0);
    println!("{boundaries} USB boundaries beside the display");
    for nth in 1..=boundaries {
        run(nth);
    }
}

#[test]
fn only_a_running_combo_route_can_be_shared() {
    let (s, mut usb, _) = world(Pin::D, false);
    let mut set = votes(&s);
    assert!(usb.share_dp(true).is_err());
    usb.share_dp(false).unwrap();
    go(&s, usb.start(&s, &mut set, route(Mode::Usb, false))).unwrap();
    assert!(usb.share_dp(true).is_err());
    go(&s, usb.stop(&s, &mut set)).unwrap();
    go(&s, usb.start(&s, &mut set, route(Mode::UsbCombo, false))).unwrap();
    go(&s, usb.suspend(&s, &mut set, Wake::Receiver)).unwrap();
    assert!(usb.share_dp(true).is_err());
    go(&s, usb.resume(&s, &mut set)).unwrap();
    usb.share_dp(true).unwrap();
    usb.share_dp(true).unwrap();
    go(&s, usb.suspend(&s, &mut set, Wake::Receiver)).unwrap();
    // The display may leave while USB sleeps.
    usb.share_dp(false).unwrap();
    go(&s, usb.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| {
        m.clean();
        assert!(!m.usb.held(Resource::Domain));
    });
}
