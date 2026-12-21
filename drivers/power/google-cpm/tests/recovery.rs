//! Interrupted or malformed provider transactions.
use charger::{
    Buck, Cycle, Envelope, Input, Mode, Phase, Point, Pump, Reduction, Route, Source, Step,
};
use charger_model::path::{self, Action, Log};
use core::{future::pending, pin::pin};
use google_cpm::{Controller, Error, Fault, Hardware, Intent, Invalid, Recovery, State};
use google_cpm_model::{FIXED, PRESET, Rig, TEST, clock, request};
use hw::{Diag, Kind, Sleep, exec::step, time::ms};

struct Pause<T> {
    target: T,
    cut: usize,
}
async fn pause<T>(log: &Log, cut: usize, result: Result<T, Kind>) -> Result<T, Kind> {
    if log.actions.len() == cut {
        pending().await
    } else {
        result
    }
}
impl Buck<Log> for Pause<path::Buck> {
    type Error = Kind;
    async fn route<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        h: &H,
        r: Route,
    ) -> Result<(), Kind> {
        let result = self.target.route(b, h, r).await;
        pause(b, self.cut, result).await
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Log, h: &H) -> Result<(), Kind> {
        let result = self.target.check(b, h).await;
        pause(b, self.cut, result).await
    }
}
impl Pump<Log> for Pause<path::Pump> {
    type Error = Kind;
    async fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        h: &H,
        e: Envelope,
        t: Cycle,
    ) -> Result<Point, Kind> {
        let result = self.target.prepare(b, h, e, t).await;
        pause(b, self.cut, result).await
    }
    async fn enable<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        h: &H,
        p: Point,
    ) -> Result<(), Kind> {
        let result = self.target.enable(b, h, p).await;
        pause(b, self.cut, result).await
    }
    async fn step<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        h: &H,
        p: Point,
    ) -> Result<Step, Kind> {
        let result = self.target.step(b, h, p).await;
        pause(b, self.cut, result).await
    }
    async fn reduce<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        h: &H,
        p: Point,
    ) -> Result<Option<Reduction>, Kind> {
        let result = self.target.reduce(b, h, p).await;
        pause(b, self.cut, result).await
    }
    async fn stop<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Log, h: &H) -> Result<(), Kind> {
        let result = self.target.stop(b, h).await;
        pause(b, self.cut, result).await
    }
}
impl Source<Log> for Pause<path::Source> {
    type Error = Kind;
    fn envelope(&self) -> Result<Envelope, Kind> {
        self.target.envelope()
    }
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Log,
        h: &H,
        m: Mode,
    ) -> Result<Point, Kind> {
        let result = self.target.set(b, h, m).await;
        pause(b, self.cut, result).await
    }
    async fn check<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Log, h: &H) -> Result<Point, Kind> {
        let result = self.target.check(b, h).await;
        pause(b, self.cut, result).await
    }
}
fn cancel(cut: usize, hold: bool) -> usize {
    let h = clock();
    let rig = Rig::default();
    let mut b = rig.log;
    let mut primary = Pause {
        target: rig.primary,
        cut,
    };
    let mut pump = Pause {
        target: rig.pump,
        cut,
    };
    let mut src = Pause {
        target: rig.usb,
        cut,
    };
    let mut c = Controller::new(TEST).unwrap();
    let mut path = Hardware::single(&mut b, &mut primary, &mut pump, Input::Usb, Some(&mut src));
    let req = request(h.now(), Input::Usb);
    {
        let task = pin!(async {
            path.start(&mut c, &h, None).await.unwrap();
            let up = path.service(&mut c, &h, req).await.unwrap();
            h.advance(up.next.unwrap().since(h.now()));
            let next = path.service(&mut c, &h, req).await.unwrap();
            assert_eq!(next.phase, Some(Phase::Current));
            if hold {
                let held = google_cpm::Request {
                    intent: Intent::Hold,
                    ..req
                };
                let paused = path.service(&mut c, &h, held).await.unwrap();
                assert!(matches!(
                    paused.route,
                    Route::System {
                        input: Input::Usb,
                        ..
                    }
                ));
                assert_eq!(paused.state, State::Buck);
                assert_eq!(c.pending(), None);
            }
            path.stop(&mut c, &h).await.unwrap();
        });
        let poll = step(task);
        if cut == 0 {
            assert!(poll.is_ready());
        } else {
            assert!(poll.is_pending());
        }
    }
    if cut == 0 {
        return path.bus.actions.len();
    }
    assert_eq!(path.bus.actions.len(), cut);
    assert_eq!(c.state(), State::Changing);
    let programmed = path
        .bus
        .actions
        .iter()
        .any(|a| matches!(a, Action::Set(Mode::Programmable(_))));
    assert_eq!(
        c.pending().is_some(),
        programmed
            && !matches!(
                path.bus.actions.last(),
                Some(Action::Route(Route::Off | Route::System { .. }))
            )
    );
    assert_eq!(
        h.run(path.service(&mut c, &h, req)),
        Err(Error::Invalid(Invalid::State))
    );
    let proof = if c.pending().is_some() {
        Recovery::Detached(Input::Usb)
    } else {
        Recovery::Unchanged
    };
    h.run(path.recover(&mut c, &h, proof)).unwrap();
    assert_eq!(path.primary.target.0, Route::Off);
    assert!(!path.pump.target.on);
    assert!(path.pump.target.expected.is_none());
    assert_eq!(c.state(), State::Idle);
    assert!(c.pending().is_none());
    cut
}
#[test]
fn cancellation_after_every_operation() {
    let n = cancel(0, false);
    assert_eq!(n, 14);
    for k in 1..=n {
        assert_eq!(cancel(k, false), k);
    }
}
#[test]
fn direct_to_system_cancellation() {
    let n = cancel(0, true);
    println!("{n} direct to system cancellation points");
    assert!(n > 14);
    for k in 1..=n {
        assert_eq!(cancel(k, true), k);
    }
}
#[test]
fn fault_at_every_operation() {
    let h = clock();
    for kind in [Kind::Gone, Kind::Device, Kind::Timeout, Kind::Invalid] {
        for cut in 1..=14 {
            let mut c = Controller::new(TEST).unwrap();
            let mut rig = Rig::default();
            rig.log.fail = Some((cut, kind));
            let req = request(h.now(), Input::Usb);
            let result = h.run(async {
                rig.bind().start(&mut c, &h, None).await?;
                let up = rig.bind().service(&mut c, &h, req).await?;
                h.advance(up.next.unwrap().since(h.now()));
                let next = rig.bind().service(&mut c, &h, req).await?;
                assert_eq!(next.phase, Some(Phase::Current));
                rig.bind().stop(&mut c, &h).await
            });
            assert_eq!(
                result.unwrap_err().kind(),
                if kind == Kind::Gone {
                    Kind::Gone
                } else {
                    Kind::Device
                }
            );
            assert_eq!(c.state(), State::Failed);
            assert_eq!(c.next(), None);
            if kind != Kind::Gone {
                assert_eq!(rig.primary.0, Route::Off);
                assert!(!rig.pump.on);
            }
            rig.log.gone = false;
            let proof = if c.pending().is_some() {
                for wrong in [
                    Recovery::Unchanged,
                    Recovery::Detached(Input::Wireless),
                    Recovery::Fixed(Input::Usb, PRESET),
                ] {
                    assert!(h.run(rig.bind().recover(&mut c, &h, wrong)).is_err());
                    assert_eq!(c.state(), State::Failed);
                }
                Recovery::Detached(Input::Usb)
            } else {
                Recovery::Unchanged
            };
            h.run(rig.bind().recover(&mut c, &h, proof)).unwrap();
            h.run(rig.bind().stop(&mut c, &h)).unwrap();
            assert_eq!(c.state(), State::Stopped);
            assert!(!rig.pump.on);
        }
    }
}
#[test]
fn untrusted_setpoints_never_reach_the_supply() {
    for p in [
        Point {
            uv: 8_500_001,
            ..PRESET
        },
        Point {
            ua: 2_300_000,
            ..PRESET
        },
        Point { uv: 0, ..PRESET },
    ] {
        let h = clock();
        let mut c = Controller::new(TEST).unwrap();
        let mut rig = Rig::default();
        rig.pump.preset = p;
        h.run(rig.bind().start(&mut c, &h, None)).unwrap();
        let req = request(h.now(), Input::Usb);
        assert_eq!(
            h.run(rig.bind().service(&mut c, &h, req)),
            Err(Error::Device(Fault::Limits))
        );
        assert!(c.pending().is_none());
        assert_eq!(rig.primary.0, Route::Off);
        assert!(!rig.log.actions.iter().any(|a| matches!(a, Action::Set(_))));
    }
}
#[test]
fn contract_or_cable_mutation() {
    for kind in 0..4 {
        let h = clock();
        let mut c = Controller::new(TEST).unwrap();
        let mut rig = Rig::default();
        h.run(rig.bind().start(&mut c, &h, None)).unwrap();
        let mut req = request(h.now(), Input::Usb);
        let up = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        h.advance(up.next.unwrap().since(h.now()));
        match kind {
            0 => rig.usb.point = FIXED,
            1 => rig.usb.envelope.input = Input::Wireless,
            2 => req.usb.as_mut().unwrap().fixed = PRESET,
            _ => {
                rig.usb.fixed = PRESET;
                req.usb.as_mut().unwrap().program = None;
            }
        }
        assert_eq!(
            h.run(rig.bind().service(&mut c, &h, req)),
            Err(Error::Device(Fault::Contract))
        );
        assert_eq!(c.pending(), Some((Input::Usb, FIXED)));
        assert_eq!(rig.primary.0, Route::Off);
        assert!(!rig.pump.on);
        assert!(!rig.log.actions.iter().any(|a| matches!(a, Action::Step(_))));
    }
}
#[test]
fn reject_stalled_or_unsafe_ramps() {
    for (point, after) in [
        (PRESET, ms(1)),
        (
            Point {
                uv: 8_460_000,
                ua: 1_001_000,
            },
            ms(1),
        ),
        (
            Point {
                uv: 8_460_000,
                ..PRESET
            },
            ms(0),
        ),
        (
            Point {
                uv: 8_460_000,
                ..PRESET
            },
            TEST.timeouts.handoff,
        ),
    ] {
        let h = clock();
        let mut c = Controller::new(TEST).unwrap();
        let mut rig = Rig::default();
        rig.pump.reductions.push_back(Reduction { point, after });
        h.run(rig.bind().start(&mut c, &h, None)).unwrap();
        let mut req = request(h.now(), Input::Wireless);
        let up = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
        h.advance(up.next.unwrap().since(h.now()));
        req.intent = Intent::Release;
        assert_eq!(
            h.run(rig.bind().service(&mut c, &h, req)),
            Err(Error::Device(Fault::Feedback))
        );
        assert_eq!(rig.wireless.point, PRESET);
        assert_eq!(rig.primary.0, Route::Off);
        assert!(!rig.pump.on);
    }
}
#[test]
fn pending_source_cannot_be_forgotten_on_stop() {
    let h = clock();
    let mut c = Controller::new(TEST).unwrap();
    let mut rig = Rig::default();
    h.run(rig.bind().start(&mut c, &h, None)).unwrap();
    let req = request(h.now(), Input::Usb);
    let up = h.run(rig.bind().service(&mut c, &h, req)).unwrap();
    assert_eq!(up.point, Some(PRESET));
    h.run(rig.bind().cutoff(&mut c, &h)).unwrap();
    assert_eq!(
        h.run(rig.bind().stop(&mut c, &h)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        h.run(rig.bind().start(&mut c, &h, None)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(c.pending(), Some((Input::Usb, FIXED)));
    rig.usb.point = FIXED;
    h.run(
        rig.bind()
            .recover(&mut c, &h, Recovery::Fixed(Input::Usb, FIXED)),
    )
    .unwrap();
    h.run(rig.bind().stop(&mut c, &h)).unwrap();
}
