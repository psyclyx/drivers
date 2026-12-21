//! Device projections on a shared adapter or distinct adapters.
use charger::{
    Buck, Cycle, Envelope, Gate, GateMode, Input, Limits, Mode, Phase, Point, Projection, Pump,
    Ratio, Route, Source, Step,
};
use charger_model::path::{self, Action, Log};
use hw::{Kind, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};
const E: Envelope = Envelope {
    input: Input::Usb,
    min_uv: 3_300_000,
    step_uv: 20_000,
    step_ua: 50_000,
    limits: Limits {
        max_uv: 11_000_000,
        max_ua: 3_000_000,
        max_uw: 28_000_000,
    },
};
const C: Cycle = Cycle {
    ratio: Ratio::Two,
    float_uv: 4_400_000,
    input_ua: 2_000_000,
    topoff_ua: 300_000,
    pack_uv: 4_050_000,
};
const P: Point = Point {
    uv: 8_500_000,
    ua: 2_000_000,
};
const R: Route = Route::Direct {
    input: Input::Usb,
    input_ua: 2_000_000,
    charge_ua: 4_000_000,
};
fn run<B: ?Sized>(b: &mut B, control: fn(&mut B) -> &mut Log, conversion: fn(&mut B) -> &mut Log) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut gate = Projection {
        provider: &mut path::Gate {
            mode: GateMode::Detect,
            plugged: true,
        },
        bus: control,
    };
    let mut primary = Projection {
        provider: &mut path::Buck(Route::Off),
        bus: control,
    };
    let mut source = Projection {
        provider: &mut path::Source {
            envelope: E,
            fixed: Point {
                uv: 5_000_000,
                ua: 3_000_000,
            },
            point: P,
        },
        bus: control,
    };
    let mut pump = Projection {
        provider: &mut path::Pump {
            on: false,
            preset: P,
            steps: [Step {
                phase: Phase::Done,
                point: P,
                after: ms(1),
            }]
            .into(),
            expected: None,
            reductions: [].into(),
        },
        bus: conversion,
    };
    s.run(async {
        assert!(gate.plugged(b, &s).await.unwrap());
        gate.gate(b, &s, GateMode::Open).await.unwrap();
        primary.route(b, &s, Route::Isolate(E.input)).await.unwrap();
        let preset = pump
            .prepare(b, &s, source.envelope().unwrap(), C)
            .await
            .unwrap();
        let confirmed = source.set(b, &s, Mode::Programmable(preset)).await.unwrap();
        primary.route(b, &s, R).await.unwrap();
        pump.enable(b, &s, confirmed).await.unwrap();
        primary.check(b, &s).await.unwrap();
        let point = source.check(b, &s).await.unwrap();
        assert_eq!(pump.step(b, &s, point).await.unwrap().phase, Phase::Done);
        assert_eq!(pump.reduce(b, &s, point).await.unwrap(), None);
        pump.stop(b, &s).await.unwrap();
        primary.route(b, &s, Route::Off).await.unwrap();
    });
}
const ACTIONS: [Action; 13] = [
    Action::Detect,
    Action::Gate(GateMode::Open),
    Action::Route(Route::Isolate(E.input)),
    Action::Prepare(E, C),
    Action::Set(Mode::Programmable(P)),
    Action::Route(R),
    Action::Enable(P),
    Action::Buck,
    Action::Check,
    Action::Step(P),
    Action::Reduce(P),
    Action::Stop,
    Action::Route(Route::Off),
];
#[test]
fn shared() {
    let mut log = Log::default();
    run(&mut log, |c| c, |c| c);
    assert_eq!(log.actions, ACTIONS);
}
#[test]
fn split() {
    let mut logs = [Log::default(), Log::default()];
    run(&mut logs, |c| &mut c[0], |c| &mut c[1]);
    let [a, b] = logs;
    assert_eq!(a.actions, [0, 1, 2, 4, 5, 7, 8, 12].map(|i| ACTIONS[i]));
    assert_eq!(b.actions, [3, 6, 9, 10, 11].map(|i| ACTIONS[i]));
}
#[test]
fn removal_affects_only_selected_transport() {
    let mut logs = [
        Log::default(),
        Log {
            gone: true,
            ..Log::default()
        },
    ];
    let mut primary = Projection {
        provider: &mut path::Buck(Route::Off),
        bus: |c: &mut [Log; 2]| &mut c[1],
    };
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    assert_eq!(s.run(primary.route(&mut logs, &s, R)), Err(Kind::Gone));
    assert_eq!(primary.provider.0, Route::Off);
    assert_eq!(logs[0].actions, []);
}
