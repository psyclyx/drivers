//! Startup, commands, connector changes, errors, loss and cancellation.
use hw::{Kind, NopHal, testing::assert_send, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use ucsi::{
    AltMode, Capability, Command, DataRole, Error, ErrorStatus, Fault, Invalid, Opm, PowerRole,
    Recipient, State, Timeouts, Unsupported, Version,
    wire::{PowerMode, change, notify},
};
use ucsi_model::{Connector, Fault as Failure, Model, ModelConfig, attached};

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
/// Every test future ends within two virtual minutes.
fn run<T>(h: &Sim<FlatRegs>, f: impl Future<Output = T>) -> T {
    h.run_within(ms(120_000), f).expect("future hung")
}
fn online(cfg: ModelConfig) -> (Sim<FlatRegs>, Model, Opm) {
    let h = sim();
    let mut m = Model::new(cfg);
    let mut opm = Opm::new(Timeouts::LINUX);
    run(&h, opm.start(&mut m, &h)).unwrap();
    m.commands.clear();
    (h, m, opm)
}
#[test]
fn start_resets_then_enables_supported_notifications() {
    for (version, was_reset) in [(Version::V1_2, false), (Version::V2_0, true)] {
        let h = sim();
        let mut m = Model::new(ModelConfig {
            version,
            was_reset,
            features: Capability::PDOS,
            ..ModelConfig::default()
        });
        let mut opm = Opm::new(Timeouts::LINUX);
        let cap = run(&h, opm.start(&mut m, &h)).unwrap();
        // The reserved top bit of the connector count is dropped.
        assert_eq!((cap.connectors, opm.version()), (1, version));
        let ops: Vec<u8> = m.commands.iter().map(|c| c.opcode()).collect();
        let tail = [1, 5, 4, 6, 4, 5, 4];
        assert_eq!(
            ops,
            if was_reset {
                [&[5], &tail[..]].concat()
            } else {
                tail.to_vec()
            }
        );
        assert_eq!(m.enabled(), cap.notifications(version));
        assert_eq!(m.enabled() & notify::ALT_MODE, 0);
        assert_eq!(
            m.enabled() & notify::SINK_PATH != 0,
            version >= Version::V2_0
        );
        assert_eq!(run(&h, opm.start(&mut m, &h)), Err(Invalid::State.into()));
        run(&h, opm.stop(&mut m, &h)).unwrap();
        assert_eq!((m.enabled(), opm.state()), (0, State::Stopped));
        assert_eq!(run(&h, opm.poll(&mut m, &h)), Err(Invalid::State.into()));
        run(&h, opm.start(&mut m, &h)).unwrap();
    }
}
#[test]
fn unknown_versions_and_empty_platforms_are_rejected() {
    let h = sim();
    for raw in [0, 0x90, 0x400] {
        let mut m = Model::new(ModelConfig {
            version: Version(raw),
            ..ModelConfig::default()
        });
        let mut opm = Opm::new(Timeouts::LINUX);
        assert_eq!(
            run(&h, opm.start(&mut m, &h)),
            Err(Unsupported::Version(raw).into())
        );
        assert_eq!(opm.state(), State::Failed);
        assert_eq!(m.commands, []);
    }
    let mut m = Model::new(ModelConfig {
        connectors: vec![],
        ..ModelConfig::default()
    });
    let mut opm = Opm::new(Timeouts::LINUX);
    assert_eq!(run(&h, opm.start(&mut m, &h)), Err(Fault::Empty.into()));
}
#[test]
fn change_is_acknowledged_once_after_delivery() {
    let (h, mut m, mut opm) = online(ModelConfig::default());
    assert_eq!(run(&h, opm.poll(&mut m, &h)), Ok(None));
    assert_eq!(
        run(&h, opm.change(&mut m, &h, 1)),
        Err(Invalid::State.into())
    );
    m.event(1, attached(0x1234_5678));
    assert_eq!(run(&h, opm.poll(&mut m, &h)), Ok(Some(1)));
    // Reading the status alone leaves the change pending.
    run(&h, opm.status(&mut m, &h, 1)).unwrap();
    assert_eq!(m.changed(), 1);
    m.inject(Failure::Error(ErrorStatus(ErrorStatus::COMMUNICATION)));
    assert_eq!(
        run(&h, opm.change(&mut m, &h, 1)),
        Err(Fault::Command(ErrorStatus(ErrorStatus::COMMUNICATION)).into())
    );
    assert_eq!(m.changed(), 1);
    assert_eq!(run(&h, opm.poll(&mut m, &h)), Ok(Some(1)));
    let s = run(&h, opm.change(&mut m, &h, 1)).unwrap();
    assert!(s.connected());
    assert_eq!(s.changes(), change::CONNECT | change::POWER_MODE);
    assert_eq!((s.power(), s.role()), (PowerMode::Pd, PowerRole::Sink));
    assert_eq!((s.request(), s.battery()), (0x1234_5678, 1));
    assert_eq!((s.reversed(), s.measured()), (Some(false), None));
    assert_eq!(m.changed(), 0);
    assert_eq!(run(&h, opm.poll(&mut m, &h)), Ok(None));
}
#[test]
fn objects_and_modes_are_read_in_batches() {
    let pdos: Vec<u32> = (1..=6).collect();
    for batch in [1, 2] {
        let (h, mut m, mut opm) = online(ModelConfig {
            batch,
            connectors: vec![Connector {
                pdos: pdos.clone(),
                modes: vec![(0xff01, 0x1c46), (0x8087, 1), (0x22d9, 7)],
                ..Connector::default()
            }],
            ..ModelConfig::default()
        });
        let mut out = [9; 7];
        let n = run(
            &h,
            opm.pdos(&mut m, &h, 1, true, PowerRole::Source, &mut out),
        )
        .unwrap();
        assert_eq!((n, out), (6, [1, 2, 3, 4, 5, 6, 0]));
        let mut all = Vec::new();
        loop {
            let mut pair = [AltMode::default(); 2];
            let at = all.len() as u8;
            let n = run(
                &h,
                opm.alt_modes(&mut m, &h, 1, Recipient::Sop, at, &mut pair),
            )
            .unwrap();
            if n == 0 {
                break;
            }
            assert!(n <= batch);
            all.extend_from_slice(&pair[..n]);
        }
        assert_eq!(all.len(), 3);
        assert_eq!((all[2].svid, all[2].vdo), (0x22d9, 7));
    }
    let (h, mut m, mut opm) = online(ModelConfig {
        features: 0,
        ..ModelConfig::default()
    });
    assert_eq!(
        run(
            &h,
            opm.pdos(&mut m, &h, 1, true, PowerRole::Source, &mut [0; 7])
        ),
        Err(Unsupported::Feature(Capability::PDOS).into())
    );
    assert_eq!(m.commands, []);
}
#[test]
fn role_and_reset_commands() {
    let (h, mut m, mut opm) = online(ModelConfig::default());
    run(&h, opm.set_data_role(&mut m, &h, 1, DataRole::Device)).unwrap();
    run(&h, opm.set_power_role(&mut m, &h, 1, PowerRole::Source)).unwrap();
    run(&h, opm.reset_connector(&mut m, &h, 1, true)).unwrap();
    let sent: Vec<u64> = m.commands.iter().step_by(2).map(|c| c.raw()).collect();
    assert_eq!(sent, [0x0301_0009, 0x0281_000b, 0x0001_0003]);
    assert_eq!(
        Command::reset_connector(Version::V1_0, 1, true).raw(),
        0x0081_0003
    );
    assert_eq!(
        Command::reset_connector(Version::V1_1, 1, true).raw(),
        0x0001_0003
    );
    assert_eq!(
        Command::reset_connector(Version::V2_0, 1, false).raw(),
        0x0081_0003
    );
    assert_eq!(run(&h, opm.connector(&mut m, &h, 1)).unwrap().modes(), 0xe4);
    for n in [0, 2, 127, 255] {
        assert_eq!(
            run(&h, opm.status(&mut m, &h, n)),
            Err(Invalid::Connector(n).into())
        );
    }
}
#[test]
fn busy_silent_unsupported_and_hung_commands() {
    let (h, mut m, mut opm) = online(ModelConfig::default());
    m.inject(Failure::Unsupported);
    assert_eq!(
        run(&h, opm.status(&mut m, &h, 1)),
        Err(Unsupported::Command(0x12).into())
    );
    // A lost notification is found by the last read after the bound.
    m.inject(Failure::Silent);
    let before = h.now();
    run(&h, opm.status(&mut m, &h, 1)).unwrap();
    assert!(h.now().since(before) >= ms(10_000));
    m.commands.clear();
    m.inject(Failure::Busy);
    assert_eq!(run(&h, opm.status(&mut m, &h, 1)), Err(Fault::Busy.into()));
    let ops: Vec<u8> = m.commands.iter().map(|c| c.opcode()).collect();
    assert_eq!(ops, [0x12, 2, 4]);
    assert_eq!(opm.state(), State::Online);
    m.inject(Failure::Bogus(9));
    run(&h, opm.set_data_role(&mut m, &h, 1, DataRole::Host)).unwrap();
    assert_eq!(run(&h, opm.poll(&mut m, &h)), Ok(None));
    m.inject(Failure::Length(3));
    assert_eq!(
        run(&h, opm.status(&mut m, &h, 1)),
        Err(Fault::Protocol.into())
    );
    m.inject(Failure::Hang);
    assert!(matches!(
        run(&h, opm.status(&mut m, &h, 1)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(opm.state(), State::Failed);
    assert_eq!(run(&h, opm.status(&mut m, &h, 1)), Err(Error::Gone));
    run(&h, opm.start(&mut m, &h)).unwrap();
}
#[test]
fn cancelled_command_needs_a_restart() {
    let (h, mut m, mut opm) = online(ModelConfig::default());
    m.inject(Failure::Hang);
    assert!(h.run_within(ms(50), opm.status(&mut m, &h, 1)).is_none());
    assert_eq!(
        run(&h, opm.status(&mut m, &h, 1)),
        Err(Invalid::State.into())
    );
    assert_eq!(run(&h, opm.poll(&mut m, &h)), Err(Invalid::State.into()));
    run(&h, opm.start(&mut m, &h)).unwrap();
    run(&h, opm.status(&mut m, &h, 1)).unwrap();
}
fn session(remove: Option<u64>) -> (u64, Result<(), Kind>) {
    let h = sim();
    let mut m = Model::default();
    if let Some(n) = remove {
        m.vanish_at(n);
    }
    let mut opm = Opm::new(Timeouts::LINUX);
    let r = h
        .run_within(ms(1000), async {
            opm.start(&mut m, &h).await?;
            m.event(1, attached(1));
            let n = opm.poll(&mut m, &h).await?.unwrap_or(1);
            opm.change(&mut m, &h, n).await?;
            opm.pdos(&mut m, &h, n, true, PowerRole::Source, &mut [0; 7])
                .await?;
            opm.stop(&mut m, &h).await
        })
        .expect("hung");
    (m.accesses(), r.map_err(|e| e.kind()))
}
#[test]
fn removal_at_every_access() {
    let (n, r) = session(None);
    r.unwrap();
    println!("ucsi removal sweep over {n} accesses");
    for i in 1..=n {
        assert_eq!(session(Some(i)).1, Err(Kind::Gone), "at {i}");
    }
}
#[test]
fn futures_are_send() {
    let mut m = Model::default();
    let mut opm = Opm::new(Timeouts::LINUX);
    let h = NopHal::new();
    let f = opm.start(&mut m, &h);
    assert_send(&f);
    let start = size_of_val(&f);
    drop(f);
    let f = opm.change(&mut m, &h, 1);
    assert_send(&f);
    println!("start {start} change {}", size_of_val(&f));
    assert!(start < 2048 && size_of_val(&f) < 2048);
}
proptest! {
    /// Arbitrary status words never panic, and garbage lengths stay inside the buffer.
    #[test]
    fn any_status_decodes(raw in any::<[u8; 19]>(), len in any::<u8>()) {
        let (h, mut m, mut opm) = online(ModelConfig::default());
        m.event(1, raw);
        m.inject(Failure::Length(len));
        prop_assert_eq!(run(&h, opm.poll(&mut m, &h)), Ok(Some(1)));
        match run(&h, opm.change(&mut m, &h, 1)) {
            Ok(s) => {
                prop_assert!(len >= 9);
                prop_assert_eq!(s.request().to_le_bytes(), [raw[4], raw[5], raw[6], raw[7]]);
                let _ = (s.partner(), s.power(), s.flags(), s.measured(), s.sink_path());
            }
            Err(e) => prop_assert_eq!(e, Fault::Protocol.into()),
        }
    }
}
