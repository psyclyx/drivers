//! Parallel shunt handoffs, active timing and retained learning state.
use charger::secondary::{Role, Sense};
use core::pin::pin;
use hw::{Diag, Kind, Sleep, exec::step, time::ms};
use proptest::prelude::*;
use qcom_qg::{
    Batch, Controller, Error, Fault, Invalid, Sampling, State, Storage, Wait,
    ctrl::Restart,
    parallel::{Sensor, Wiring},
    profile::{Bands, Cadence, Rates, Thresholds},
    sdam::{History, Marker},
    wire,
};
use qcom_qg_model::{
    CONFIG, Fault as Inject, Gauge, PAGE, RECORD, SAMPLING, SDAM, SLEEP, Store, bus,
};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::{Data, Peripheral, Spmi};
use spmi_model::TargetBus;
fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    (h, b, c)
}
fn gauge(b: &mut TargetBus) -> &mut Gauge {
    b.target(PAGE).unwrap()
}
const WIRING: Wiring = Wiring {
    external_shunt: false,
    pump_iin: true,
};
const CADENCE: Cadence = Cadence {
    sampling: SAMPLING,
    qualify: 2,
};
const LEARNING: History = History {
    cycles: [0, 1, 2, 3, 4, 5, 6, 513],
    learned_mah: 3000,
    delta: [-86, 4],
    scale: [10_125, 5000],
    age: 2,
};
#[test]
fn shunt_transfer() {
    for external_shunt in [true, false] {
        for pump_iin in [true, false] {
            for path in [Role::Parallel, Role::Battery, Role::System] {
                let (h, mut b, mut c) = setup();
                let mut batches = Vec::new();
                let mut sensor = Sensor {
                    controller: &mut c,
                    wiring: Wiring {
                        external_shunt,
                        pump_iin,
                    },
                    consume: |batch: Batch| batches.push(batch),
                };
                let on = if path == Role::Parallel {
                    !external_shunt
                } else {
                    pump_iin
                };
                gauge(&mut b).regs[0x43] = 0x59;
                h.run(sensor.select(&mut b, &h, Some(path))).unwrap();
                assert_eq!(gauge(&mut b).regs[0x43], if on { 0xd9 } else { 0x59 });
                b.log.clear();
                h.run(sensor.select(&mut b, &h, Some(path))).unwrap();
                assert!(!b.log.iter().any(|v| v.2));
                gauge(&mut b).accum(11, 20_000, -500);
                h.run(sensor.select(&mut b, &h, None)).unwrap();
                assert_eq!(gauge(&mut b).regs[0x43], 0x59);
                if on {
                    assert_eq!(batches.len(), 2);
                    assert_eq!(batches[0].entries().len(), 3);
                    assert_eq!(batches[0].tail().unwrap().1, 12);
                    assert_eq!(batches[1].entries(), []);
                    assert_eq!(batches[1].tail().unwrap().1, 11);
                } else {
                    assert_eq!(batches.len(), 0);
                }
            }
        }
    }
}
#[test]
fn lost_mode_and_configuration_write() {
    for offset in [0x43, 0x51, 0x52, 0x5d] {
        let (h, mut b, mut c) = setup();
        gauge(&mut b).inject(Inject::Lost(offset));
        let result = if offset == 0x43 {
            h.run(c.parallel(&mut b, &h, true))
        } else {
            h.run(c.retime(&mut b, &h, CADENCE))
        };
        assert_eq!(result, Err(Fault::Readback(offset).into()));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(gauge(&mut b).regs[0x41], 0);
        h.run(c.start(&mut b, &h)).unwrap();
        assert_eq!(
            h.run(c.parallel(&mut b, &h, true)),
            Err(Invalid::Pending.into())
        );
        assert_eq!(c.take_interrupted().unwrap().entries().len(), 3);
        assert_eq!(c.take_interrupted(), None);
        assert_eq!(h.run(c.parallel(&mut b, &h, true)), Ok(None));
        assert_eq!(gauge(&mut b).regs[0x43], 128);
    }
}
struct Cancel(TargetBus);
impl Spmi for Cancel {
    type Error = Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Peripheral,
        r: u8,
        data: Data<'_>,
    ) -> Result<(), Kind> {
        let cut = r == 0x43 && matches!(data, Data::Write(_));
        self.0.transfer(h, p, r, data).await?;
        if cut {
            core::future::pending::<()>().await;
        }
        Ok(())
    }
}
#[test]
fn interrupted_after_shunt_write() {
    let (h, b, mut c) = setup();
    let mut partial = Cancel(b);
    let mut seen = Vec::new();
    let mut sensor = Sensor {
        controller: &mut c,
        wiring: WIRING,
        consume: |batch: Batch| seen.push(batch),
    };
    {
        let mut f = pin!(sensor.select(&mut partial, &h, Some(Role::Battery)));
        assert!(step(f.as_mut()).is_pending());
    }
    let mut b = partial.0;
    assert_eq!(sensor.controller.state(), State::Holding);
    assert_eq!(gauge(&mut b).regs[0x41], 1);
    h.run(sensor.controller.start(&mut b, &h)).unwrap();
    h.run(sensor.select(&mut b, &h, None)).unwrap();
    assert_eq!(gauge(&mut b).regs[0x43], 0);
    assert_eq!(seen.len(), 1);
    assert_eq!(seen[0].entries().len(), 3);
}
#[test]
fn select_off_after_removal() {
    let (h, mut b, mut c) = setup();
    h.run(c.parallel(&mut b, &h, true)).unwrap();
    gauge(&mut b).regs[8] = 0;
    assert_eq!(
        h.run(c.parallel(&mut b, &h, true)),
        Err(Fault::Missing.into())
    );
    assert_eq!(h.run(c.parallel(&mut b, &h, false)), Ok(None));
    assert_eq!(gauge(&mut b).regs[0x43], 0);
}
#[test]
fn shift_cadence_preserves_old_batch() {
    let (h, mut b, mut c) = setup();
    let old = h.run(c.cadence(&mut b, &h)).unwrap();
    let rates = Rates {
        normal: CADENCE,
        low: Some(2),
        fast: Some(4),
        sleep: Some(Sampling {
            interval_ms: 180,
            ..SAMPLING
        }),
    };
    let fast = rates.select(true, true, true).unwrap();
    assert_eq!(fast.sampling.length, 4);
    assert_eq!(fast.qualify, 1);
    assert_eq!(rates.select(false, true, true).unwrap().sampling.length, 2);
    let (sleep, normal) = (
        rates.select(false, false, true).unwrap(),
        rates.select(false, false, false).unwrap(),
    );
    assert_eq!(sleep.sampling.interval_ms, 180);
    assert_eq!(normal.sampling, CADENCE.sampling);
    let batch = h.run(c.retime(&mut b, &h, fast)).unwrap().unwrap();
    assert_eq!(batch.sampling(), old.sampling);
    assert_eq!(batch.interval_ms(), 100);
    assert_eq!(h.run(c.cadence(&mut b, &h)), Ok(fast));
    b.log.clear();
    assert_eq!(h.run(c.retime(&mut b, &h, fast)), Ok(None));
    assert!(!b.log.iter().any(|v| v.2));
}
#[test]
fn thermal_thresholds_and_s3_delta() {
    let (h, mut b, mut c) = setup();
    let normal = Thresholds {
        empty_mv: 3000,
        low_mv: 3300,
    };
    let cold = Thresholds {
        empty_mv: 3050,
        low_mv: 3400,
    };
    let bands = Bands {
        normal,
        cold,
        cold_mc: 0,
    };
    assert_eq!(bands.select(0), normal);
    assert_eq!(bands.select(-1), cold);
    let limits = bands.select(-200);
    h.run(c.thresholds(&mut b, &h, limits.empty_mv, limits.low_mv))
        .unwrap();
    assert_eq!(&gauge(&mut b).regs[0x4b..0x4d], [61, 68]);
    b.log.clear();
    h.run(c.thresholds(&mut b, &h, limits.empty_mv, limits.low_mv))
        .unwrap();
    assert!(!b.log.iter().any(|v| v.2));
    h.run(c.configure(&mut b, &h, SAMPLING, Some(SLEEP), false))
        .unwrap();
    let r = &gauge(&mut b).regs;
    assert_eq!(610 * u32::from(r[0x5e]), SLEEP.enter_ua);
    assert_eq!(
        610 * (u32::from(r[0x5e]) + u32::from(r[0x5f])),
        SLEEP.exit_ua
    );
}
#[test]
fn pm_transition_and_latched_work() {
    for mode in 0..4 {
        let (h, mut b, mut c) = setup();
        gauge(&mut b).regs[0x5d] = 1;
        h.run(c.events(&mut b, &h)).unwrap();
        let charging = mode == 1;
        let sleep = (mode >= 2).then_some(CADENCE);
        let drained = h.run(c.suspend(&mut b, &h, charging, sleep)).unwrap();
        assert_eq!(drained.is_none(), charging);
        assert_eq!(c.state(), State::Suspended);
        assert_eq!(h.run(c.events(&mut b, &h)), Err(Invalid::State.into()));
        let reg = &mut gauge(&mut b).regs;
        reg[9] = if mode == 3 { 10 } else { 2 };
        reg[0x18] = 8;
        reg[0x10] = 4;
        if mode == 2 {
            gauge(&mut b).inject(Inject::Fail(0x74));
            assert!(h.run(c.resume(&mut b, &h)).is_err());
            assert_eq!(c.state(), State::Suspended);
            assert_eq!(gauge(&mut b).regs[9], 2);
        }
        let wake = h.run(c.resume(&mut b, &h)).unwrap();
        assert!(wake.completed && wake.events.ready() && wake.events.empty());
        assert_eq!(wake.events.removed(), mode == 3);
        assert_eq!(wake.relaxed.is_some(), mode != 3);
        assert_eq!(gauge(&mut b).regs[9], 0);
        assert_eq!(c.state(), State::Running);
    }
}
#[test]
fn power_on_conversion() {
    let (h, mut b, mut c) = setup();
    h.run(c.setup_ocv(&mut b, &h)).unwrap();
    assert_eq!(gauge(&mut b).regs[0x60], 0x15);
    assert_eq!(gauge(&mut b).regs[0x64], 0xda);
    assert_eq!(
        h.run(c.sleep_voltage(&mut b, &h)),
        Ok(wire::voltage(21_115))
    );
    let sample = h
        .run(c.wait_ready(&mut b, &h, Restart::LINUX.ready))
        .unwrap();
    assert_eq!(sample.voltage_uv, wire::voltage(21_240));
    assert_eq!(h.run(c.reset(&mut b, &h, Restart::LINUX)), Ok(sample));
    gauge(&mut b).inject(Inject::Stall);
    let timeout = h
        .run_within(ms(4100), c.reset(&mut b, &h, Restart::LINUX))
        .unwrap()
        .unwrap_err();
    assert!(matches!(
        timeout,
        Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        }
    ));
    assert_eq!(gauge(&mut b).regs[0x41], 0);
    assert_eq!(c.state(), State::Failed);
    h.run(c.start(&mut b, &h)).unwrap();
    gauge(&mut b).regs[8] = 0;
    assert_eq!(
        h.run(c.wait_ready(&mut b, &h, Restart::LINUX.ready)),
        Err(Fault::Missing.into())
    );
}
#[test]
fn history_power_loss_and_pack_replacement() {
    let (h, mut b, _) = setup();
    let mut store = Storage::new(SDAM);
    let ram = &mut b.target::<Store>(SDAM).unwrap().ram.0;
    ram[0xbc..0xbe].copy_from_slice(&20_112u16.to_le_bytes());
    ram[0xa4] = 0x91;
    assert_eq!(h.run(store.marker(&mut b, &h)), Ok(Marker::Blank));
    assert_eq!(
        h.run(store.store_history(&mut b, &h, LEARNING)),
        Err(Invalid::History.into())
    );
    h.run(store.clear_pack(&mut b, &h)).unwrap();
    h.run(store.store(&mut b, &h, RECORD)).unwrap();
    for addr in [0x58, 0x60, 0x68, 0x70] {
        b.target::<Store>(SDAM).unwrap().fail = Some(addr);
        assert!(h.run(store.store_history(&mut b, &h, LEARNING)).is_err());
        assert_eq!(h.run(store.history(&mut b, &h)), Err(Fault::Record.into()));
        b.target::<Store>(SDAM).unwrap().fail = None;
        h.run(store.store_history(&mut b, &h, LEARNING)).unwrap();
        assert_eq!(h.run(store.history(&mut b, &h)), Ok(LEARNING));
    }
    assert_eq!(h.run(store.load(&mut b, &h)), Ok(Some(RECORD)));
    assert_eq!(
        &b.target::<Store>(SDAM).unwrap().ram.0[0x66..0x6a],
        [1, 2, 0xb8, 0x0b]
    );
    h.run(store.clear_pack(&mut b, &h)).unwrap();
    assert_eq!(h.run(store.history(&mut b, &h)), Ok(History::default()));
    assert_eq!(h.run(store.load(&mut b, &h)), Ok(None));
    assert_eq!(
        h.run(store.boot_voltage(&mut b, &h)),
        Ok(wire::voltage(20_112))
    );
    assert_eq!(b.target::<Store>(SDAM).unwrap().ram.0[0xa4], 0x91);
}
#[test]
fn send() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let h = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    let mut storage = Storage::new(SDAM);
    {
        let f = c.parallel(&mut b, &h, true);
        hw::testing::assert_send(&f);
        println!("parallel {}", size_of_val(&f));
    }
    {
        let f = c.suspend(&mut b, &h, false, Some(CADENCE));
        hw::testing::assert_send(&f);
        println!("suspend {}", size_of_val(&f));
    }
    {
        let f = c.resume(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.reset(&mut b, &h, Restart::LINUX);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let f = storage.store_history(&mut b, &h, LEARNING);
        hw::testing::assert_send(&f);
        println!("learned {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn learning_format(cycles in any::<[u16;8]>(),learned_mah in any::<u16>(),delta in any::<[i32;2]>(),scale in any::<[u16;2]>(),age in any::<u8>()){
        let record=History{cycles,learned_mah,delta,scale,age};
        let legal=learned_mah<32768&&scale.iter().all(|v|*v==0||(5000..=20000).contains(v));
        let encoded=record.encode();
        prop_assert_eq!(encoded.is_ok(),legal);
        if let Ok(data)=encoded{prop_assert_eq!(History::decode(data),Ok(record));}
    }
    #[test]
    fn differential_threshold(start in 0u32..180_000,end in 0u32..180_000){
        let cfg=qcom_qg::SleepConfig{enter_ua:start,exit_ua:end,..SLEEP};
        let data=cfg.encode(SAMPLING);
        prop_assert_eq!(data.is_ok(),start/610<end/610&&end<=155_550);
        if let Ok([_,_,_,a,b])=data{
            prop_assert_eq!(u32::from(a)*610,start-start%610);
            prop_assert_eq!((u32::from(a)+u32::from(b))*610,end-end%610);
        }
    }
}
