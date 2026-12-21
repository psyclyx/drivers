//! Register ordering and surprise removal on every access boundary.
mod adapter;
mod analog;
mod battery;
mod common;
mod profile;
use probe::{Faulty, Removal, audit};
use qcom_smb5::{
    Controller, Error, Input, Role, Rp,
    input::{Conditioning, Floating, Setup},
    regs::{
        APSD_STATUS, CHG_STATUS, CMD_IL, DEBUG_SNK, LEGACY_CABLE, RT_STS, TYPE_C_MISC, TYPE_C_SNK,
    },
};
use qcom_smb5_model::{BANK, CONFIG, PAGES, PROFILE, Page, Source, wired};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use sim::{DMA_BASE, Sim};
fn model(op: u8) -> ArbModel {
    let mut dev = ArbModel::new(ModelConfig::default());
    for (i, page) in PAGES.into_iter().enumerate() {
        dev.assign(i as u16, page, 0, true);
    }
    let (b, out) = wired();
    dev.bus = b;
    if op == 2 {
        let usb = &mut dev.bus.target::<Page>(BANK.usb).unwrap().regs;
        usb[RT_STS as usize] = 0;
        usb[CMD_IL as usize] = 1;
        dev.bus.target::<Page>(BANK.typec).unwrap().regs[LEGACY_CABLE as usize] = 2;
    } else if op == 8 {
        let usb = &mut dev.bus.target::<Page>(BANK.usb).unwrap().regs;
        usb[CMD_IL as usize] = 1;
        usb[APSD_STATUS as usize] = 1;
        usb[APSD_STATUS as usize + 1] = 16;
        let cc = &mut dev.bus.target::<Page>(BANK.typec).unwrap().regs;
        cc[DEBUG_SNK as usize] = 7;
        cc[TYPE_C_MISC as usize] = 9;
        cc[TYPE_C_SNK as usize] = 64;
    } else if op == 9 {
        let mut page = qpnp_model::Page::new(qpnp_model::SDAM);
        page.set(0x54, 0xaa);
        page.set(0x55, 0x11);
        page.set(0x58, 0x81);
        dev.bus.attach(qpnp_model::SDAM, page);
        dev.assign(PAGES.len() as u16, qpnp_model::SDAM, 0, true);
    } else if op == 10 {
        dev.bus.target::<Page>(BANK.charger).unwrap().regs[CHG_STATUS as usize] = 5;
        dev.bus.target::<Page>(BANK.dc).unwrap().regs[RT_STS as usize] = 16;
    } else if op == 3 {
        common::populate(&mut dev.bus);
        for (i, p) in common::EXTRAS.into_iter().enumerate() {
            dev.assign((PAGES.len() + i) as u16, p, 0, true);
        }
    } else if op == 4 || op == 7 {
        adapter::populate(
            &mut dev.bus,
            out,
            if op == 7 { Source::Dcp } else { Source::Fixed },
        );
        if op == 7 {
            dev.bus.attach(
                qcom_qg_model::PAGE,
                qcom_qg_model::Gauge::new(qcom_qg_model::ModelConfig::default()),
            );
            dev.assign((PAGES.len() + 1) as u16, qcom_qg_model::PAGE, 0, true);
        }
        dev.assign(PAGES.len() as u16, adapter::ADC.page, 0, true);
    } else if op == 5 {
        analog::populate(&mut dev.bus);
        for (i, p) in analog::PAGES.into_iter().enumerate() {
            dev.assign((PAGES.len() + i) as u16, p, 0, true);
        }
    }
    dev
}

async fn feedback(s: &Sim<ArbModel>, b: &mut impl spmi::Spmi) -> Result<(), Error> {
    use thermal::Cooling;
    let mut c = Controller::new(CONFIG);
    c.start(b, s).await?;
    c.configure(
        b,
        s,
        qcom_smb5::Charge {
            recharge: qcom_smb5::Recharge::Percent(80),
            ..PROFILE
        },
    )
    .await?;
    c.enable(b, s, true).await?;
    c.governor(&[1000])?.cool(b, s, 1).await?;
    c.high_duty_irq(s.now())?;
    c.recharge_percent(b, s, 95).await?;
    s.with_device(|d, _| {
        d.bus
            .target::<qcom_smb5_model::Page>(CONFIG.pages.charger)
            .unwrap()
            .regs[qcom_smb5::regs::CHG_STATUS as usize] = 5;
    });
    assert!(c.feedback(b, s).await?.done);
    c.force_recharge(b, s).await?;
    c.stop(b, s).await
}
fn run(plan: &Removal, op: u8) -> (Sim<ArbModel>, Result<(), Error>) {
    let s = Sim::new(model(op), DMA_BASE);
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            let mut b = Arb::new(
                windows(&m),
                ArbConfig {
                    channels: (PAGES.len()
                        + match op {
                            3 => common::EXTRAS.len(),
                            4 | 9 => 1,
                            7 => 2,
                            5 => analog::PAGES.len(),
                            _ => 0,
                        }) as u16,
                    ..ArbConfig::HOLI
                },
            );
            b.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            match op {
                0 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.configure(&mut b, &s, PROFILE).await?;
                    c.enable(&mut b, &s, true).await?;
                    c.stop(&mut b, &s).await?;
                }
                1 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.detection(&mut b, &s, true).await?;
                    c.detect(&mut b, &s).await?;
                    c.usb(&mut b, &s, Input::Current(1000)).await?;
                    c.wait_aicl(&mut b, &s).await?;
                }
                2 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.reset_legacy(&mut b, &s).await?;
                    c.typec(&mut b, &s, Role::Disabled, Rp::Default, true)
                        .await?;
                    c.input_setup(
                        &mut b,
                        &s,
                        Setup {
                            conditioning: Conditioning::Oplus,
                            floating: Floating::Dedicated,
                            dc_ma: Some(100),
                        },
                    )
                    .await?;
                    c.role(&mut b, &s, Role::TrySink).await?;
                    c.port(&mut b, &s).await?;
                    c.events(&mut b, &s).await?;
                }
                3 => {
                    let (mut stack, mut dev) =
                        common::prepare(&mut b, &s, bq25600::Variant::Bq25601D).await?;
                    let mut chip = common::branch(&mut stack.chip, &mut stack.pin);
                    let mut fg = common::sense(&mut stack.fg);
                    let mut link = stack.main.secondary(
                        charger::secondary::Bus {
                            control: &mut b,
                            device: &mut dev,
                        },
                        &mut chip,
                        &mut fg,
                    );
                    link.start(&s, stack.grant).await?;
                    link.check(&s).await?;
                    link.stop(&s).await?;
                    stack.main.stop(&mut b, &s).await?;
                }
                4 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    let mut adc = qcom_vadc::Controller::new(adapter::ADC);
                    adc.start(&mut b, &s).await.map_err(|e| {
                        assert_eq!(e, qcom_vadc::Error::Gone);
                        Error::Gone
                    })?;
                    let mut link = c.qc(&mut b, &mut adc, adapter::CHANNEL);
                    link.detect(&s, adapter::SETTINGS).await?;
                    link.request(&s, 9000, 2000).await?;
                    link.check(&s).await?;
                    link.release(&s).await?;
                }
                5 => {
                    let mut stack = analog::prepare(&mut b, &s).await?;
                    stack.exercise(&mut b, &s).await?;
                }
                6 => feedback(&s, &mut b).await?,
                7 => dedicated(&s, &mut b).await?,
                8 => {
                    let mut c = Controller::new(CONFIG);
                    c.start(&mut b, &s).await?;
                    c.floating_sdp(&mut b, &s).await?;
                    c.accessory(&mut b, &s).await?;
                }
                9 => {
                    let page = qpnp::monitor::Sdam::probe_typed(&mut b, &s, qpnp_model::SDAM)
                        .await
                        .map_err(|e| {
                            assert_eq!(e, qpnp::Error::Gone);
                            Error::Gone
                        })?;
                    let mut cells = qcom_smb5::sdam::Storage::new(page);
                    cells.sample(&mut b, &s).await?;
                    cells.clear(&mut b, &s).await?;
                }
                10 => termination(&s, &mut b).await?,
                _ => unreachable!(),
            }
            Ok(())
        })
        .expect("hung");
    (s, result)
}
fn audit_and_removal(op: u8) {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan, op);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map()).count(), 0);
    assert_eq!(audit::sync(&trace, map()).count(), 0);
    assert!(plan.accesses() > 2);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal, op).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
#[test]
fn charge() {
    audit_and_removal(0);
}
#[test]
fn input() {
    audit_and_removal(1);
}
#[test]
fn port() {
    audit_and_removal(2);
}
#[test]
fn floating_and_accessory() {
    audit_and_removal(8);
}
#[test]
fn sdam() {
    audit_and_removal(9);
}
#[test]
fn termination_guard() {
    audit_and_removal(10);
}

async fn termination(s: &Sim<ArbModel>, b: &mut impl spmi::Spmi) -> Result<(), Error> {
    use qcom_smb5::feedback::termination::{Gauge, Policy};
    let mut c = Controller::new(CONFIG);
    c.start(b, s).await?;
    let interval = hw::time::ms(1);
    c.set_termination_guard(Some(Policy {
        entry: interval,
        ..Policy::LINUX
    }))?;
    let mut gauge = Gauge {
        percent: 100,
        counter_bp: 10_000,
        learned_uah: 3_500_000,
        battery_uv: 4_099_000,
        float_uv: 4_100_000,
    };
    for i in 0..=2 {
        if i == 2 {
            gauge.counter_bp += 85;
            gauge.battery_uv += 5_000;
        }
        let vote = c.monitor_termination(b, s, gauge).await?;
        assert_eq!(vote.usb && vote.dc, i == 2);
        hw::wait::delay(s, interval).await;
    }
    Ok(())
}
#[test]
fn parallel() {
    audit_and_removal(3);
}
#[test]
fn adapter_control() {
    audit_and_removal(4);
}
#[test]
fn analog_paths() {
    audit_and_removal(5);
}
#[test]
fn feedback_paths() {
    audit_and_removal(6);
}

async fn dedicated(s: &Sim<ArbModel>, b: &mut impl spmi::Spmi) -> Result<(), Error> {
    use qcom_smb5::{
        oplus::Session,
        sweep::{Request, Timing},
    };
    fn gone(e: impl hw::error::BusError) -> Error {
        assert_eq!(e.bus_kind(), hw::Kind::Gone);
        Error::Gone
    }
    let mut ctrl = Controller::new(CONFIG);
    ctrl.start(b, s).await?;
    ctrl.thermal(b, s, profile::MITIGATION, Some(profile::PLAN.trips))
        .await?;
    ctrl.taper_current(b, s, battery::CAL.termination_ma)
        .await?;
    let mut fg = qcom_qg::Controller::new(qcom_qg_model::CONFIG);
    fg.start(b, s).await.map_err(gone)?;
    let cell = fg.latest(b, s).await.map_err(gone)?;
    let pack = qcom_qg::charge::Charge::new(4_000_000, 5000)
        .unwrap()
        .pack(cell, 25000)
        .unwrap();
    let mut adc = qcom_vadc::Controller::new(adapter::ADC);
    adc.start(b, s).await.map_err(gone)?;
    let request = Request {
        pack,
        target_ma: 1200,
        ceiling_ma: 1500,
        vbus: adc::Window::around(5_000_000, adapter::SETTINGS.tolerance_uv),
        timing: Timing::LINUX,
    };
    let qualified = ctrl
        .qualify(b, s, &mut adc, adapter::CHANNEL, request)
        .await?;
    let vbus_uv = adc::Voltage::microvolts(&mut adc, b, s, adapter::CHANNEL)
        .await
        .map_err(gone)?;
    let mut sample = battery::sample(s.now());
    sample.pack = pack;
    sample.vbus_uv = vbus_uv;
    sample.authorized.as_mut().unwrap().input_ua = u32::from(qualified.current_ma) * 1000;
    let mut worker = Session::new(&battery::CAL, s.now())?;
    worker
        .dedicated(&mut ctrl, b, s, sample, profile::PLAN)
        .await?;
    ctrl.stop(b, s).await
}
#[test]
fn qualified_charge() {
    audit_and_removal(7);
}
