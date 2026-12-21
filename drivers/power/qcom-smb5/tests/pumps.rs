//! Real PD policy and PHY, SMB5 gate, QG shunt, GENI and paired pumps.
mod battery;
mod profile;
use charger::{
    Load, Point,
    pd::{Contract, Lines, Port, Threshold},
    secondary::{Bus, Feed, Role, Supply},
};
use hw::{
    Bound,
    time::{ms, s, us},
};
use qcom_geni_model::{GeniModel, ModelConfig as Geni};
use qcom_pdphy::{Filter, policy::Link};
use qcom_pdphy_model::{PAGE, Phy, SINK};
use qcom_qg::{
    Batch,
    parallel::{Sensor, Wiring},
};
use qcom_qg_model::{Gauge, ModelConfig as Battery};
use qcom_smb5::{
    Controller, Error, Input, Invalid, State,
    policy::Port as LinesPort,
    regs::{ADAPTER_ALLOW, CHG_ENABLE, CMD_IL, TYPE_C_MISC, TYPE_C_SNK, USB_LIMIT},
    secondary::State as Branch,
};
use qcom_smb5_model::{BANK, CONFIG, PROFILE, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use smb1396::secondary::{Converter, Topology};
use smb1396_model::{Fault, ModelConfig, ROUTING};
use spmi::Peripheral;
use spmi_model::TargetBus;
const POINT: Point = Point {
    uv: 8_500_000,
    ua: 2_500_000,
};
const TOTAL: Load = Load {
    input_ua: POINT.ua,
    charge_ua: 5_500_000,
    float_uv: 4_200_000,
};
const PRIMARY: u16 = 300;
const WIRING: Wiring = Wiring {
    pump_iin: true,
    external_shunt: true,
};
fn page(b: &mut TargetBus, p: Peripheral) -> &mut [u8; 256] {
    &mut b.target::<Page>(p).unwrap().regs
}
fn gauge(b: &mut TargetBus) -> &mut Gauge {
    b.target(qcom_qg_model::PAGE).unwrap()
}
fn phy(b: &mut TargetBus) -> &mut Phy {
    b.target(PAGE).unwrap()
}
fn main_charger() -> Controller {
    let mut cfg = CONFIG;
    cfg.cap.charge_ma = 6_000;
    Controller::new(cfg)
}
fn model() -> (TargetBus, qcom_smb5_model::Output) {
    let (mut b, signal) = qcom_smb5_model::wired();
    let mut chip = Phy::default();
    let mut source = charger_model::Partner::default();
    source.advertise();
    chip.partner = Some(source);
    b.attach(PAGE, chip);
    b.attach(qcom_qg_model::PAGE, Gauge::new(Battery::default()));
    page(&mut b, BANK.typec)[TYPE_C_MISC as usize] = 9;
    page(&mut b, BANK.typec)[TYPE_C_SNK as usize] = 2;
    (b, signal)
}
async fn configure<H: hw::Sleep + hw::Diag>(
    ctrl: &mut Controller,
    phy: &mut qcom_pdphy::Controller,
    b: &mut TargetBus,
    h: &H,
) {
    ctrl.start(b, h).await.unwrap();
    phy.start(b, h, SINK, Filter::PORT).await.unwrap();
}
async fn agreement<H: hw::Sleep + hw::Diag>(
    pd: &mut Port,
    lines: &mut LinesPort<'_>,
    phy_ctl: &mut qcom_pdphy::Controller,
    b: &mut TargetBus,
    h: &H,
) -> Contract {
    let mut link = Link {
        controller: phy_ctl,
        lines,
        cable: false,
        take: |b: &mut TargetBus| Ok(phy(b).take_irq()),
    };
    let mut w = pd.worker(&mut link, b, h);
    w.attach(false, false, false).await.unwrap();
    w.discover(false).await.unwrap();
    let req = w.port().programmable(3, POINT).unwrap();
    let contract = w.request(req).await.unwrap();
    assert_eq!(contract.point(), Some(POINT));
    lines.budget(b, h, contract, PRIMARY).await.unwrap();
    lines
        .primary_charge(
            b,
            h,
            pd,
            qcom_smb5::Charge {
                current_ma: 1000,
                ..PROFILE
            },
        )
        .await
        .unwrap();
    contract
}
fn rate(c: &LinesPort<'_>) -> charger::secondary::Grant {
    c.primary()
        .allocation(
            Role::Battery,
            Feed {
                supply: Supply::Pps,
                point: POINT,
            },
            TOTAL,
            PRIMARY,
        )
        .unwrap()
}
fn pair(c: &mut smb1396::Controller) -> Converter<'_> {
    Converter {
        controller: c,
        topology: Topology::Battery,
        paired: true,
        bound: Bound::new(ms(2), us(100)),
    }
}
#[test]
fn renew_and_reset() {
    let (mut b, out) = model();
    let (devices, probe) = smb1396_model::bus(ModelConfig::default());
    let line = out.clone();
    probe.connect(move || line.pump());
    let mut hardware = GeniModel::new(Geni::new(3));
    hardware.i2c = devices;
    let h = Sim::new(hardware, DMA_BASE);
    let mut i2c = qcom_geni::Controller::new(
        h.mmio(),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    h.run(i2c.start(&h)).unwrap();
    let mut dev = qcom_i2c_pmic::Controller::new(&mut i2c, ROUTING).unwrap();
    let mut ctrl = main_charger();
    let mut packet = qcom_pdphy::Controller::new(qcom_pdphy_model::CONFIG);
    h.run(configure(&mut ctrl, &mut packet, &mut b, &h));
    let mut fg = qcom_qg::Controller::new(qcom_qg_model::CONFIG);
    h.run(fg.start(&mut b, &h)).unwrap();
    let mut lines = LinesPort::new(&mut ctrl, 2500, true).unwrap();
    let mut pd = Port::new(charger_model::config()).unwrap();
    let contract = h.run(agreement(&mut pd, &mut lines, &mut packet, &mut b, &h));
    let grant = rate(&lines);
    let mut pumps = smb1396::Controller::new(smb1396_model::CONFIG).unwrap();
    let mut converter = pair(&mut pumps);
    let mut delivered = Vec::new();
    let mut sensor = Sensor {
        controller: &mut fg,
        wiring: WIRING,
        consume: |batch: Batch| delivered.push(batch),
    };
    let load = h
        .run(
            lines
                .secondary(
                    &pd,
                    Bus {
                        control: &mut b,
                        device: &mut dev,
                    },
                    &mut converter,
                    &mut sensor,
                )
                .start(&h, grant),
        )
        .unwrap();
    assert_eq!((load.input_ua, load.charge_ua), (2_200_000, 4_400_000));
    assert_eq!(lines.primary().grant(), Some(grant));
    assert_eq!(gauge(&mut b).regs[0x43], 128);
    assert!(out.pump());
    assert!(converter.controller.plan().unwrap().dual());
    assert_eq!(probe.limits().last(), Some(&2_200_000));
    assert_eq!(page(&mut b, BANK.usb)[USB_LIMIT as usize], 6);
    assert_eq!(
        h.run(lines.budget(&mut b, &h, contract, 500)),
        Err(Invalid::Conflict.into())
    );
    assert_eq!(
        h.run(lines.release(&mut b, &h)),
        Err(Invalid::Conflict.into())
    );
    let mut wrong = contract;
    wrong.request.draw = usb_pd::power::Draw::Pps(8620, 2500);
    assert_eq!(
        h.run(lines.threshold(&mut b, &h, Threshold::Transition(Some(wrong)))),
        Err(Invalid::Conflict.into())
    );
    b.log.clear();
    h.advance(s(9));
    let mut link = Link {
        controller: &mut packet,
        lines: &mut lines,
        cable: false,
        take: |b: &mut TargetBus| Ok(phy(b).take_irq()),
    };
    let renewed = h.run(pd.worker(&mut link, &mut b, &h).maintain()).unwrap();
    assert_eq!(renewed, contract);
    assert!(
        !b.log
            .iter()
            .any(|(p, _, wr, _)| *wr && (*p == BANK.misc || *p == BANK.usb))
    );
    h.run(
        lines
            .secondary(
                &pd,
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut converter,
                &mut sensor,
            )
            .check(&h),
    )
    .unwrap();
    gauge(&mut b).accum(12, 19_900, 250);
    phy(&mut b).reset();
    let mut link = Link {
        controller: &mut packet,
        lines: &mut lines,
        cable: false,
        take: |b: &mut TargetBus| Ok(phy(b).take_irq()),
    };
    let event = h.run(pd.worker(&mut link, &mut b, &h).poll());
    assert!(event.is_err() || pd.state() == charger::pd::State::Reset);
    assert!(!out.pump());
    assert_eq!(lines.agreement(), None);
    assert_eq!(lines.primary().secondary_state(), Branch::Interrupted);
    assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
    assert_eq!(page(&mut b, BANK.usb)[ADAPTER_ALLOW as usize], 0);
    h.run(
        lines
            .secondary(
                &pd,
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut converter,
                &mut sensor,
            )
            .stop(&h),
    )
    .unwrap();
    assert_eq!(lines.primary().grant(), None);
    assert_eq!(probe.limits().last(), Some(&0));
    assert_eq!(gauge(&mut b).regs[0x43], 0);
    assert_eq!(delivered.len(), 2);
    h.run(lines.release(&mut b, &h)).unwrap();
    h.run(ctrl.stop(&mut b, &h)).unwrap();
    h.run(i2c.stop(&h)).unwrap();
}
#[test]
fn stale_contract_and_lost_permission() {
    for error in 0..4 {
        let (mut b, out) = model();
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut ctrl = main_charger();
        let mut packet = qcom_pdphy::Controller::new(qcom_pdphy_model::CONFIG);
        h.run(configure(&mut ctrl, &mut packet, &mut b, &h));
        let mut lines = LinesPort::new(&mut ctrl, 2500, true).unwrap();
        let mut pd = Port::new(charger_model::config()).unwrap();
        h.run(agreement(&mut pd, &mut lines, &mut packet, &mut b, &h));
        let auth = rate(&lines);
        let (devices, probe) = smb1396_model::bus(ModelConfig::default());
        let line = out.clone();
        probe.connect(move || line.pump());
        let mut dev =
            qcom_i2c_pmic::Controller::new(i2c_model::SimI2c::new(devices), ROUTING).unwrap();
        let mut pumps = smb1396::Controller::new(smb1396_model::CONFIG).unwrap();
        let mut converter = pair(&mut pumps);
        let mut sense = |_| Ok(());
        let mut forged = auth.feed();
        forged.point.uv += 20_000;
        let wrong = lines
            .primary()
            .allocation(Role::Battery, forged, TOTAL, PRIMARY)
            .unwrap();
        b.log.clear();
        assert_eq!(
            h.run(
                lines
                    .secondary(
                        &pd,
                        Bus {
                            control: &mut b,
                            device: &mut dev
                        },
                        &mut converter,
                        &mut sense
                    )
                    .start(&h, wrong)
            ),
            Err(Invalid::Grant.into())
        );
        assert_eq!(b.log.len(), 0);
        h.run(
            lines
                .secondary(
                    &pd,
                    Bus {
                        control: &mut b,
                        device: &mut dev,
                    },
                    &mut converter,
                    &mut sense,
                )
                .start(&h, auth),
        )
        .unwrap();
        match error {
            0 => h.advance(s(11)),
            1 => smb1396_model::inject(
                &mut dev.bus_mut().bus,
                smb1396::Pump::Primary,
                Fault::Unplug,
            ),
            2 => page(&mut b, BANK.typec)[TYPE_C_MISC as usize] |= 0x80,
            _ => page(&mut b, BANK.usb)[USB_LIMIT as usize] += 1,
        }
        let result = h.run(
            lines
                .secondary(
                    &pd,
                    Bus {
                        control: &mut b,
                        device: &mut dev,
                    },
                    &mut converter,
                    &mut sense,
                )
                .check(&h),
        );
        assert!(result.is_err());
        assert!(!out.pump());
        assert_eq!(page(&mut b, BANK.charger)[CHG_ENABLE as usize] & 1, 0);
        assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
        assert_eq!(lines.primary().state(), State::Failed);
        assert_eq!(lines.primary().grant(), None);
        assert_eq!(probe.limits().last(), Some(&0));
    }
}
#[test]
fn wireless_system_path() {
    let (mut b, out) = model();
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut cfg = CONFIG;
    cfg.cap.dc_ma = 1500;
    let mut ctrl = Controller::new(cfg);
    h.run(ctrl.start(&mut b, &h)).unwrap();
    page(&mut b, BANK.dcdc)[qcom_smb5::regs::POWER_PATH as usize] = 9;
    page(&mut b, BANK.dc)[qcom_smb5::regs::RT_STS as usize] = 16;
    h.run(ctrl.usb(&mut b, &h, Input::Suspend)).unwrap();
    h.run(ctrl.dc(&mut b, &h, 300)).unwrap();
    h.run(ctrl.configure(&mut b, &h, PROFILE)).unwrap();
    h.run(ctrl.enable(&mut b, &h, true)).unwrap();
    let total = Load {
        charge_ua: 1_500_000,
        input_ua: 1_500_000,
        ..TOTAL
    };
    let auth = ctrl
        .allocation(
            Role::System,
            Feed {
                supply: Supply::Wireless,
                point: Point {
                    uv: 9_000_000,
                    ua: 1_500_000,
                },
            },
            total,
            300,
        )
        .unwrap();
    let (targets, probe) = smb1396_model::bus(ModelConfig {
        inputs: 1,
        ..ModelConfig::default()
    });
    probe.connect(move || out.pump());
    let mut dev = qcom_i2c_pmic::Controller::new(i2c_model::SimI2c::new(targets), ROUTING).unwrap();
    let mut pumps = smb1396::Controller::new(smb1396_model::CONFIG).unwrap();
    let mut converter = Converter {
        topology: Topology::System,
        ..pair(&mut pumps)
    };
    let mut sense = |_| Ok(());
    let load = h
        .run(
            ctrl.secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut converter,
                &mut sense,
            )
            .start(&h, auth),
        )
        .unwrap();
    assert_eq!(load.input_ua, 1_200_000);
    assert_eq!(load.charge_ua, 0);
    assert_eq!(
        h.run(ctrl.dc(&mut b, &h, 750)),
        Err(Error::Invalid(Invalid::Conflict))
    );
    h.run(
        ctrl.secondary(
            Bus {
                control: &mut b,
                device: &mut dev,
            },
            &mut converter,
            &mut sense,
        )
        .stop(&h),
    )
    .unwrap();
    assert_eq!(probe.limits().last(), Some(&0));
}
#[test]
fn different_request_with_equal_pmic_codes_and_detach() {
    let (mut b, _) = model();
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut ctrl = main_charger();
    let mut packet = qcom_pdphy::Controller::new(qcom_pdphy_model::CONFIG);
    h.run(configure(&mut ctrl, &mut packet, &mut b, &h));
    let mut lines = LinesPort::new(&mut ctrl, 2500, true).unwrap();
    let mut pd = Port::new(charger_model::config()).unwrap();
    let contract = h.run(agreement(&mut pd, &mut lines, &mut packet, &mut b, &h));
    let mut different = contract;
    different.request.draw = usb_pd::power::Draw::Pps(8600, 2500);
    h.run(lines.threshold(&mut b, &h, Threshold::Transition(Some(different))))
        .unwrap();
    assert_eq!(lines.agreement(), None);
    assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
    h.run(lines.threshold(&mut b, &h, Threshold::Explicit(contract)))
        .unwrap();
    assert_eq!(lines.agreement(), Some(contract));
    assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 0);
    b.target::<Page>(BANK.typec).unwrap().unplug = Some(0);
    assert!(
        h.run(lines.arbitrate(&mut b, &h, charger::pd::Arbitration::Sink))
            .is_err()
    );
    assert_eq!(lines.agreement(), None);
    assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
}
#[test]
fn connector_trip_with_pps() {
    use qcom_smb5::connector::{
        Cause, Limits, Monitor, Probe, Sampling, Scale, Side, State as Latch,
    };
    let (mut b, out) = model();
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut ctrl = main_charger();
    let mut packet = qcom_pdphy::Controller::new(qcom_pdphy_model::CONFIG);
    h.run(configure(&mut ctrl, &mut packet, &mut b, &h));
    let mut lines = LinesPort::new(&mut ctrl, 2500, true).unwrap();
    let mut pd = Port::new(charger_model::config()).unwrap();
    let contract = h.run(agreement(&mut pd, &mut lines, &mut packet, &mut b, &h));
    let auth = rate(&lines);
    let (devices, probe) = smb1396_model::bus(ModelConfig::default());
    let line = out.clone();
    probe.connect(move || line.pump());
    let mut dev = qcom_i2c_pmic::Controller::new(i2c_model::SimI2c::new(devices), ROUTING).unwrap();
    let mut pumps = smb1396::Controller::new(smb1396_model::CONFIG).unwrap();
    let mut converter = pair(&mut pumps);
    let mut sense = |_| Ok(());
    h.run(
        lines
            .secondary(
                &pd,
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut converter,
                &mut sense,
            )
            .start(&h, auth),
    )
    .unwrap();
    let mut adc = adc_model::Model::new(adc_model::ModelConfig {
        inputs: [800_000, 900_000],
        conversion: ms(1),
    });
    let probes = [0, 1].map(|channel| Probe {
        channel,
        scale: Scale::Voltage,
        valid: adc::Window::new(100_000, 1_000_000).unwrap(),
        curve: thermal::Curve::new(&[(1_000_000, 0), (100_000, 90_000)]).unwrap(),
    });
    let mut sensors = Monitor::new(
        probes,
        Limits {
            hot: 60_000,
            cool: 40_000,
            rise: None,
        },
        Sampling::LINUX,
    )
    .unwrap();
    assert_eq!(
        h.run(lines.monitor(&mut b, &h, &mut adc, &mut sensors, 25000)),
        Ok(None)
    );
    assert_eq!(lines.agreement(), Some(contract));
    assert!(out.pump());
    adc.level(1, 200_000).unwrap();
    let trip = Some(Cause::Hot(Side::Second));
    assert_eq!(
        h.run(lines.monitor(&mut b, &h, &mut adc, &mut sensors, 25000)),
        Ok(trip)
    );
    assert_eq!(lines.agreement(), None);
    assert_eq!(lines.primary().protection(), (Latch::Blocked, trip));
    assert_eq!(lines.primary().secondary_state(), Branch::Interrupted);
    assert!(!out.pump() && !out.signals().charging);
    assert!(
        h.run(lines.threshold(&mut b, &h, Threshold::Explicit(contract)))
            .is_err()
    );
    h.run(
        lines
            .secondary(
                &pd,
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut converter,
                &mut sense,
            )
            .stop(&h),
    )
    .unwrap();
    assert_eq!(probe.limits().last(), Some(&0));
    page(&mut b, BANK.usb)[qcom_smb5::regs::RT_STS as usize] = 0;
    page(&mut b, BANK.typec)[TYPE_C_MISC as usize] = 0;
    adc.level(1, 900_000).unwrap();
    h.run(ctrl.recover_connector(&mut b, &h, &mut adc, &mut sensors))
        .unwrap();
    assert_eq!(ctrl.protection(), (Latch::Clear, None));
    assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
}
struct Delayed<'a> {
    b: &'a mut TargetBus,
    at: Option<u8>,
    delay: core::time::Duration,
}
impl spmi::Spmi for Delayed<'_> {
    type Error = hw::Kind;
    async fn transfer<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        p: Peripheral,
        r: u8,
        d: spmi::Data<'_>,
    ) -> Result<(), hw::Kind> {
        let expire = p == BANK.charger
            && Some(r) == self.at
            && matches!(d,spmi::Data::Write(bytes) if r!=CHG_ENABLE||bytes[0]&1!=0);
        self.b.execute(p, r, d)?;
        if expire {
            self.at = None;
            hw::wait::delay(h, self.delay).await;
        }
        Ok(())
    }
}
#[test]
fn expiry_and_drift_during_primary_setup() {
    for at in [Some(qcom_smb5::regs::CHGR_CFG2), Some(CHG_ENABLE), None] {
        let (mut b, out) = model();
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut ctrl = main_charger();
        let mut packet = qcom_pdphy::Controller::new(qcom_pdphy_model::CONFIG);
        h.run(configure(&mut ctrl, &mut packet, &mut b, &h));
        let mut lines = LinesPort::new(&mut ctrl, 2500, true).unwrap();
        let mut pd = Port::new(charger_model::config()).unwrap();
        h.run(agreement(&mut pd, &mut lines, &mut packet, &mut b, &h));
        if at.is_none() {
            page(&mut b, BANK.usb)[USB_LIMIT as usize] += 1;
        }
        let mut slow = Delayed {
            b: &mut b,
            at,
            delay: s(11),
        };
        let profile = qcom_smb5::Charge {
            inhibit_mv: None,
            ..PROFILE
        };
        let result = h.run(lines.primary_charge(&mut slow, &h, &pd, profile));
        assert_eq!(slow.at, None);
        if at.is_some() {
            assert_eq!(result, Err(Invalid::Grant.into()));
        } else {
            assert_eq!(result, Err(qcom_smb5::Fault::Readback(USB_LIMIT).into()));
        }
        assert_eq!(lines.agreement(), None);
        assert!(!out.signals().charging);
        assert_eq!(page(&mut b, BANK.usb)[CMD_IL as usize] & 1, 1);
    }
}

#[test]
fn pd_vote_lifetime_and_current_share() {
    use qcom_smb5::{
        oplus::{Decision, Session, Source},
        regs::{FCC, JEITA_HARD},
    };
    for fault in 0..8 {
        let (mut bus, out) = model();
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut ctrl = main_charger();
        let mut packet = qcom_pdphy::Controller::new(qcom_pdphy_model::CONFIG);
        h.run(configure(&mut ctrl, &mut packet, &mut bus, &h));
        h.run(ctrl.thermal(&mut bus, &h, profile::MITIGATION, Some(profile::PLAN.trips)))
            .unwrap();
        let mut lines = LinesPort::new(&mut ctrl, 2500, true).unwrap();
        let mut pd = Port::new(charger_model::config()).unwrap();
        let contract = h.run(agreement(&mut pd, &mut lines, &mut packet, &mut bus, &h));
        let mut worker = Session::new(&battery::CAL, h.now()).unwrap();
        let feedback = h.run(lines.primary().feedback(&mut bus, &h)).unwrap();
        let mut reading = battery::sample(h.now());
        reading.vbus_uv = POINT.uv;
        let budget = reading.authorized.as_mut().unwrap();
        budget.charge_ua = 1_295_000;
        if fault == 1 {
            budget.input_ua = u32::from(PRIMARY) * 1000 - 1;
        }
        let source = if fault == 2 { Source::Qc } else { Source::Pd };
        let Decision::Charge(vote) = worker.update(reading, source, feedback).unwrap() else {
            panic!()
        };
        if fault == 3 {
            h.advance(s(5));
        }
        if fault == 4 {
            page(&mut bus, BANK.charger)[JEITA_HARD as usize] ^= 1;
        }
        let at = match fault {
            5 => Some(FCC),
            6 | 7 => Some(CHG_ENABLE),
            _ => None,
        };
        let mut slow = Delayed {
            b: &mut bus,
            at,
            delay: s(if fault == 7 { 11 } else { 5 }),
        };
        let result = h.run(lines.primary_vote(&mut slow, &h, &pd, profile::PLAN, vote));
        assert_eq!(slow.at, None);
        if fault == 0 {
            result.unwrap();
            assert_eq!(page(&mut bus, BANK.charger)[FCC as usize], 25);
            assert!(out.signals().charging);
            assert_eq!(lines.agreement(), Some(contract));
            h.run(lines.withdraw(&mut bus, &h)).unwrap();
        } else if fault == 4 {
            assert_eq!(result, Err(qcom_smb5::Fault::Readback(JEITA_HARD).into()));
        } else {
            assert_eq!(result, Err(Invalid::Grant.into()), "{fault}");
            if fault == 5 || fault == 6 {
                assert_eq!(pd.contract(h.now()), Some(contract));
            }
        }
        assert_eq!(lines.agreement(), None);
        assert!(!out.signals().charging);
        assert_eq!(page(&mut bus, BANK.usb)[CMD_IL as usize] & 1, 1);
    }
}
