//! Audit and removal over a real pin controller, plus removal and
//! cancellation at every platform operation.
mod common;
use common::*;
use gpio::{Bias, Gpio};
use hw::{Diag, Kind, Mmio, Sleep, error::BusError, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller as Tlmm, Mode, Pin, regs::TLMM};
use qcom_tlmm_model::TlmmModel;
use qcom_wcn_power::{Board, Client, Controller, Line, Result, Side, State, canoe};
use qcom_wcn_power_model::{Injection, Model};
use regulator::demand::Demand;
use sim::{DMA_BASE, Sim};

type Outcome<T> = core::result::Result<T, Kind>;

/// Lines on TLMM pads, the rest on the model.
struct Pads<'a, M> {
    pins: Tlmm<M>,
    rest: &'a mut Model<'static>,
}
fn pin(line: Line) -> Pin {
    // The phone uses 16, 18, 204 and 205 plus a PMIC pin. These
    // numbers are free on the older pin controller of this test.
    let n = match line {
        Line::WlanEnable => 22,
        Line::SwControl => 25,
        Line::BluetoothEnable => 26,
        Line::HostSol => 23,
        Line::DeviceSol => 24,
    };
    Pin::new(n).unwrap()
}
impl<M: Mmio> Pads<'_, M> {
    fn setup(&mut self) -> Outcome<()> {
        for (line, mode) in [
            (Line::WlanEnable, Mode::Output(false)),
            (Line::BluetoothEnable, Mode::Output(false)),
            (Line::HostSol, Mode::Output(false)),
            (Line::SwControl, Mode::Input),
            (Line::DeviceSol, Mode::Input),
        ] {
            let r = self.pins.configure(pin(line), mode, Bias::None, 2);
            r.map_err(|e| e.bus_kind())?;
        }
        Ok(())
    }
}
impl<M: Mmio> Board for Pads<'_, M> {
    type Error = Kind;
    async fn demand<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        side: Side,
        rail: usize,
        request: Demand,
    ) -> Outcome<()> {
        self.rest.demand(h, side, rail, request).await
    }
    async fn drive<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
        high: bool,
    ) -> Outcome<()> {
        self.pins.set(pin(line), high).map_err(|e| e.bus_kind())?;
        // The posted write is confirmed before any delay starts.
        self.pins.get(pin(line)).map_err(|e| e.bus_kind())?;
        self.rest.drive(h, line, high).await
    }
    fn sample<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        line: Line,
    ) -> impl Future<Output = Outcome<bool>> {
        core::future::ready(self.pins.get(pin(line)).map_err(|e| e.bus_kind()))
    }
    async fn clock<H: Sleep + Diag + ?Sized>(&mut self, h: &H, on: bool) -> Outcome<()> {
        self.rest.clock(h, on).await
    }
    async fn message<H: Sleep + Diag + ?Sized>(&mut self, h: &H, text: &str) -> Outcome<()> {
        self.rest.message(h, text).await
    }
    async fn bandwidth<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        path: usize,
        vote: (u32, u32),
    ) -> Outcome<()> {
        self.rest.bandwidth(h, path, vote).await
    }
}

async fn scenario<B: Board, H: Sleep + Diag>(
    c: &mut Controller<'_>,
    b: &mut B,
    h: &H,
) -> Result<()> {
    c.configure(b, h).await?;
    c.wlan_on(b, h).await?;
    c.retrain(b, h).await?;
    c.bandwidth(b, h, 7).await?;
    c.bluetooth_on(b, h).await?;
    c.client_on(b, h, Client::Uwb).await?;
    c.wlan_ready(b, h).await?;
    c.bluetooth_retain(b, h, true).await?;
    c.client_retain(b, h, Client::Uwb, true).await?;
    c.host_sol(b, h).await?;
    c.bluetooth_retain(b, h, false).await?;
    c.software_control(b, h).await?;
    c.device_sol(b, h).await?;
    c.client_off(b, h, Client::Uwb).await?;
    c.bluetooth_off(b, h).await?;
    c.wlan_off(b, h).await
}

fn run(plan: &Removal) -> (Sim<TlmmModel>, Outcome<()>) {
    let (_, mut rest, mut c) = world();
    let s = Sim::new(TlmmModel::default(), DMA_BASE);
    s.with_device(|d, _| d.input(pin(Line::DeviceSol), true));
    let mut b = Pads {
        pins: Tlmm::new(Faulty::new(s.mmio(), plan)),
        rest: &mut rest,
    };
    let result = s
        .run_within(ms(5000), async {
            b.setup()?;
            scenario(&mut c, &mut b, &s).await.map_err(|e| e.kind())
        })
        .expect("hung");
    // With the pins gone the enables stay up, and the supplies are
    // withdrawn regardless, as in the kernel.
    if result.is_ok() {
        assert_eq!(rest.violations, [""; 0]);
    }
    (s, result)
}

#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = run(&plan);
    r.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, TLMM).count(), 0);
    assert_eq!(audit::sync(&trace, TLMM).count(), 0);
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 20);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}

#[test]
fn removal_and_cancellation_at_every_operation() {
    let total = {
        let (s, mut b, mut c) = world();
        s.run_within(ms(5000), scenario(&mut c, &mut b, &s))
            .unwrap()
            .unwrap();
        assert!(b.dark() && b.violations.is_empty());
        b.operations()
    };
    println!("{total} operations");
    for k in 0..total {
        for stall in [false, true] {
            let (s, mut b, mut c) = world();
            if stall {
                b.inject(k, Injection::Stall);
            } else {
                b.vanish_at(k);
            }
            let r = s.run_within(ms(5000), scenario(&mut c, &mut b, &s));
            if stall {
                assert_eq!(r, None, "k={k}");
            } else {
                assert_eq!(r, Some(Err(qcom_wcn_power::Error::Gone)), "k={k}");
            }
            // The record covers every vote that reached the board.
            b.restore();
            for (side, rails) in [
                (Side::Wlan, canoe::WLAN.len()),
                (Side::Bluetooth, canoe::BLUETOOTH.len()),
            ] {
                for i in 0..rails {
                    assert!(
                        b.demand_of(side, i) == Demand::OFF || c.held(side) & (1 << i) != 0,
                        "k={k} {side:?} {i}"
                    );
                }
            }
            s.run_within(ms(1000), async {
                c.client_off(&mut b, &s, Client::Uwb).await?;
                c.bluetooth_off(&mut b, &s).await?;
                c.wlan_off(&mut b, &s).await
            })
            .unwrap()
            .unwrap();
            assert!(b.dark(), "k={k} stall={stall}");
            assert_eq!(c.state(Side::Wlan), State::Off);
            assert!(b.bandwidth.values().all(|v| *v == (0, 0)), "k={k}");
        }
    }
}
