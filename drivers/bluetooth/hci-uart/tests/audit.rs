//! Power and vendor boot over real UART and GPIO adapters. Feed the
//! independent H:4 peer only the bytes actually emitted by the serial engine.
mod common;
use bt_hci::{Transport, XportError};
use common::*;
use exynos_usi_model::UsiModel;
use gpio::{Bias, Line};
use hci_uart::{NoWake, bcm, command_only, qca};
use hci_uart_model::{ModelConfig, Profile, Radio};
use hw::{Diag, Kind, Sleep, error::BusError, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_geni_model::GeniModel;
use sim::{Ctx, DMA_BASE, Device, Sim};
use std::collections::VecDeque;
use uart::Uart;
use uart_model::Peer;

trait Engine: Device {
    fn tx(&self) -> &[u8];
    fn feed(&mut self, cx: &mut Ctx, src: &[u8]) -> usize;
}
impl Engine for UsiModel {
    fn tx(&self) -> &[u8] {
        &self.console
    }
    fn feed(&mut self, _: &mut Ctx, src: &[u8]) -> usize {
        for &b in src {
            self.receive(b, 0);
        }
        src.len()
    }
}
impl Engine for GeniModel {
    fn tx(&self) -> &[u8] {
        &self.tx
    }
    fn feed(&mut self, cx: &mut Ctx, src: &[u8]) -> usize {
        self.receive_burst(cx, src)
    }
}
struct Bridge<'a, U, D> {
    sim: &'a Sim<D>,
    uart: U,
    line: uart::Line,
    radio: Radio,
    rx: VecDeque<u8>,
    fed: usize,
}
impl<'a, U, D> Bridge<'a, U, D> {
    fn new(sim: &'a Sim<D>, uart: U, profile: Profile) -> Self {
        Self {
            sim,
            uart,
            line: BOOT,
            radio: Radio::new(ModelConfig::new(profile)),
            rx: VecDeque::new(),
            fed: 0,
        }
    }
}
impl<U: Uart, D: Engine> Uart for Bridge<'_, U, D> {
    type Error = U::Error;
    async fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: uart::Line,
    ) -> Result<(), Self::Error> {
        self.uart.set_line(h, line).await?;
        self.line = line;
        self.radio.switched(line, &mut self.rx);
        Ok(())
    }
    fn write(&mut self, src: &[u8]) -> Result<usize, Self::Error> {
        let at = self.sim.with_device(|m, _| m.tx().len());
        let n = self.uart.write(src)?;
        self.sim
            .with_device(|m, _| self.radio.receive(self.line, &m.tx()[at..], &mut self.rx));
        Ok(n)
    }
    fn read(&mut self, dst: &mut [u8]) -> Result<usize, Self::Error> {
        if self.fed == 0 && !self.rx.is_empty() {
            let limit = self.rx.len().min(16);
            let chunk = &self.rx.make_contiguous()[..limit];
            self.fed = self.sim.with_device(|m, cx| m.feed(cx, chunk));
            self.rx.drain(..self.fed);
        }
        let n = self.uart.read(dst)?;
        self.fed -= n;
        Ok(n)
    }
    fn tx_idle(&mut self) -> Result<bool, Self::Error> {
        self.uart.tx_idle()
    }
}
const fn wire<P: Copy>(pin: P) -> Line<P> {
    Line {
        pin,
        active_low: false,
    }
}
fn class(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn link(e: XportError) -> Kind {
    if e == XportError::Gone {
        Kind::Gone
    } else {
        Kind::Device
    }
}
fn broadcom(plan: &Removal) -> Result<(), Kind> {
    use exynos_pinctrl::{Group, Mode};
    use exynos_usi::{Config, Controller, Protocol, regs};
    let group = Group::Peric0;
    let g = Sim::new(exynos_pinctrl_model::PinModel::new(group), DMA_BASE);
    let protocol = Protocol::Uart {
        baud: BOOT.baud,
        flow: true,
        debug: false,
    };
    let s = Sim::new(
        UsiModel::new(exynos_usi_model::ModelConfig { protocol }),
        DMA_BASE,
    );
    let result = s
        .run_within(ms(1500), async {
            let mut ctrl = Controller::new(
                Faulty::new(s.mmio(), plan),
                Config::zumapro(protocol, 96_000_000),
            )
            .map_err(class)?;
            ctrl.start(&s).await.map_err(class)?;
            let mut gpio = exynos_pinctrl::Controller::new(Faulty::new(g.mmio(), plan), group);
            let pins = bcm::Pins {
                enable: wire(group.pin(0, 0).unwrap()),
                device_wake: wire(group.pin(0, 1).unwrap()),
                host_wake: wire(group.pin(0, 2).unwrap()),
                latch: Some(wire(group.pin(0, 3).unwrap())),
                timesync: Some(wire(group.pin(0, 4).unwrap())),
            };
            for pin in [pins.enable, pins.device_wake] {
                gpio.configure(pin.pin, Mode::Output(false), Bias::None, 2)
                    .map_err(class)?;
            }
            gpio.configure(pins.host_wake.pin, Mode::Input, Bias::Down, 2)
                .map_err(class)?;
            let mut power = bcm::Power::new(pins, bcm::PowerTiming::LINUX).unwrap();
            power.claim(&mut gpio).map_err(class)?;
            power.start(&mut gpio, &s).await.map_err(class)?;
            let mut u = Bridge::new(&s, &mut ctrl, Profile::Broadcom);
            let mut buffers = Buffers::new();
            let mut c = buffers.controller();
            c.probe_bcm(&mut u, &s, None).await.map_err(class)?;
            let opt = bcm::Options {
                sleep: Some(pins.sleep_mode()),
                ..bcm::Options::linux(HIGH)
            };
            c.load_bcm(&mut u, &s, Some(hcd()), opt)
                .await
                .map_err(class)?;
            power.arm(&mut gpio, s.now()).map_err(class)?;
            {
                let mut port = c.port(&mut u, &s, command_only, power.wake(&mut gpio));
                port.open(&s).await.map_err(link)?;
                port.send_command(&s, &[3, 0x0c, 0]).await.map_err(link)?;
                let mut packets = 0;
                port.suspend(&s, |_| packets += 1).await.map_err(class)?;
                assert_eq!(packets, 1);
                port.resume(&s).await.map_err(class)?;
                port.close(&s).await.map_err(link)?;
            }
            power.mask(&mut gpio).map_err(class)?;
            power.stop(&mut gpio, &s).await.map_err(class)?;
            assert_eq!(u.radio.errors, 0);
            assert_eq!(u.radio.baud, HIGH);
            ctrl.stop(&s);
            Ok(())
        })
        .expect("bounded");
    assert_eq!(audit::fences(&s.records(), regs::UART).count(), 0);
    assert_eq!(audit::sync(&s.records(), regs::UART).count(), 0);
    assert_eq!(
        audit::fences(&g.records(), exynos_pinctrl::regs::PINCTRL).count(),
        0
    );
    assert_eq!(
        audit::sync(&g.records(), exynos_pinctrl::regs::PINCTRL).count(),
        0
    );
    result
}
async fn qca_boot(
    s: &Sim<GeniModel>,
    g: &Sim<qcom_tlmm_model::TlmmModel>,
    plan: &Removal,
    uart: impl Uart,
) -> Result<(), Kind> {
    use qcom_tlmm::{Mode, Pin};
    let mut gpio = qcom_tlmm::Controller::new(Faulty::new(g.mmio(), plan));
    let enable = Pin::new(0).unwrap();
    let status = Pin::new(1).unwrap();
    gpio.configure(enable, Mode::Output(false), Bias::None, 2)
        .map_err(class)?;
    gpio.configure(status, Mode::Input, Bias::None, 2)
        .map_err(class)?;
    g.with_device(|m, _| m.input(status, true));
    let mut power = qca::Power::new(
        qca::Plan {
            present: qca::Supply::IO | qca::Supply::CORE,
            retention: qca::Supply::CORE,
            enable: Some(wire(enable)),
            status: Some(wire(status)),
        },
        qca::PowerTiming::LINUX,
    )
    .unwrap();
    power.claim(&mut gpio).map_err(class)?;
    let mut u = Bridge::new(s, uart, Profile::Qualcomm);
    let mut action = async |_, _| true;
    power
        .start(&mut u, s, &mut gpio, &mut action)
        .await
        .map_err(class)?;
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    c.probe_qca(&mut u, s).await.map_err(class)?;
    c.load_qca(&mut u, s, files(&patch(64, 3), &mut nvm(), true), None)
        .await
        .map_err(class)?;
    {
        let mut port = c.port(&mut u, s, command_only, NoWake);
        port.open(s).await.map_err(link)?;
        port.send_command(s, &[3, 0x0c, 0]).await.map_err(link)?;
        // RX of the wake acknowledgement releases the command.
        port.recv(s).map_err(link)?;
        port.close(s).await.map_err(link)?;
    }
    power
        .stop(&mut u, s, &mut gpio, &mut action)
        .await
        .map_err(class)?;
    assert_eq!(u.radio.errors, 0);
    assert_eq!(u.radio.images.len(), 2);
    Ok(())
}
fn qualcomm(plan: &Removal) -> Result<(), Kind> {
    geni(plan, false)
}
fn serial_dma(plan: &Removal) -> Result<(), Kind> {
    geni(plan, true)
}
fn geni(plan: &Removal, dma: bool) -> Result<(), Kind> {
    use qcom_geni::{
        Config, Controller, Payloads, Protocol, regs,
        uart::{DmaPort, Source, Timeouts},
    };

    let protocol = Protocol::Uart {
        baud: BOOT.baud,
        flow: true,
    };
    let g = Sim::new(qcom_tlmm_model::TlmmModel::default(), DMA_BASE);
    let s = Sim::new(
        GeniModel::new(qcom_geni_model::ModelConfig::new(protocol.id())),
        DMA_BASE,
    );
    let result = s
        .run_within(ms(1500), async {
            let m = Faulty::new(s.mmio(), plan);
            let cfg = Config::holi(protocol, 7_372_800);
            let clock = async |baud| {
                Source::select(
                    &[
                        Source {
                            hz: 7_372_800,
                            index: 0,
                        },
                        Source {
                            hz: 48_000_000,
                            index: 1,
                        },
                    ],
                    baud,
                )
            };
            if dma {
                let data = Payloads {
                    tx: s.alloc(64, 64),
                    rx: s.alloc(2048, 64),
                };
                let mut u =
                    DmaPort::new(m, &s, data, s.alloc(2048, 64), cfg, clock).map_err(class)?;
                u.start(&s).await.map_err(class)?;
                qca_boot(&s, &g, plan, &mut u).await?;
                u.stop(&s).await.map_err(class)
            } else {
                let mut ctrl = Controller::new(m, cfg).map_err(class)?;
                ctrl.start(&s).await.map_err(class)?;
                let uart = ctrl
                    .uart_with_clock(clock, Timeouts::LINUX)
                    .map_err(class)?;
                qca_boot(&s, &g, plan, uart).await?;
                ctrl.stop(&s).await.map_err(class)
            }
        })
        .expect("bounded");
    assert_eq!(audit::fences(&s.records(), regs::GENI).count(), 0);
    assert_eq!(audit::sync(&s.records(), regs::GENI).count(), 0);
    assert_eq!(
        audit::fences(&g.records(), qcom_tlmm::regs::TLMM).count(),
        0
    );
    assert_eq!(audit::sync(&g.records(), qcom_tlmm::regs::TLMM).count(), 0);
    result
}
#[test]
fn serial_and_pins() {
    broadcom(&Removal::after(u64::MAX)).unwrap();
    qualcomm(&Removal::after(u64::MAX)).unwrap();
    serial_dma(&Removal::after(u64::MAX)).unwrap();
}
#[test]
fn surprise_removal_at_every_access() {
    for (name, run) in [
        ("broadcom", broadcom as fn(&Removal) -> Result<(), Kind>),
        ("qualcomm", qualcomm),
        ("qualcomm DMA", serial_dma),
    ] {
        let plan = Removal::after(u64::MAX);
        run(&plan).unwrap();
        assert!(plan.accesses() > 30);
        println!("{name} {} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let fault = Removal::after(k);
            match run(&fault) {
                Ok(()) => assert_eq!(fault.lost_reads(), 0, "{name} k={k}"),
                Err(e) => assert_eq!(e, Kind::Gone, "{name} k={k}"),
            }
        }
    }
}

#[test]
fn falling_edges_reach_the_in_band_sleep_receiver() {
    use qcom_geni::{
        Config, Payloads, Protocol,
        uart::{DmaPort, Source},
    };
    let protocol = Protocol::Uart {
        baud: BOOT.baud,
        flow: true,
    };
    let s = Sim::new(
        GeniModel::new(qcom_geni_model::ModelConfig::new(protocol.id())),
        DMA_BASE,
    );
    let data = Payloads {
        tx: s.alloc(64, 64),
        rx: s.alloc(2048, 64),
    };
    let mut uart = DmaPort::new(
        s.mmio(),
        &s,
        data,
        s.alloc(2048, 64),
        Config::holi(protocol, 7_372_800),
        async |_| {
            Some(Source {
                hz: 48_000_000,
                index: 1,
            })
        },
    )
    .unwrap();
    s.run(uart.start(&s)).unwrap();
    let mut u = Bridge::new(&s, uart, Profile::Qualcomm);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_qca(&mut u, &s)).unwrap();
    s.run(c.load_qca(&mut u, &s, files(&patch(74, 0), &mut nvm(), true), None))
        .unwrap();
    {
        let mut port = c.port(&mut u, &s, command_only, NoWake);
        s.run(port.open(&s)).unwrap();
        s.run(port.suspend(&s, |_| panic!())).unwrap();
    }
    assert_eq!(u.fed, 0);
    assert!(u.rx.is_empty());
    let mut uart = u.uart;
    s.run(uart.suspend(&s, 0xfd)).unwrap();
    let start = s.with_device(|m, _| m.tx.len());
    for i in 0..6 {
        assert_eq!(uart.wake_edge(), Ok(i == 2));
    }
    s.run(uart.resume(&s)).unwrap();
    {
        let mut port = c.port(&mut uart, &s, command_only, NoWake);
        s.run(port.resume(&s)).unwrap();
        // The GENI prefix already carries WAKE_IND. Do not also
        // synthesize a wake indication in the transport.
        assert_eq!(port.recv(&s), Ok(None));
        assert!(port.controller().ibs().unwrap().receiving());
        port.service_tx().unwrap();
        s.with_device(|m, cx| {
            assert_eq!(&m.tx[start..], &[0xfc]);
            assert_eq!(m.receive_burst(cx, &[0xfe]), 1);
        });
        assert_eq!(port.recv(&s), Ok(None));
        assert!(port.controller().ibs().unwrap().asleep());
        s.run(port.close(&s)).unwrap();
    }
    s.run(uart.stop(&s)).unwrap();
}
