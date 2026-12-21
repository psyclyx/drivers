//! Negotiate with a shared PMIC interrupt controller, SPMI channels,
//! CC detector, charger and separate packet windows.
use charger::pd::Port;
use hw::{Diag, Kind, Mmio, Sleep, error::BusError, irq::Trigger, time::s};
use probe::{Faulty, Removal, audit};
use qcom_pdphy::{
    Controller, Filter, Irq,
    policy::{Interrupts, Link},
};
use qcom_pdphy_model::{CONFIG, PAGE, Phy, SINK};
use qcom_smb5::{
    Controller as Charger,
    policy::Port as Cc,
    regs::{TYPE_C_MISC, TYPE_C_SNK},
};
use qcom_smb5_model::{BANK, Page};
use qcom_spmi::{Config as ArbConfig, Controller as Arb, Source};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use sim::{DMA_BASE, Sim};

fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn source(bit: u8) -> Source {
    Source { page: PAGE, bit }
}
struct Irqs;
impl<M: Mmio + Clone> Interrupts<Arb<M>> for Irqs {
    async fn take<H: Sleep + Diag + ?Sized>(&mut self, b: &mut Arb<M>, h: &H) -> Result<Irq, Kind> {
        let mut bits = 0;
        for bit in [2, 3] {
            let handle = b.irq_handle(source(bit)).map_err(kind)?;
            if let Some(event) = handle.take_irq().map_err(kind)? {
                b.on_irq(h, event).await.map_err(kind)?;
                bits |= 1 << bit;
            }
        }
        Ok(Irq(bits))
    }
}
fn device() -> ArbModel {
    let mut d = ArbModel::new(ModelConfig::default());
    for (i, page) in qcom_smb5_model::PAGES.into_iter().chain([PAGE]).enumerate() {
        d.assign(i as u16, page, 0, true);
    }
    let mut peer = charger_model::Partner::default();
    peer.advertise();
    let mut phy = Phy::default();
    phy.partner = Some(peer);
    d.bus = qcom_smb5_model::bus().with(PAGE, phy);
    let cc = d.bus.target::<Page>(BANK.typec).unwrap();
    cc.regs[TYPE_C_MISC as usize] = 9;
    cc.regs[TYPE_C_SNK as usize] = 2;
    d
}
fn run(plan: &Removal) -> (Sim<ArbModel>, Result<(), Kind>) {
    let hal = Sim::new(device(), DMA_BASE);
    let regs = Faulty::new(hal.mmio(), plan);
    let result = hal
        .run_within(s(1), async {
            let mut bus = Arb::new(
                windows(&regs),
                ArbConfig {
                    channels: 8,
                    ..ArbConfig::HOLI
                },
            );
            bus.start(&hal).map_err(kind)?;
            for bit in [2, 3] {
                bus.enable(&hal, source(bit), Trigger::Rising)
                    .await
                    .map_err(kind)?;
            }
            let mut main = Charger::new(qcom_smb5_model::CONFIG);
            main.start(&mut bus, &hal).await.map_err(kind)?;
            let mut ctrl = Controller::new(CONFIG);
            ctrl.start(&mut bus, &hal, SINK, Filter::PORT)
                .await
                .map_err(kind)?;
            let mut lines = Cc::new(&mut main, 1800, false).unwrap();
            let mut link = Link {
                controller: &mut ctrl,
                lines: &mut lines,
                cable: false,
                take: Irqs,
            };
            let mut policy = Port::new(charger_model::config()).unwrap();
            let mut worker = policy.worker(&mut link, &mut bus, &hal);
            worker.attach(false, false, false).await.map_err(kind)?;
            worker.discover(false).await.map_err(kind)?;
            let request = worker.port().best_fixed(0).unwrap();
            let contract = worker.request(request).await.map_err(kind)?;
            assert_eq!(contract.point().unwrap().uv, 9_000_000);
            policy.detach(&hal);
            lines.release(&mut bus, &hal).await.map_err(kind)?;
            ctrl.stop(&mut bus, &hal).await.map_err(kind)?;
            for bit in [2, 3] {
                bus.disable(&hal, source(bit)).await.map_err(kind)?;
            }
            bus.stop(&hal).map_err(kind)
        })
        .expect("hung");
    (hal, result)
}
#[test]
fn arbiter_to_policy() {
    let plan = Removal::after(u64::MAX);
    let (h, result) = run(&plan);
    result.unwrap();
    assert_eq!(audit::fences(&h.records(), map()).count(), 0);
    assert_eq!(audit::sync(&h.records(), map()).count(), 0);
    h.with_device(|d, _| {
        assert_eq!(d.bus.target::<Phy>(PAGE).unwrap().tx.len(), 1);
        assert_eq!(d.bus.pending(PAGE), 0);
    });
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 2);
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match run(&removal).1 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}

#[test]
fn worker_futures() {
    let h = Sim::new(device(), DMA_BASE);
    let mut main = Charger::new(qcom_smb5_model::CONFIG);
    let mut real = qcom_smb5_model::bus();
    h.run(main.start(&mut real, &h)).unwrap();
    let hal = hw::NopHal::new();
    let mut bus = Arb::new(windows(&hw::testing::ZeroMmio), ArbConfig::HOLI);
    let mut ctrl = Controller::new(CONFIG);
    let mut lines = Cc::new(&mut main, 0, false).unwrap();
    let mut link = Link {
        controller: &mut ctrl,
        lines: &mut lines,
        cable: false,
        take: Irqs,
    };
    let mut policy = Port::new(charger_model::config()).unwrap();
    let mut worker = policy.worker(&mut link, &mut bus, &hal);
    {
        let f = worker.discover(true);
        hw::testing::assert_send(&f);
        println!("discover {}", size_of_val(&f));
    }
    {
        let f = worker.poll();
        hw::testing::assert_send(&f);
        println!("poll {}", size_of_val(&f));
    }
}
