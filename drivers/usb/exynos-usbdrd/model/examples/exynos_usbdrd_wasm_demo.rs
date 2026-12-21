//! USB, remote wake and a two-lane DP reservation.
use dp::{Drive, Lanes, Link, Rate, alt::Pin};
use exynos_usbdrd::{Boot, Config, Controller, Display, Line, Reference, Revision, Wake};
use exynos_usbdrd_model::{ModelConfig, PhyModel, resources, windows};
use sim::{DMA_BASE, Sim};
use usb_pd::typec::Orientation;

fn main() {
    let s = Sim::new(PhyModel::new(ModelConfig::default()), DMA_BASE);
    let cfg = Config::new(Revision::V700, Reference::Mhz19_2, Boot::Rom);
    let mut p = Controller::new(windows(s.mmio()), cfg).unwrap();
    let mut set = resources(&s);
    s.run(async {
        p.start(&s, Orientation::Cc2, true, &mut set).await.unwrap();
        let display = Display {
            pin: Pin::D,
            link: Link::new(Rate::Hbr, Lanes::Two),
            boost: false,
        };
        p.configure_dp(&s, display).await.unwrap();
        p.activate_dp(&s).await.unwrap();
        p.drive(&s, [Drive::request(5); 4]).await.unwrap();
        println!("crossbar {:?}, firmware {:?}", p.mux(), p.firmware_id());
        p.leave_dp(&s).await.unwrap();
        p.suspend(&s, Wake { hs: true, u3: None }).await.unwrap();
        s.with_device(|m, _| m.wake(Line::Wake));
        let irq = p.irq_handle().take_irq(Line::Wake).unwrap();
        println!("wake {:?}", p.on_irq(&s, irq).await.unwrap());
        p.resume(&s).await.unwrap();
        p.stop(&s, &mut set).await.unwrap();
    });
    s.with_device(|m, _| {
        assert_eq!(m.violations(), 0);
        assert_eq!(m.votes(), 0);
    });
}
