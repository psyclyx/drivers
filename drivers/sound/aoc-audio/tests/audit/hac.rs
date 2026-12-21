//! Optional hearing-aid compatibility amplifier enable.
//! linux: aoc_alsa_card.c aoc_of_parse_hac_amp and
//! aoc_alsa_ctl.c hac_amp_en_get / hac_amp_en_set.
use super::{Echo, IPC, common, map, sweep};
use aoc_audio::{
    Service,
    voice::{Call, Leg, Session},
};
use aoc_audio_model::{Model as Firmware, ModelConfig};
use exynos_pinctrl::{Controller as Pads, Group, regs::PINCTRL};
use exynos_pinctrl_model::PinModel;
use google_aoc::{Config, Controller, Kind};
use google_aoc_model::{Layout, Model, duplex, mailbox};
use gpio::Line;
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};
fn run(plan: &Removal) -> (Sim<Model>, Result<(), hw::Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let irq = mailbox();
    let group = Group::Peric0;
    let pins = Sim::new(PinModel::new(group), DMA_BASE);
    let service = Service::Output;
    let table = Layout::new(&[duplex(service.name(), Kind::Queue, 128, 2)]);
    let result = s
        .run_within(ms(100), async {
            let mut pads = Pads::new(Faulty::new(pins.mmio(), plan), group);
            let amplifier = Line {
                pin: group.named("gpp1", 3).unwrap(),
                active_low: true,
            };
            amplifier.output_checked(&mut pads, false)?;
            let mut aoc = Controller::new(
                Faulty::new(s.mmio(), plan),
                s.alloc(4096, 4096),
                Config::LINUX,
            )
            .map_err(map)?;
            s.with_bus(|bus| table.publish(&mut bus.region_mut(DMA_BASE)[IPC..]));
            aoc.handoff(&s, IPC).map_err(map)?;
            let mb =
                gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
                    .map_err(map)?;
            let mut fw = Firmware::new(ModelConfig::new(service));
            let mut link = common::link(service);
            let mut request = [0; 128];
            let mut call = Session::new(Call::Modem);
            let mut endpoint = Echo {
                s: &s,
                port: aoc.open(0, &mb, 1, &s).map_err(map)?,
                service: &table.services[0],
                audio: &mut fw,
            };
            let mut voice = link.bind(&mut endpoint, &mut request).map_err(map)?;
            call.acquire(&mut voice, &s, Leg::Downlink)
                .await
                .map_err(map)?;
            call.acquire(&mut voice, &s, Leg::Uplink)
                .await
                .map_err(map)?;
            // The HAC signal is an independent local GPIO. A route owner
            // can switch it while the one shared telephony command is active.
            assert!(!amplifier.read(&pads).map_err(map)?);
            amplifier.write_checked(&mut pads, true)?;
            assert!(amplifier.read(&pads).map_err(map)?);
            call.release(&mut voice, &s, Leg::Uplink)
                .await
                .map_err(map)?;
            amplifier.write_checked(&mut pads, false)?;
            assert!(!amplifier.read(&pads).map_err(map)?);
            call.release(&mut voice, &s, Leg::Downlink)
                .await
                .map_err(map)?;
            assert_eq!(fw.calls, 0);
            assert_eq!(fw.history.len(), 2);
            Ok(())
        })
        .expect("telephony timeout");
    if result.is_ok() {
        let trace = pins.records();
        assert_eq!(audit::fences(&trace, PINCTRL).count(), 0);
        assert_eq!(audit::sync(&trace, PINCTRL).count(), 0);
    }
    (s, result)
}
#[test]
fn shared_call_and_local_hac_control() {
    sweep(21, run);
}
