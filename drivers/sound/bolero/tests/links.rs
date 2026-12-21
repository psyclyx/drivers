//! Two independent simulated SWRM blocks, a real WCD937x driver on
//! the links, and a digital codec sharing the same virtual time.
#[path = "links/avs.rs"]
mod avs;
mod common;
use q6::{adm::Path as Purpose, afe::CodecDma};
#[path = "links/pins.rs"]
mod pins;
use bolero::{Bank, Channel, Family, Input, Output};
use bolero_model::Supply;
use common::{hp, mic, playback, world};
use hw::time::ms;
use lpass_clock::Manager;
use qcom_swr::{Clock, Controller as Host, Cpu, PortTiming, Table};
use qcom_swr_model::{Model as Swr, ModelConfig as HostConfig};
use sim::{DMA_BASE, Sim};
use soundwire::{Id, Mapping, Number, Path, Port, Protocol, Request, Timing};
use soundwire_model::{Memory, Model as Bus, ModelConfig as BusConfig, Peripheral};
use wcd937x::{
    Adc2, Binding, Capture, Channel as Wire, Config, Controller, Events, Headphone, Headset, Links,
    Mode, Playback, Power, Protection, Routes, Signals,
};
use wcd937x_model::{Model, ModelConfig};
struct Wiring {
    paths: [Path; 3],
    bindings: [Binding; 3],
}

impl Wiring {
    fn routes(&mut self, clock: Clock, links: Links, signals: Signals) -> Routes<'_> {
        // Synthetic channel keys. The ADC uses peripheral bit zero
        // and manager bit two. Other test paths have no rate vote.
        let channel = |signal, target, channel| Wire {
            binding: Binding {
                signal,
                channel,
                port: Port::FIRST,
            },
            target,
            rate: if signal == Signals::ADC1 {
                1_000_000
            } else {
                0
            },
        };
        let map = [
            channel(Signals::AUX, 33, 0),
            channel(Signals::LEFT, 30, 0),
            channel(Signals::COMP_L, 31, 1),
            channel(Signals::CLASS_H, 32, 2),
            channel(Signals::ADC1, 90, 0),
        ];
        let mut requests = [Request::EMPTY; 3];
        let n = links
            .requests(signals, &map, true, &mut requests, &mut self.bindings)
            .unwrap();
        let group = |target, channels| Mapping {
            port: Port::FIRST,
            target,
            channels,
        };
        let table = Table {
            mappings: &[
                group(30, 1),
                group(31, 2),
                group(32, 4),
                group(33, 1),
                group(90, 4),
            ],
            ports: &[PortTiming {
                port: Port::FIRST,
                protocol: Protocol::Pdm,
                timing: Timing::new(16, 2),
            }],
            devices: &[],
        };
        let layout = clock.layout(&requests[..n]).unwrap();
        Routes {
            schedule: layout.schedule(table, &mut self.paths).unwrap(),
            bindings: &self.bindings[..n],
        }
    }
}

fn wiring() -> Wiring {
    Wiring {
        paths: [Path::EMPTY; 3],
        bindings: [Binding::EMPTY; 3],
    }
}
#[test]
fn duplex_across_headset_wake_overcurrent_and_subsystem_restart() {
    let (region, mut digital) = world();
    let mut manager = Manager::<1>::new();
    let adsp = Sim::new(q6audio_model::Model::default(), DMA_BASE);
    let mut port = q6audio_model::Port(&adsp);
    let mut packet = [0; 2048];
    let mut notifications = [None; 16];
    let mut audio =
        q6audio::Controller::new(q6audio::Config::LINUX, &mut packet, &mut notifications).unwrap();
    let mut clocks = q6audio::Clocks::new(&q6audio_model::clock_sources()).unwrap();
    let id = Id::from_raw(0x2be0_1234_5560).unwrap();
    let links = Links {
        rx: Number::new(3).unwrap(),
        tx: Number::new(2).unwrap(),
    };
    let mut tx_bus = Bus::new(BusConfig::default());
    tx_bus.attach(Model::new(ModelConfig::default()).peripheral(links.tx, id));
    let mut rx_bus = Bus::new(BusConfig::default());
    rx_bus.attach(Peripheral::new(links.rx, id, Memory::default()));
    let s = Sim::new(Swr::with_bus(HostConfig::default(), tx_bus), DMA_BASE);
    let sink = Sim::new(
        Swr::with_bus(
            HostConfig {
                startup: ms(0),
                latency: ms(0),
                ..HostConfig::default()
            },
            rx_bus,
        ),
        DMA_BASE,
    );
    let clock = Clock::Mhz9p6;
    let cfg = qcom_swr::Config {
        mode_zero: true,
        ..qcom_swr::Config::new(clock, Cpu::Primary)
    };
    let mut tx = Host::<_, 4>::new(s.mmio(), None, cfg).unwrap();
    let mut rx = Host::<_, 4>::new(sink.mmio(), None, cfg).unwrap();
    let mut analog = Controller::new(Config::new([1500, 1700, 2100])).unwrap();
    let mut retained: Option<(pins::Groups, qcom_swr::Irq, wcd937x::Interrupts)> = None;
    for first in [true, false] {
        let mut client = audio.bind(&mut port);
        adsp.run(client.start(&adsp)).unwrap();
        let mut supply =
            Supply::with_provider(&region, clocks.bind(&mut client), manager.physical());
        let mut slot = manager.port(&mut supply, 0).unwrap();
        let previous = region.with_device(|m, _| m.resets);
        s.run(digital.start(&mut slot, &s)).unwrap();
        let (mut pads, stale) = if let Some((mut groups, irq, alert)) = retained.take() {
            groups.online(&slot);
            (groups, Some((irq, alert)))
        } else {
            (pins::Groups::start(&slot), None)
        };
        pads.tx(&slot, true);
        s.run(digital.capture_link(&mut slot, &s, Some(Bank::Tx)))
            .unwrap();
        pads.rx(&slot, true);
        s.run(digital.receive_link(&mut slot, &s, Some(Family::Integer)))
            .unwrap();
        s.run(tx.start(&s)).unwrap();
        sink.run(rx.start(&sink)).unwrap();
        assert_eq!(s.run(tx.discover(&s, id)).unwrap().number, links.tx);
        assert_eq!(sink.run(rx.discover(&sink, id)).unwrap().number, links.rx);
        s.run(analog.start(&mut tx, &s, links)).unwrap();
        analog.bind_links(&tx, &rx, &s).unwrap();
        let port = Port::FIRST;
        let mut detector = Headset::mechanical(true, false, [25, 75, 125, 225, 375, 500, 625, 775]);
        detector.lineout_ohms = Some(3000);
        s.run(analog.arm_headset(&mut tx, &s, detector)).unwrap();
        s.with_device(|m, _| {
            let device = &mut m.bus.devices.get_mut(&links.tx).unwrap().target;
            device.ramps.extend([0x8d97, 0x8858, 0x8858, 0x8858]);
        });
        // Let the codec monitor its mechanical switch while both SWRM
        // clocks and the idle LPASS votes are off. Preserve the assigned
        // device numbers and the alert until the analog driver handles it.
        let peripheral = tx.find(id).unwrap().unwrap();
        let irq = tx.irq_handle().unwrap();
        let boot = irq.take_irq().unwrap().unwrap();
        if let Some((stale, alert)) = stale {
            assert_eq!(stale.ping, boot.ping);
            assert_eq!(tx.on_irq(stale), Err(qcom_swr::Error::Gone));
            let before = s.with_device(|m, _| m.bus.commands.len());
            assert_eq!(
                s.run(analog.protect(&mut tx, &s, alert)),
                Err(wcd937x::Invalid::Stale.into())
            );
            assert_eq!(
                s.run(analog.service_jack_irq(&mut tx, &s, alert)),
                Err(wcd937x::Invalid::Stale.into())
            );
            assert_eq!(s.with_device(|m, _| m.bus.commands.len()), before);
        }
        tx.on_irq(boot).unwrap().check().unwrap();
        s.run(tx.enable_alerts(&s, links.tx, soundwire::wire::IMPLEMENTATION))
            .unwrap();
        sink.run(rx.suspend(&sink)).unwrap();
        s.run(tx.suspend(&s)).unwrap();
        s.run(digital.receive_link(&mut slot, &s, None)).unwrap();
        s.run(digital.capture_link(&mut slot, &s, None)).unwrap();
        pads.rx(&slot, false);
        pads.tx(&slot, false);
        s.run(digital.suspend(&mut slot, &s)).unwrap();
        assert!(lpass_clock::Clocks::requested(&slot).is_empty());
        assert!(pads.wake_enabled());
        s.with_device(|m, _| {
            let d = m.bus.devices.get_mut(&links.tx).unwrap();
            assert!(d.stopped);
            d.target.plug(true);
            d.signal(soundwire::wire::IMPLEMENTATION);
            m.request_wake();
        });
        s.run(digital.resume(&mut slot, &s)).unwrap();
        pads.tx(&slot, true);
        s.run(digital.capture_link(&mut slot, &s, Some(Bank::Tx)))
            .unwrap();
        let wake = tx.on_irq(irq.take_irq().unwrap().unwrap()).unwrap();
        assert!(wake.wake);
        let pending = s
            .run(tx.wake(&s, &[(peripheral, soundwire::wire::IMPLEMENTATION)]))
            .unwrap();
        assert_eq!(pending.alerts, 1 << links.tx.get());
        let cause = s.run(analog.interrupts(&mut tx, &s)).unwrap();
        assert_eq!(cause.active, Events::SWITCH);
        assert!(cause.pending.is_empty());
        let event = s.run(analog.service_jack_irq(&mut tx, &s, cause)).unwrap();
        assert!(matches!(event, wcd937x::JackEvent::Changed(_)));
        pads.rx(&slot, true);
        s.run(digital.receive_link(&mut slot, &s, Some(Family::Integer)))
            .unwrap();
        sink.run(rx.resume(&sink)).unwrap();
        assert_eq!(
            region.with_device(|m, _| m.resets),
            [previous[0], previous[1] + 1, previous[2] + 1]
        );
        let ohms = analog
            .jack_impedance()
            .unwrap()
            .left
            .map(|z| u16::try_from(z).unwrap());
        assert_eq!(ohms, Some(8));
        let cap = Capture {
            analog: 1,
            digital: 0,
            adc2: Adc2::In3,
            gain: [8; 3],
            power: [Power::L0; 2],
            bias: 1,
        };
        let mut capture = wiring();
        let signals = cap.signals(analog.detected().unwrap().variant).unwrap();
        let recording = capture.routes(clock, links, signals);
        assert_eq!(recording.schedule.clock_hz(), 4_800_000);
        s.run(analog.record(&mut tx, &s, cap, recording)).unwrap();
        let (source, input) = recording.manager(links.tx, Signals::ADC1).unwrap();
        assert_eq!(source, port);
        assert_eq!(input, 2);
        let mut raw = mic(Bank::Tx, 1, Input::SoundWire(input));
        raw.hold = true;
        s.run(digital.record(&mut slot, &s, raw)).unwrap();
        let play = Playback {
            left: Some(Headphone {
                gain: 7,
                compander: true,
            }),
            right: None,
            ear: None,
            aux: false,
            mode: Mode::HLoHiFi,
        };
        let mut playback_link = wiring();
        let output = playback_link.routes(clock, links, play.signals().unwrap());
        assert_eq!(output.schedule.clock_hz(), clock as u32);
        assert_eq!(output.schedule.frame().columns(), 16);
        let mut path = playback(Output::Left(hp()));
        path.gain = 0;
        digital.play(&s, path).unwrap();
        digital.protect(Channel::Left, false, ohms).unwrap();
        s.run(analog.play(&mut tx, &mut rx, &s, play, output))
            .unwrap();
        digital.mute(Channel::Left, false).unwrap();
        s.advance(ms(1));
        assert_eq!(digital.advance(&s).unwrap().release_holds, 1 << input);
        s.run(analog.release_hold(&mut tx, &s, 1)).unwrap();
        let deadline = digital
            .acknowledge_hold(&s, 1 << input)
            .unwrap()
            .deadline
            .unwrap();
        s.advance_to(deadline);
        assert!(digital.advance(&s).unwrap().settled());
        s.with_device(|m, _| assert_eq!(m.bus.devices[&links.tx].channels(port), 1));
        sink.with_device(|m, _| assert_eq!(m.bus.devices[&links.rx].channels(port), 7));
        region.with_device(|m, _| {
            assert!(m.capture(raw.path).enabled && !m.capture(raw.path).mute);
            assert!(!m.playback(Channel::Left, false).mute);
            assert_eq!(m.playback(Channel::Left, false).gain, -6);
            assert_eq!(m.unpowered, 0);
        });
        let mut play = avs::Route::open(
            &adsp,
            &mut client,
            CodecDma::Receive(0),
            digital.receive_dma(0, path.rate, path.width).unwrap(),
            1,
            Purpose::Playback,
        );
        let mut record = avs::Route::open(
            &adsp,
            &mut client,
            CodecDma::Transmit(0),
            digital
                .capture_dma(Bank::Tx, 1 << raw.path.index, 16)
                .unwrap(),
            2,
            Purpose::Live,
        );
        record.transfer(&adsp, &mut client);
        s.with_device(|m, _| {
            m.bus
                .devices
                .get_mut(&links.tx)
                .unwrap()
                .target
                .raise(Events::LEFT_OCP);
        });
        digital.mute(Channel::Left, true).unwrap();
        let irq = s.run(analog.interrupts(&mut tx, &s)).unwrap();
        assert_eq!(
            s.run(analog.protect(&mut tx, &s, irq)),
            Ok(Protection::Rearmed(Events::LEFT_OCP))
        );
        digital.protect(Channel::Left, true, ohms).unwrap();
        digital.mute(Channel::Left, false).unwrap();
        play.transfer(&adsp, &mut client);
        digital.mute(Channel::Left, true).unwrap();
        if first {
            // A capture request has reached the DSP, but the DMA ring has
            // no completion. Silence analog outputs while TX still responds.
            record.interrupt(&adsp, &mut client);
            audio.lost(&adsp);
            s.run(analog.emergency_stop(&mut tx, &s)).unwrap();
            tx.offline(&s);
            rx.offline(&sink);
            digital.offline(&region);
            pads.offline();
            s.with_device(|m, _| {
                m.power_loss();
                let mut pin = wcd937x_model::Reset::new(m.bus.devices.get_mut(&links.tx).unwrap());
                analog
                    .hold_reset_checked(&mut pin, &region, wcd937x_model::Reset::LINE)
                    .unwrap();
                assert_eq!(wcd937x_model::Reset::LINE.read(&pin), Ok(true));
                sink.with_device(|m, _| m.power_loss());
                region.with_device(|m, _| m.reset());
                play.pinned(&adsp, &audio);
                record.pinned(&adsp, &audio);
                assert!(clocks.after_reset(&audio).is_err());
                assert!(!manager.physical().is_empty());
                assert_eq!(analog.jack_impedance(), None);
                assert_eq!(analog.playback(), None);
                assert_eq!(tx.on_irq(boot), Err(qcom_swr::Error::Gone));
                // Now the embedding has reset the DSP and all old DMA is idle.
                adsp.with_device(|m, _| {
                    m.config().hold_data = false;
                    m.reset();
                });
                audio.after_reset(&adsp).unwrap();
                play.reclaim(&adsp, &audio);
                record.reclaim(&adsp, &audio);
                clocks.after_reset(&audio).unwrap();
                manager.reset(&region);
                region
                    .run(analog.reset_checked(&mut pin, &region, wcd937x_model::Reset::LINE))
                    .unwrap();
                assert_eq!(wcd937x_model::Reset::LINE.read(&pin), Ok(false));
            });
            retained = Some((pads, boot, irq));
            continue;
        }
        // Keep capture and codec DMA live while the local route owner
        // switches the muted playback source to a discrete speaker.
        let empty = clock.schedule(0, &[]).unwrap();
        let original = digital.receive_dma(0, path.rate, path.width).unwrap();
        s.run(analog.stop_playback(&mut tx, &mut rx, &s, empty))
            .unwrap();
        digital.stop_playing(&s, Channel::Left).unwrap();
        let aux = Playback {
            left: None,
            right: None,
            ear: None,
            aux: true,
            mode: Mode::Ab,
        };
        let route = playback_link.routes(clock, links, aux.signals().unwrap());
        let input = playback(Output::Aux(bolero::Aux {
            soft_clip: true,
            high_pass: false,
            limiter: true,
        }));
        digital.play(&s, input).unwrap();
        assert_eq!(
            digital.receive_dma(0, input.rate, input.width).unwrap(),
            original
        );
        s.run(analog.play(&mut tx, &mut rx, &s, aux, route))
            .unwrap();
        assert!(analog.enabled().contains(Events::AUX_WATCHDOG));
        s.with_device(|m, _| {
            assert_ne!(
                m.bus.devices[&links.tx]
                    .target
                    .value(wcd937x::regs::AUX_AUXPA)
                    & 0x80,
                0
            );
        });
        assert!(digital.playing(Channel::Aux).unwrap().1);
        pads.speaker(|| {
            digital.mute(Channel::Aux, false).unwrap();
            play.transfer(&adsp, &mut client);
            record.transfer(&adsp, &mut client);
            digital.mute(Channel::Aux, true).unwrap();
        });
        assert!(digital.playing(Channel::Aux).unwrap().1);
        adsp.with_device(|m, _| assert_eq!(m.output.len(), 384));
        play.close(&adsp, &mut client);
        record.close(&adsp, &mut client);
        let mut supply =
            Supply::with_provider(&region, clocks.bind(&mut client), manager.physical());
        let mut slot = manager.port(&mut supply, 0).unwrap();
        s.run(analog.stop_playback(&mut tx, &mut rx, &s, empty))
            .unwrap();
        digital.stop_playing(&s, Channel::Aux).unwrap();
        s.run(digital.stop_recording(&mut slot, &s, raw.path))
            .unwrap();
        s.run(analog.stop_recording(&mut tx, &s, empty)).unwrap();
        s.run(analog.disarm_headset(&mut tx, &s)).unwrap();
        s.run(analog.stop(&mut tx, &s)).unwrap();
        sink.run(rx.stop(&sink)).unwrap();
        s.run(tx.stop(&s)).unwrap();
        s.run(digital.receive_link(&mut slot, &s, None)).unwrap();
        s.run(digital.capture_link(&mut slot, &s, None)).unwrap();
        pads.rx(&slot, false);
        pads.tx(&slot, false);
        pads.stop(&slot);
        s.run(digital.stop(&mut slot, &s)).unwrap();
        assert!(supply.active().is_empty());
        assert!(clocks.enabled().is_empty());
        assert_eq!(audio.owned(), 0);
        audio.stop(&adsp).unwrap();
        adsp.with_device(|m, _| {
            assert!(m.routes.values().all(Vec::is_empty));
            assert!(m.running.is_empty() && m.votes.is_empty());
            assert!(m.streams.is_empty() && m.processors.is_empty() && m.maps.is_empty());
        });
    }
    assert!(retained.is_none());
}
