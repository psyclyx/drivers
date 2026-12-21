//! Watchdog with a command still outstanding and an unpublished mapped window.
use super::{Echo, IPC, common, map, sweep};
use aoc_audio::{
    Data, Direction, Error, Mapped, Pending, Playback, Service, Wait,
    mapped::{AAUDIO_PLAYBACK, Window},
};
use aoc_audio_model::{Fault, Model as Firmware, ModelConfig};
use google_aoc::{
    Config, Controller, Image, Kind, Timeouts,
    heap::{PAGE, Sizes},
    mapped::Storage,
};
use google_aoc_model::{Layout, Manager, Model, duplex, image, mailbox};
use hw::{Bound, time::ms};
use ipc::{Cyclic, Packet, Stream, cyclic::Flow};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal) -> (Sim<Model>, Result<(), hw::Kind>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let irq = mailbox();
    let table = Layout::new(&[
        duplex(Service::Output.name(), Kind::Queue, 128, 2),
        duplex(AAUDIO_PLAYBACK, Kind::Ring, 40, 1),
        duplex("copy", Kind::Ring, 40, 1),
    ]);
    let result = s
        .run_within(ms(500), async {
            let limit = Bound::new(ms(5), ms(1));
            let config = Config {
                timeouts: Timeouts {
                    power: limit,
                    manager: limit,
                    boot: limit,
                },
            };
            let mut aoc =
                Controller::new(Faulty::new(s.mmio(), plan), s.alloc(4 * 4096, 4096), config)
                    .map_err(map)?;
            let heaps = aoc
                .reserve_heaps(
                    0x6000_0000,
                    Sizes {
                        sensor: PAGE,
                        playback: PAGE,
                        capture: PAGE,
                    },
                )
                .map_err(map)?;
            let bytes = image(IPC as u32);
            let image = Image::parse(&bytes).map_err(map)?;
            let mb =
                gs_mailbox::Mailbox::new(Faulty::new(irq.mmio(), plan), gs_mailbox::Config::AOC)
                    .map_err(map)?;
            let mut link = common::link(Service::Output);
            let mut workspace = [0; 128];
            let mut stale: Option<(Playback, Mapped, Window)> = None;
            let mut copy = Data::new(Direction::Capture, common::BUFFER, 4, 40).map_err(map)?;
            for boot in 1..=2 {
                let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
                let mut fw = Firmware::new(ModelConfig::new(Service::Output));
                aoc.stage(&s, &image).await.map_err(map)?;
                aoc.start(&s, &mut manager, &heaps.parameters())
                    .await
                    .map_err(map)?;
                let mut playback = Playback::new(common::PCM).map_err(map)?;
                {
                    let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                    let mut echo = Echo {
                        s: &s,
                        port,
                        service: &table.services[0],
                        audio: &mut fw,
                    };
                    assert_eq!(echo.generation(), Some(boot));
                    if boot == 2 {
                        assert!(matches!(link.pending(), Some(Pending::Waiting(_))));
                        assert!(matches!(
                            link.bind(&mut echo, &mut workspace),
                            Err(Error::Gone)
                        ));
                        assert!(link.disconnected());
                        link.after_reset(echo.generation()).map_err(map)?;
                    }
                    let mut c = link.bind(&mut echo, &mut workspace).map_err(map)?;
                    playback.prepare(&mut c, &s).await.map_err(map)?;
                    playback.bind(&mut c, &s, 2, true).await.map_err(map)?;
                }
                {
                    let mut input = aoc.open(2, &mb, 2, &s).map_err(map)?;
                    assert_eq!(Stream::generation(&input), Some(boot));
                    if boot == 1 {
                        copy.reset(&mut input).map_err(map)?;
                    } else {
                        assert_eq!(copy.progress(&mut input), Err(Error::Gone));
                    }
                }
                let (mut track, window) = {
                    let mut ring = aoc
                        .mapped(&s, 1, Flow::Output, Storage::Heap)
                        .map_err(map)?;
                    let track = playback.mapped(&ring).map_err(map)?;
                    let window = track.observe(&ring).map_err(map)?;
                    if let Some((_, old, observed)) = &mut stale {
                        assert_eq!(
                            window.snapshot(),
                            ipc::cyclic::Snapshot {
                                generation: boot,
                                ..observed.snapshot()
                            }
                        );
                        assert!(old.observe(&ring).is_err());
                        assert!(old.complete(&mut ring, *observed).is_err());
                        assert_eq!(ring.snapshot().map_err(map)?, window.snapshot());
                    }
                    ring.write_output(window.snapshot(), 0, &[0x5a; 40])
                        .map_err(map)?;
                    (track, window)
                };
                if boot == 2 {
                    let mut ring = aoc
                        .mapped(&s, 1, Flow::Output, Storage::Heap)
                        .map_err(map)?;
                    track.complete(&mut ring, window).map_err(map)?;
                    assert_eq!(ring.snapshot().map_err(map)?.pending(), 40);
                }
                {
                    let port = aoc.open(0, &mb, 1, &s).map_err(map)?;
                    let mut echo = Echo {
                        s: &s,
                        port,
                        service: &table.services[0],
                        audio: &mut fw,
                    };
                    if boot == 1 {
                        echo.audio
                            .inject_on(aoc_audio::command::output::DSP_MODE_GET, Fault::Missing);
                    }
                    let mut c = link.bind(&mut echo, &mut workspace).map_err(map)?;
                    playback.start(&mut c, &s).await.map_err(map)?;
                    if let Some((old, _, _)) = &mut stale {
                        assert_eq!(old.close(&mut c, &s).await, Err(Error::Gone));
                        playback.close(&mut c, &s).await.map_err(map)?;
                        assert_eq!(fw.sources, 0);
                        assert_eq!(fw.sinks[2], 0);
                    } else {
                        match c.dsp_mode(&s).await {
                            Err(Error::Timeout {
                                waiting_for: Wait::Reply,
                                ..
                            }) => {}
                            Err(e) => return Err(map(e)),
                            Ok(_) => panic!(),
                        }
                        assert_eq!(fw.sources, 4);
                        assert_eq!(fw.sinks[2], 4);
                        stale = Some((playback, track, window));
                        aoc.watchdog(&s);
                    }
                }
                aoc.stop(&s, &mut manager).await.map_err(map)?;
            }
            Ok(())
        })
        .expect("hung");
    if result.is_ok() {
        let trace = irq.records();
        assert_eq!(audit::fences(&trace, gs_mailbox::regs::MBOX).count(), 0);
        assert_eq!(audit::sync(&trace, gs_mailbox::regs::MBOX).count(), 0);
    }
    (s, result)
}
#[test]
fn stale_replies_bindings_and_mapped_windows_cannot_cross_watchdog() {
    sweep(42, run);
}
