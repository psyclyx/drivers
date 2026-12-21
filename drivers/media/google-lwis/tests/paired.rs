//! IMX858 on HSI2C to CSIS filters, then CSIS_CORE image and
//! auxiliary DMA. Modes, routing and pointer registers are synthetic.
mod common;
#[path = "paired/memory.rs"]
mod memory;
#[path = "paired/performance.rs"]
mod performance;
use camera_ctrl::{
    Chip, Register, Sensor, Width,
    sensor::{
        Controls, Exposure, Gain, Imx858Output, Integration, Mode, Setup,
        seamless::{Request, Role},
    },
};
use camera_ctrl_model::sensor::{ModelConfig as SensorConfig, SensorModel};
use common::{BANKS, FINISH, FIRST, Storage};
use csi2::{Lanes, Link, Phy, Raw};
use exynos_csis::{Config, Controller, Revision};
use exynos_csis_model::{CsisModel, ModelConfig};
use exynos_usi::{Config as HostConfig, Controller as Host, Protocol};
use exynos_usi_model::{ModelConfig as HostOptions, UsiModel};
use google_lwis::{
    Direction, Entry, Response, Snapshot,
    zuma::capture::{Completion, Port, Surface},
};
use google_lwis_model::capture::{Core, format, launch};
use hw::time::us;
use i2c::Addr;
use sim::{DMA_BASE, Sim, SimMmio};

const CHIP: Chip = Chip::Imx858;
const TARGET: Addr = Addr::new(0x27);

fn exposure(staggered: bool, count: u16) -> Exposure {
    let gain = Gain::minimum(CHIP);
    if staggered {
        Exposure::Staggered {
            readout: 24,
            long: Integration {
                lines: 40 + 8 * count,
                gain,
            },
            short: Integration {
                lines: 8 + 8 * count,
                gain,
            },
        }
    } else {
        Controls {
            frame: 256,
            exposure: 64 + count,
            gain,
        }
        .into()
    }
}

type Receiver = Controller<SimMmio<CsisModel>>;

// The future secondary VC is already armed. While it is silent,
// confirm SOF on the primary only and leave both WDMA ports idle.
fn single(
    h: &Sim<UsiModel>,
    rx: &Sim<CsisModel>,
    link: &mut Receiver,
    layout: csi2::frame::Layout,
    number: u16,
) -> u64 {
    let source = h.with_device(|m, _| {
        m.i2c
            .target_mut::<SensorModel>(TARGET)
            .unwrap()
            .frame()
            .unwrap()
    });
    assert!(source.secondary.is_none());
    let mut packet = vec![0; layout.encoded_bytes().unwrap()];
    source.transmit(layout, number, &mut packet).unwrap();
    let accepted = rx
        .with_device(|m, _| m.receive(layout.lanes, layout.id, &packet))
        .unwrap()
        .unwrap();
    assert_eq!(accepted.output, 6);
    let events = rx.run(link.wait_frames(rx, 1 << 6)).unwrap();
    assert_eq!((events.start, events.end), (64, 64));
    assert_eq!(link.frame_count(rx, 3), Ok(0));
    let report = accepted.image.report();
    assert_eq!(report.number, number);
    u64::from(report.number)
}

fn paired(extra: Imx858Output, aux: Port, live: bool) {
    performance::powered(|power| capture_and_replay(power, extra, aux, live));
}

fn capture_and_replay(
    power: &mut performance::Active<'_, '_>,
    extra: Imx858Output,
    aux: Port,
    live: bool,
) {
    let mode = Mode {
        width: 16,
        height: 8,
        depth: Raw::Bits10,
        link: Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 800_000_000).unwrap(),
        clock_hz: 24_000_000,
        line_clocks: 360,
        minimum_frame: 256,
    };
    let protocol = Protocol::I2c {
        hz: 920_000,
        reset_before: true,
    };
    let mut device = UsiModel::new(HostOptions { protocol });
    device
        .i2c
        .attach(TARGET, SensorModel::new(SensorConfig::new(CHIP)));
    let h = Sim::new(device, DMA_BASE);
    let mut adapter = Host::new(h.mmio(), HostConfig::zumapro(protocol, 200_000_000)).unwrap();
    h.run(adapter.start(&h)).unwrap();
    let staggered = matches!(extra, Imx858Output::Short { .. });
    let initial = staggered && !live;
    let word = |a| Register::new(a, Width::U16);
    let oscillator = power.input_hz();
    let table = [
        word(0x0136).set((oscillator / 1_000_000) << 8),
        word(0x034c).set(u32::from(mode.width)),
        word(0x034e).set(u32::from(mode.height)),
        word(0x0342).set(mode.line_clocks),
        word(0x0112).set(0x0a0a),
        Register::new(0x3190, Width::U8).set(u32::from(initial)),
    ];
    let mut sensor = Sensor::new(TARGET, CHIP).unwrap();
    h.run(sensor.start(&mut adapter, &h)).unwrap();
    h.run(sensor.configure(
        &mut adapter,
        &h,
        Setup {
            mode,
            table: &table,
            settle: us(16),
            verify: true,
            controls: exposure(initial, 0),
        },
    ))
    .unwrap();
    let plan = if live {
        assert!(sensor.imx858_outputs(22, extra, true).is_err());
        mode.imx858_outputs(22, extra, true).unwrap()
    } else {
        sensor.imx858_outputs(22, extra, true).unwrap()
    };
    let layouts = *plan.streams();
    let outputs = [6, 3];
    let rx = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let cfg = Config::new(Revision::V80, mode.link)
        .route(&plan, outputs)
        .unwrap();
    let mut link = Controller::new(rx.mmio(), cfg).unwrap();
    rx.run(link.prepare(&rx)).unwrap();

    let (s, tables, block, data) = memory::world();
    let mut paths = memory::Paths::new(&tables, &block);
    let write = common::memory::plan(&data, [Direction::FromDevice; 2]);
    let lease = paths.install(&s, &write);
    paths.wrong_read(write[1]);
    let ports = [FIRST, aux];
    let mut storage = Storage::new();
    let surfaces = layouts.map(|l| Surface::packets(4080, 32, l).unwrap());
    assert!(Surface::packets(64, 19, layouts[0]).is_err());
    let channels = paths.channels(&s, &lease, data, ports, surfaces);
    let mut capture = storage.attach_channels(s.mmio(), ports, channels).unwrap();
    let mut expected = [Vec::new(), Vec::new()];
    capture.start(&s).unwrap();
    for (port, layout) in ports.into_iter().zip(layouts) {
        let ops = format(
            port,
            u32::from(layout.word_count),
            32,
            u32::from(layout.rows),
        );
        s.run(capture.configure(&s, &ops, &mut Response::empty()))
            .unwrap();
    }
    let mut command = [Entry::Ignore; 5];
    command[capture.prefix()] = launch(FIRST.bit() | aux.bit());
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let mut wire = vec![0; plan.encoded_bytes()];
    link.enable(&rx).unwrap();
    if !live {
        capture.submit(&s, &mut command).unwrap();
    }
    h.run(sensor.stream_on(&mut adapter, &h)).unwrap();
    let prefix = if live { 2u16 } else { 0 };
    let mut deliver = |link: &mut Receiver, count: u16, on_frame: &mut dyn FnMut(u64)| {
        if live || count != 0 {
            capture.submit(&s, &mut command).unwrap();
        }
        let source = h.with_device(|m, _| {
            let imager = m.i2c.target_mut::<SensorModel>(TARGET).unwrap();
            assert_eq!(imager.violation(), None);
            imager.frame().unwrap()
        });
        assert_eq!(source.secondary.is_some(), staggered);
        source.transmit_pair(&plan, 32 + count, &mut wire).unwrap();
        for i in 0..2 {
            let l = layouts[i];
            let accepted = rx
                .with_device(|m, _| m.receive(l.lanes, l.id, &wire))
                .unwrap()
                .unwrap();
            assert_eq!(accepted.output, outputs[i]);
            let report = accepted.image.report();
            assert_eq!(report.number, 32 + count);
            assert_eq!(report.stats.damaged, 0);
            let width = report
                .width()
                .or_else(|| report.user_width(mode.depth))
                .unwrap();
            assert_eq!(mode.depth.word_count(width), Some(l.word_count));
            s.with_device(|core, _| core.queue(ports[i], accepted.image.rows()));
        }
        let events = rx.run(link.wait_frames(&rx, (1 << 6) | (1 << 3))).unwrap();
        assert_eq!((events.start, events.end), (72, 72));
        on_frame(u64::from(32 + count));
        let Completion::Frame(frame) = s.run(capture.finish(&s, &mut scratch, FINISH)).unwrap()
        else {
            panic!()
        };
        for i in 0..2 {
            let bytes = usize::from(layouts[i].word_count);
            let pixels = mode.depth.pixels(layouts[i].word_count).unwrap() as usize;
            expected[i].clear();
            for row in 0..layouts[i].rows {
                let mut data = [0; 32];
                capture
                    .read(&s, frame, ports[i], usize::from(row) * 32, &mut data)
                    .unwrap();
                expected[i].extend_from_slice(&data[..bytes]);
                let mut samples = vec![0; pixels];
                mode.depth
                    .unpack_wire(&data[..bytes], &mut samples)
                    .unwrap();
                for (x, actual) in samples.into_iter().enumerate() {
                    assert_eq!(actual, 128 * i as u16 + count + prefix + 3 * row + x as u16);
                }
                assert!(data[bytes..].iter().all(|&b| b == 0));
            }
            let prior = if i == 0 { prefix } else { 0 };
            assert_eq!(
                link.frame_count(&rx, outputs[i]),
                Ok(1 + u32::from(count + prior))
            );
        }
    };
    if live {
        let delta = [
            word(0x0342).set(mode.line_clocks),
            word(0x0340).set(u32::from(mode.minimum_frame / 2)),
            Register::new(0x3190, Width::U8).set(1),
        ];
        let mut change = sensor
            .seamless(Request {
                mode,
                delta: &delta,
                exposure: exposure(true, 0),
                extra: us(300),
                role: Role::Independent,
            })
            .unwrap();
        let sof = single(&h, &rx, &mut link, layouts[0], 30);
        h.run(change.extend(&mut adapter, &h, sof)).unwrap();
        let sof = single(&h, &rx, &mut link, layouts[0], 31);
        h.run(change.switch(&mut adapter, &h, sof)).unwrap();
        deliver(&mut link, 0, &mut |sof| {
            h.run(change.complete(&mut adapter, &h, sof)).unwrap();
        });
    } else {
        deliver(&mut link, 0, &mut |_| {});
    }
    assert_eq!(
        *sensor.imx858_outputs(22, extra, true).unwrap().streams(),
        layouts
    );
    h.run(sensor.verify_imx858(&mut adapter, &h)).unwrap();
    h.run(sensor.update(&mut adapter, &h, 33, exposure(staggered, 1)))
        .unwrap();
    deliver(&mut link, 1, &mut |_| {});
    h.run(sensor.verify_imx858(&mut adapter, &h)).unwrap();
    h.run(sensor.stop(&mut adapter, &h)).unwrap();
    rx.run(link.stop(&rx)).unwrap();
    capture.stop(&s).unwrap();
    adapter.stop(&h);
    power.replay();

    // Retire both WDMA grants. Reuse the same allocations, including
    // the row straddling a page boundary, as independent RDMA inputs.
    let data = paths.release(&s, lease, capture.into_buffers(), Core::unmap);
    let read = common::memory::plan(&data, [Direction::ToDevice; 2]);
    let lease = paths.install(&s, &read);
    paths.wrong_write(read[0]);
    let ports = [Port::reader(0).unwrap(), Port::reader(1).unwrap()];
    let channels = paths.channels(&s, &lease, data, ports, surfaces);
    let mut replay = storage.attach_channels(s.mmio(), ports, channels).unwrap();
    replay.start(&s).unwrap();
    for (port, layout) in ports.into_iter().zip(layouts) {
        let ops = format(
            port,
            u32::from(layout.word_count),
            32,
            u32::from(layout.rows),
        );
        s.run(replay.configure(&s, &ops, &mut Response::empty()))
            .unwrap();
    }
    command[replay.prefix()] = launch(ports[0].bit() | ports[1].bit());
    replay.submit(&s, &mut command).unwrap();
    assert!(matches!(
        s.run(replay.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Frame(_))
    ));
    for (port, bytes) in ports.into_iter().zip(expected) {
        s.with_device(|core, _| assert_eq!(core.payload(port), bytes));
    }
    replay.stop(&s).unwrap();
    let returned = paths.release(&s, lease, replay.into_buffers(), Core::unmap);
    paths.stop();
    drop(returned);
}

#[test]
fn staggered_frames_keep_distinct_channels() {
    paired(
        Imx858Output::Short { vc: 18 },
        Port::virtual_channel(4).unwrap(),
        false,
    );
}

#[test]
fn two_quiet_frames_then_live_fdol_without_receiver_restart() {
    paired(
        Imx858Output::Short { vc: 18 },
        Port::virtual_channel(4).unwrap(),
        true,
    );
}

#[test]
fn phase_pixels_share_frame_boundaries_and_use_their_own_stride() {
    for pattern in [Imx858Output::PhaseRows, Imx858Output::PhaseGrid] {
        paired(pattern, Port::phase(3).unwrap(), false);
    }
}
