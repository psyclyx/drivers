//! Sensor, CSI-2, capture and four image processors on a shared DMA bus.
mod common;
#[path = "camera/phy.rs"]
mod phy;
#[path = "camera/process.rs"]
mod process;
use camera_ctrl::{
    Chip, Register, Sensor, Width,
    sensor::{Controls, Gain, Mode, Setup},
};
use camera_ctrl_model::sensor::{ModelConfig as SensorConfig, SensorModel};
use common::{
    BANKS, FINISH, FIRST, Storage, launch_first,
    memory::{PAGE, Paths, plan, tables},
};
use csi2::{DataType, Lanes, Link, PacketId, Phy, Raw, frame::Layout};
use exynos_csis::{Config, Controller, Parallel, Revision};
use exynos_csis_model::{CsisModel, ModelConfig};
use exynos_usi::{Config as HostConfig, Controller as Host, Protocol};
use exynos_usi_model::{ModelConfig as HostOptions, UsiModel};
use google_lwis::{
    Direction, Entry, Snapshot,
    zuma::capture::{Completion, Packing, Raw10, Surface},
};
use hw::time::us;
use i2c::Addr;
use sim::{DMA_BASE, Sim};

#[test]
fn raw12_frame_reaches_cpu() {
    capture(Chip::Imx858, Raw::Bits12, [6], |image| [image]);
}

#[test]
fn binned_raw10_frame_reaches_cpu() {
    // Linux zumapro-ispfe.c, ispfe_combo_up. Exercise all three
    // packet filters, including a full-width embedded byte stream.
    capture(Chip::S5kgnk, Raw::Bits10, [0, 1, 2], |image| {
        [
            image,
            auxiliary(image),
            Layout {
                id: image.id.with_type(DataType::EMBEDDED8),
                word_count: 16,
                rows: 2,
                markers: false,
                ..image
            },
        ]
    });
}

#[test]
fn auxiliary_raw10_has_its_own_frame_boundary() {
    // Linux zumapro-ispfe.c, ispfe_link_up. No assumption about
    // phase-pixel meaning or the IMX858 user-defined DT 0x30 mode.
    capture(Chip::Imx858Linear, Raw::Bits10, [0, 1], |image| {
        [image, auxiliary(image)]
    });
}

fn auxiliary(image: Layout) -> Layout {
    Layout {
        id: PacketId::new(1, Raw::Bits10.dt()).unwrap(),
        rows: image.rows / 4,
        ..image
    }
}

fn capture<const N: usize>(
    chip: Chip,
    depth: Raw,
    outputs: [u8; N],
    streams: impl FnOnce(Layout) -> [Layout; N],
) {
    let address = Addr::new(0x25);
    let protocol = Protocol::I2c {
        hz: 600_000,
        reset_before: true,
    };
    let mut bus = UsiModel::new(HostOptions { protocol });
    bus.i2c
        .attach(address, SensorModel::new(SensorConfig::new(chip)));
    let h = Sim::new(bus, DMA_BASE);
    let mut host = Host::new(h.mmio(), HostConfig::zumapro(protocol, 200_000_000)).unwrap();
    h.run(host.start(&h)).unwrap();
    let (left, top): (u16, u16) = if chip == Chip::S5kgnk { (2, 1) } else { (0, 0) };
    let mode = Mode {
        width: 16 - left * 2,
        height: 4 - top * 2,
        depth,
        link: Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 2_000_000_000).unwrap(),
        clock_hz: 10_000_000,
        line_clocks: 500,
        minimum_frame: 256,
    };
    let image = mode
        .delivered(if depth == Raw::Bits10 { 0 } else { 25 }, 16, 4, true)
        .unwrap();
    let group = mode.outputs(chip, streams(image)).unwrap();
    let link = 3;
    let native =
        (depth == Raw::Bits10).then(|| Raw10::from_packets(link, image, Packing::Packed).unwrap());
    let mut sensor = Sensor::new(address, chip).unwrap();
    let table = [
        Register::new(0x34c, Width::U16).set(mode.width.into()),
        Register::new(0x34e, Width::U16).set(mode.height.into()),
    ];
    let setup = Setup {
        mode,
        table: &table,
        controls: Controls {
            frame: 300,
            exposure: 160,
            gain: Gain::minimum(chip),
        },
        settle: us(12),
        verify: true,
    };
    h.run(sensor.start(&mut host, &h)).unwrap();
    h.run(sensor.configure(&mut host, &h, setup)).unwrap();

    let rx = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let mut config = Config::new(Revision::V80, mode.link)
        .route(&group, outputs)
        .unwrap();
    if let Some(embedded) = &mut config.streams[2] {
        embedded.parallel = Parallel::Bits64;
    }
    let mut sink = Controller::new(rx.mmio(), config).unwrap();

    // Power and prepare the primary and any paired analog slices
    // before mode selection. Keep both receivers off until prepared.
    let mut pads = native.map(|_| phy::Ports::prepare(mode, chip == Chip::S5kgnk));
    let s = process::world();
    let mut storage = Storage::new();
    let (tables, block) = tables();
    let mut paths = Paths::new(&tables, &block);
    let data = [s.alloc(PAGE as usize, PAGE)];
    let direction = Direction::FromDevice;
    let mapping = plan(&data, [direction]);
    let [data] = data;
    let lease = paths.install(&s, &mapping);
    let buf = paths.enrol(&lease, data, direction, 0);
    let mut c = process::attach(&s, &mut storage, buf, native.is_some(), image.word_count);
    if let Some(p) = &mut pads {
        p.start(&rx, &mut sink);
    } else {
        rx.run(sink.start(&rx)).unwrap();
    }
    if native.is_some() {
        for (index, expected) in outputs.into_iter().zip([0x30ac, 0x130ac, 0xb048]) {
            assert_eq!(sink.active(&rx, index).unwrap().format, expected);
        }
    }
    let plane = Surface::packed(64, 32, mode.depth, 16, 4).unwrap();
    assert_eq!(plane, Surface::packets(64, 32, image).unwrap());
    assert_eq!(c.channel(FIRST).unwrap().surface(), plane);
    let history = process::history(&s);
    let mark = s.records().len();
    if let Some(format) = native {
        c.submit_raw10(&s, [format], &mut [Entry::Ignore; Raw10::ENTRIES])
            .unwrap();
    } else {
        c.submit(&s, &mut launch_first()).unwrap();
    }
    h.run(sensor.stream_on(&mut host, &h)).unwrap();
    let source = h.with_device(|m, _| {
        m.i2c
            .target_mut::<SensorModel>(address)
            .unwrap()
            .frame()
            .unwrap()
    });
    assert_eq!(source.coarse, 160);
    let mut wire = vec![0; group.encoded_bytes()];
    let mut payloads = group
        .streams()
        .map(|l| vec![0x80 | l.id.dt().bits(); l.payload_bytes()]);
    source.window(image, left, top, &mut payloads[0]).unwrap();
    group
        .write(39, payloads.each_ref().map(Vec::as_slice), &mut wire)
        .unwrap();
    for ((layout, output), payload) in group.streams().iter().zip(outputs).zip(&payloads) {
        let accepted = rx
            .with_device(|m, _| m.receive(layout.lanes, layout.id, &wire))
            .unwrap()
            .unwrap();
        assert_eq!(accepted.output, output);
        assert_eq!(accepted.image.report().number, 39);
        assert_eq!(accepted.image.report().stats.damaged, 0);
        assert!(
            accepted
                .image
                .rows()
                .eq(payload.chunks_exact(usize::from(layout.word_count)))
        );
        if *layout == image {
            s.with_device(|dev, _| {
                if native.is_some() {
                    dev.capture.image(link, accepted.image.rows());
                } else {
                    dev.capture.queue(FIRST, accepted.image.rows());
                }
            });
        }
    }
    let mask = sink.plan().active;
    let events = rx.run(sink.wait_frames(&rx, mask)).unwrap();
    assert_eq!((events.start, events.end), (mask, mask));
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let Completion::Frame(_) = s.run(c.finish(&s, &mut scratch, FINISH)).unwrap() else {
        panic!()
    };
    h.run(sensor.stop(&mut host, &h)).unwrap();
    rx.run(sink.stop(&rx)).unwrap();
    c.stop(&s).unwrap();
    if let Some(p) = pads {
        p.stop();
    }
    let [capture] = paths.release(&s, lease, c.into_buffers(), |p, d| p.capture.unmap(d));
    let result = process::process(&s, &mut paths, mark, capture, history);
    paths.stop();
    let count = usize::from(image.word_count);
    for row in 0..4 {
        let mut raw = [0; 32];
        result.read(&s, 64 + row * 32, &mut raw).unwrap();
        let (payload, padding) = raw.split_at(count);
        assert!(padding.iter().all(|&b| b == 0));
        let mut actual = [0; 16];
        mode.depth.unpack_wire(payload, &mut actual).unwrap();
        let mut expected = [0; 16];
        if (top..top + mode.height).contains(&(row as u16)) {
            let start = usize::from(left);
            let active = &mut expected[start..start + usize::from(mode.width)];
            source
                .row(
                    mode.depth,
                    row as u16 - top,
                    active,
                    &mut [0; 32][..usize::from(mode.word_count().unwrap())],
                )
                .unwrap();
        }
        assert_eq!(actual, expected);
    }
    host.stop(&h);
}
