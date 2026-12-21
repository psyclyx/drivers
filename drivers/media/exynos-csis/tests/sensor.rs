//! Expose a C-PHY image to the active receiver shadow filters.
use camera_ctrl::{
    Chip, Register, Sensor, Width,
    sensor::{Controls, Gain, Mode, Setup},
};
use camera_ctrl_model::sensor::{ModelConfig as SensorConfig, SensorModel};
use csi2::{
    DataType, Lanes, Link, PacketId, Phy, Raw,
    frame::{self, Layout},
    wire,
};
use exynos_csiphy::{Channel, Config as PhyConfig, Controller as PhyOwner, Profile, Settle};
use exynos_csiphy_model::{BIAS, ModelConfig as PhyParameters, PhyModel, SYSREG};
use exynos_csis::{Config, Controller, Receiver, Revision, State, Stream};
use exynos_csis_model::{CsisModel, ModelConfig};
use exynos_usi::{Config as HostConfig, Controller as Host, Protocol};
use exynos_usi_model::{ModelConfig as HostOptions, UsiModel};
use hw::{Window, time::us};
use i2c::Addr;
use sim::{DMA_BASE, Sim};

fn timing() -> Mode {
    Mode {
        width: 32,
        height: 16,
        depth: Raw::Bits12,
        link: Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 2_000_000_000).unwrap(),
        clock_hz: 10_000_000,
        line_clocks: 500,
        minimum_frame: 256,
    }
}
fn receiver(mode: Mode) -> Config {
    let layout = mode.layout(27, false).unwrap();
    let mut image = Stream::new(layout.id, mode.width, mode.height);
    image.line = Some(10);
    Config::new(Revision::V80, mode.link)
        .output(7, image)
        .unwrap()
        .output(
            1,
            Stream::new(PacketId::new(27, DataType::EMBEDDED8).unwrap(), 24, 1),
        )
        .unwrap()
}

#[test]
fn i2c_controls_feed_dc_phy_and_extended_channel_filter() {
    controls(Chip::Imx858, Raw::Bits12);
}

#[test]
fn s5kgnk_exposure_reaches_a_binned_raw10_frame() {
    controls(Chip::S5kgnk, Raw::Bits10);
}

fn controls(chip: Chip, depth: Raw) {
    let address = Addr::new(0x37);
    let protocol = Protocol::I2c {
        hz: 920_000,
        reset_before: true,
    };
    let mut host = UsiModel::new(HostOptions { protocol });
    host.i2c
        .attach(address, SensorModel::new(SensorConfig::new(chip)));
    let s = Sim::new(host, DMA_BASE);
    let mut host = Host::new(s.mmio(), HostConfig::zumapro(protocol, 200_000_000)).unwrap();
    s.run(host.start(&s)).unwrap();

    let mode = Mode { depth, ..timing() };
    let layout = mode.layout(27, false).unwrap();
    let mut sensor = Sensor::new(address, chip).unwrap();
    let steps = [
        Register::new(0x34c, Width::U16).set(mode.width.into()),
        Register::new(0x34e, Width::U16).set(mode.height.into()),
    ];
    let controls = Controls {
        frame: 300,
        exposure: 120,
        gain: Gain::minimum(chip),
    };
    let setup = Setup {
        table: &steps,
        mode,
        controls,
        settle: us(10),
        verify: true,
    };
    s.run(sensor.start(&mut host, &s)).unwrap();
    s.run(sensor.configure(&mut host, &s, setup)).unwrap();

    let pad = Sim::new(PhyModel::new(PhyParameters::default()), DMA_BASE);
    let ch = Channel::contiguous(Profile::Dc80, pad.mmio(), Some(3));
    let mut phy = PhyOwner::new(
        [ch],
        Window::new(pad.mmio(), BIAS),
        Window::new(pad.mmio(), SYSREG),
        |_| Ok(()),
        PhyConfig::default(),
    )
    .unwrap();
    pad.run(phy.start(&pad, 0, mode.link, Settle::Lpe4))
        .unwrap();
    let rx = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let mut sink = Controller::new(rx.mmio(), receiver(mode)).unwrap();
    rx.run(sink.start(&rx)).unwrap();
    s.run(sensor.stream_on(&mut host, &s)).unwrap();

    let mut trace = vec![0; layout.encoded_bytes().unwrap()];
    let capture = |data: &[u8]| {
        let output = rx
            .with_device(|m, _| m.receive(layout.lanes, layout.id, data))
            .unwrap()
            .unwrap();
        assert_eq!(output.output, 7);
        let mut row = [0; 32];
        mode.depth
            .unpack_wire(output.image.rows().nth(3).unwrap(), &mut row)
            .unwrap();
        (row, output.image.report().stats)
    };
    for i in 0..=1 {
        let source = s.with_device(|m, _| {
            m.i2c
                .target_mut::<SensorModel>(address)
                .unwrap()
                .frame()
                .unwrap()
        });
        assert_eq!(source.coarse, 120 + i * 40);
        assert!(pad.with_device(|p, cx| p.ready(cx.now(), 0, Profile::Dc80, mode.link, Some(3))));
        source.transmit(layout, 45 + i, &mut trace).unwrap();
        // One damaged FS copy on the first trio.
        trace[1] ^= 8;
        let (samples, stats) = capture(&trace);
        assert_eq!(samples, core::array::from_fn(|x| x as u16 + 9 + i));
        assert_eq!((stats.discarded, stats.damaged), (1, 0));
        let event = rx.run(sink.wait_frame(&rx, 7)).unwrap();
        assert_eq!((event.start, event.line, event.end), (128, 128, 128));
        assert_eq!(sink.frame_count(&rx, 7), Ok(1 + u32::from(i)));
        assert_eq!(sink.frame_count(&rx, 1), Ok(0));
        if i == 0 {
            s.run(sensor.update(
                &mut host,
                &s,
                46,
                Controls {
                    exposure: 160,
                    ..controls
                },
            ))
            .unwrap();
        }
    }
    // A valid frame boundary with a bad row still reports its geometry.
    trace[layout.lanes.header_bytes() * 2] ^= 1;
    assert_eq!(capture(&trace).1.damaged, 1);
    assert!(sink.poll(&rx).is_err());
    assert_eq!(sink.state(), State::Failed);
    assert!(
        sink.last_fault()
            .unwrap()
            .receiver
            .intersects(Receiver::CRC)
    );
    s.run(sensor.stop(&mut host, &s)).unwrap();
    rx.run(sink.recover(&rx)).unwrap();
    rx.run(sink.stop(&rx)).unwrap();
    phy.stop(&pad, 0).unwrap();
    host.stop(&s);
}

#[test]
fn bad_header_and_shape_reach_receiver_and_line_banks() {
    let config = receiver(timing());
    let layout = timing().layout(27, true).unwrap();
    let rx = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let mut sink = Controller::new(rx.mmio(), config).unwrap();
    rx.run(sink.start(&rx)).unwrap();
    let mut wire = vec![0; layout.encoded_bytes().unwrap()];
    let receive = |lanes, data: &[u8]| {
        rx.with_device(|m, _| m.receive(lanes, layout.id, data))
            .map(|a| a.map(|v| v.output))
    };
    assert_eq!(
        receive(Lanes::new(Phy::Dphy, &[0, 1, 2]).unwrap(), &wire),
        Ok(None)
    );
    assert_eq!(
        receive(layout.lanes, &wire),
        Err(frame::Error::Wire(wire::Error::HeaderCrc))
    );
    assert!(sink.poll(&rx).is_err());
    assert_eq!(sink.last_fault().unwrap().receiver, Receiver::CRC_PH);
    rx.run(sink.recover(&rx)).unwrap();
    let short = Layout {
        rows: 8,
        word_count: 24,
        ..layout
    };
    let n = short.write(10, &[15; 8 * 24], &mut wire).unwrap();
    assert_eq!(receive(layout.lanes, &wire[..n]), Ok(Some(7)));
    assert!(sink.poll(&rx).is_err());
    let fault = sink.last_fault().unwrap();
    assert_eq!((fault.width, fault.height), (128, 128));
    rx.run(sink.stop(&rx)).unwrap();
}

#[test]
fn packet_routes_reject_duplicate_destinations_and_filter_aliases() {
    use camera_ctrl::sensor::Imx858Output;
    use exynos_csis::{Interleave, Invalid};
    let mode = Mode {
        depth: Raw::Bits10,
        ..timing()
    };
    let phase = mode
        .imx858_outputs(17, Imx858Output::PhaseGrid, true)
        .unwrap();
    let second = mode
        .imx858_outputs(17, Imx858Output::Short { vc: 9 }, false)
        .unwrap();
    let mut cfg = Config::new(Revision::V80, mode.link);
    assert_eq!(
        cfg.route(&phase, [5, 5]).unwrap_err(),
        Invalid::Ambiguous(5).into()
    );
    assert_eq!(
        cfg.route(&phase, [1, 10]).unwrap_err(),
        Invalid::Channel(10).into()
    );
    let used = cfg.route(&phase, [3, 6]).unwrap();
    assert_eq!(used.streams[3].unwrap().width, 32);
    // Opaque sensor data uses byte width, not its interpreted RAW10 width.
    assert_eq!(used.streams[6].unwrap().width, 20);
    assert_eq!(used.streams[6].unwrap().height, 8);
    assert_eq!(
        used.route(&second, [6, 4]).unwrap_err(),
        Invalid::Ambiguous(6).into()
    );
    cfg.interleave = Interleave::VirtualChannel;
    assert_eq!(
        cfg.route(&phase, [1, 2]).unwrap_err(),
        Invalid::Ambiguous(2).into()
    );
    cfg.interleave = Interleave::DataType;
    assert_eq!(
        cfg.route(&second, [2, 3]).unwrap_err(),
        Invalid::Ambiguous(3).into()
    );
    cfg.link = Link::new(Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 1_000_000_000).unwrap();
    assert_eq!(
        cfg.route(&phase, [2, 3]).unwrap_err(),
        Invalid::Lanes.into()
    );
    let mut bad = phase.streams()[0];
    bad.word_count = 6;
    assert_eq!(Stream::packets(bad), Err(Invalid::Geometry.into()));
}

#[test]
fn missing_secondary_times_out_and_a_new_group_recovers() {
    use camera_ctrl::sensor::Imx858Output;
    use exynos_csis::{Error, Invalid, Wait};
    let mode = Mode {
        depth: Raw::Bits10,
        ..timing()
    };
    let both = mode
        .imx858_outputs(17, Imx858Output::Short { vc: 9 }, false)
        .unwrap();
    let mut cfg = Config::new(Revision::V80, mode.link)
        .route(&both, [7, 8])
        .unwrap();
    cfg.timeouts.frame = hw::Bound::new(us(25), us(5));
    let sim = Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE);
    let mut rx = Controller::new(sim.mmio(), cfg).unwrap();
    sim.run(rx.start(&sim)).unwrap();
    let mask = rx.plan().active;
    for invalid in [0, 1, mask | 1] {
        assert_eq!(
            sim.run(rx.wait_frames(&sim, invalid)),
            Err(Invalid::Routes.into())
        );
    }
    let send = |index: usize| {
        let layout = both.streams()[index];
        let mut bytes = vec![0; layout.encoded_bytes().unwrap()];
        layout
            .write(41, &vec![0; layout.payload_bytes()], &mut bytes)
            .unwrap();
        sim.with_device(|m, _| m.receive(layout.lanes, layout.id, &bytes))
            .unwrap()
            .unwrap()
            .output
    };
    assert_eq!(send(0), 7);
    assert!(
        matches!(sim.run(rx.wait_frames(&sim,mask)),Err(Error::Timeout{ waiting_for:Wait::Outputs(v),..}) if v==mask)
    );
    assert_eq!(rx.state(), State::Running);
    assert_eq!(send(1), 8);
    assert_eq!(send(0), 7);
    let events = sim.run(rx.wait_frames(&sim, mask)).unwrap();
    assert_eq!(events.end, mask);
    assert_eq!(rx.frame_count(&sim, 7), Ok(2));
    assert_eq!(rx.frame_count(&sim, 8), Ok(1));
    sim.run(rx.stop(&sim)).unwrap();
}
