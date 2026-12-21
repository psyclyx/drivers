//! Synthetic camera link from CCI-managed silicon to two TFE buffers.
#[path = "sensor/dual.rs"]
mod dual;
use camera_ctrl::{
    Chip, Register, Sensor, Width,
    sensor::{Controls, Gain, Mode, Setup},
};
use camera_ctrl_model::sensor::{ModelConfig as ChipConfig, SensorModel};
use csi2::{Bayer, Lanes, Link, Phy, Raw};
use hw::time::us;
use i2c::Addr;
use probe::audit;
use qcom_cci::{self as cci, Master::M0, Speed, Timing};
use qcom_cci_model::CciModel;
use qcom_csid::{self as csid, Crop, Output, Receiver, Route};
use qcom_csid_model::CsidModel;
use qcom_csiphy::{self as phy, Input};
use qcom_csiphy_model::PhyModel;
use qcom_ppi as ppi;
use qcom_ppi_model::PpiModel;
use qcom_tfe::{Camif, Config, Controller, Format, Path, Paths, Pattern, Port, Stream, regs};
use qcom_tfe_model::{ModelConfig, Payload, TfeModel};
use sim::{DMA_BASE, Sim};

const ADDR: Addr = Addr::new(0x28);
const CHIP: Chip = Chip::Imx471;

fn timing() -> Mode {
    let lanes = Lanes::new(Phy::Dphy, &[1, 0]).unwrap();
    Mode {
        width: 16,
        height: 4,
        depth: Raw::Bits10,
        clock_hz: 8_000_000,
        line_clocks: 360,
        minimum_frame: 256,
        link: Link::new(lanes, 720_000_000).unwrap(),
    }
}
fn sink() -> Config {
    let mut cfg = Config::new(2)
        .output(Stream::new(
            Port::Full,
            Format::Plain16(Raw::Bits10),
            8,
            2,
            16,
        ))
        .unwrap()
        .output(Stream::new(
            Port::Rdi0,
            Format::Mipi(Raw::Bits10),
            16,
            4,
            32,
        ))
        .unwrap();
    cfg.camif = Some(Camif::new(Pattern::Bayer(Bayer::Grbg), 2, 0));
    cfg
}

#[test]
fn raw_capture_and_cropped_pixel_path_stay_in_sync() {
    let mode = timing();
    let shape = mode.layout(2, true).unwrap();
    let mut module = CciModel::new(qcom_cci_model::ModelConfig::default());
    module
        .bus_mut(M0)
        .attach(ADDR, SensorModel::new(ChipConfig::new(CHIP)));
    let io = Sim::new(module, DMA_BASE);
    let clock = 37_500_000;
    let mut host = cci::Controller::new(
        io.mmio(),
        cci::Config::new(clock, [Timing::linux(clock, Speed::Fast), None]),
    )
    .unwrap();
    io.run(host.start(&io)).unwrap();
    let mut sensor = Sensor::new(ADDR, CHIP).unwrap();
    let mut port = host.port(M0);
    let controls = Controls {
        frame: 280,
        exposure: 64,
        gain: Gain::UNITY,
    };
    let setup = Setup {
        mode,
        verify: true,
        settle: us(10),
        controls,
        table: &[
            Register::new(0x34c, Width::U16).set(mode.width.into()),
            Register::new(0x34e, Width::U16).set(mode.height.into()),
        ],
    };
    io.run(sensor.start(&mut port, &io)).unwrap();
    io.run(sensor.configure(&mut port, &io, setup)).unwrap();

    let pad = Sim::new(
        PhyModel::new(qcom_csiphy_model::ModelConfig::default()),
        DMA_BASE,
    );
    let input = Input::from_link(mode.link, 54).unwrap();
    let mut pads = phy::Controller::new(pad.mmio(), phy::Config::new(input)).unwrap();
    pad.run(pads.start(&pad)).unwrap();
    let front = Sim::new(
        PpiModel::new(qcom_ppi_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut bridge = ppi::Controller::new(front.mmio(), ppi::Config::new(shape.lanes)).unwrap();
    front.run(bridge.start(&front)).unwrap();
    let decode = Sim::new(
        CsidModel::new(qcom_csid_model::ModelConfig::default()),
        DMA_BASE,
    );
    let crop = Crop {
        left: 4,
        top: 1,
        width: 8,
        height: 2,
        early_eof: true,
    };
    let mut routes = csid::Config::new(1, shape.lanes)
        .route(
            csid::Path::Ipp,
            Route::new(
                shape.id,
                Output::Pixels {
                    crop: Some(crop),
                    mode: csid::Mode::Local,
                },
            ),
        )
        .route(csid::Path::Rdi0, Route::new(shape.id, Output::Packed));
    routes.diagnostics = Receiver::ECC_WARNING;
    // The timer receives the CSID slot, which is distinct from the
    // sensor's VC. Tie this synthetic timer to the uncropped RDI rows.
    let timer = cci::SyncPoint {
        csid: 2,
        cid: routes
            .plan()
            .unwrap()
            .program(csid::Path::Rdi0)
            .unwrap()
            .cid(),
        line: shape.rows,
    };
    assert_ne!(timer.cid, shape.id.vc());
    let mut decoder = csid::Controller::new(decode.mmio(), routes).unwrap();
    decode.run(decoder.start(&decode)).unwrap();

    let capture = Sim::new(TfeModel::new(ModelConfig::default()), DMA_BASE);
    let cfg = sink();
    let arena = capture.alloc(cfg.layout().unwrap().bytes, 64);
    capture.with_device(|m, _| m.map(&arena));
    let mut tfe = Controller::new(capture.mmio(), arena, cfg).unwrap();
    capture.run(tfe.start(&capture)).unwrap();
    let mut mappings = dual::Mappings::default();
    let mut pair = dual::Pair::start(&mut mappings);
    let mut split = pair.queue(1);
    let mut wire = vec![0; shape.encoded_bytes().unwrap()];
    let mut job = tfe.submit(&capture, Paths::CAMIF | Paths::RDI0).unwrap();
    io.run(sensor.stream_on(&mut port, &io)).unwrap();

    for number in 1..=2 {
        if number == 2 {
            split = pair.queue(number);
            job = tfe.submit(&capture, Paths::CAMIF | Paths::RDI0).unwrap();
        }
        // Arm at the first frame. The group must remain closed until
        // the receiver forwards the programmed final line.
        let update = (number == 1).then(|| {
            sensor.update_batch(
                &mut port,
                &io,
                2,
                Controls {
                    exposure: 180,
                    ..controls
                },
                Some(timer),
            )
        });
        let mut update = core::pin::pin!(update);
        if let Some(task) = update.as_mut().as_pin_mut() {
            assert_eq!(io.run_within(us(50), task), None);
        }
        let exposed = io.with_device(|m, _| {
            m.bus_mut(M0)
                .target_mut::<SensorModel>(ADDR)
                .unwrap()
                .frame()
                .unwrap()
        });
        assert_eq!(exposed.coarse, if number == 1 { 64 } else { 180 });
        exposed.transmit(shape, number, &mut wire).unwrap();
        // One correctable bit in the second FS marker.
        if number == 2 {
            wire[3] ^= 1;
        }
        pad.with_device(|p, _| assert!(p.accepts(mode.link, 54)));
        front.with_device(|m, _| {
            assert_eq!(m.phy(), Some(Phy::Dphy));
            for chunk in wire.chunks(16) {
                let words = chunk.len().div_ceil(2) as u16;
                assert_eq!(m.push(0, words), words);
                assert_eq!(m.pop(0, words), words);
            }
        });
        pair.frame(split, number, &wire);
        let [Some(pixel), Some(raw), None, None] = decode
            .with_device(|m, _| {
                m.receive(
                    1,
                    shape.lanes,
                    shape.id,
                    &wire,
                    [u64::from(number) * 64, u64::from(number) * 64 + 60],
                )
            })
            .unwrap()
        else {
            panic!("missing frame output")
        };
        if let Some(task) = update.as_mut().as_pin_mut() {
            let rows = u16::try_from(raw.height).unwrap();
            io.with_device(|m, _| {
                assert_eq!(raw.cid, pixel.cid);
                assert!(!m.line_for(M0, timer.csid, shape.id.vc(), rows));
                assert!(!m.line_for(
                    M0,
                    timer.csid,
                    pixel.cid,
                    u16::try_from(pixel.height).unwrap()
                ));
                assert!(
                    !m.bus_mut(M0)
                        .target_mut::<SensorModel>(ADDR)
                        .unwrap()
                        .held()
                );
                assert!(m.line_for(M0, timer.csid, raw.cid, rows));
            });
            io.run(task).unwrap();
        }
        let event = decoder.poll(&decode).unwrap();
        assert_eq!(event.irq.rx.intersects(Receiver::ECC_WARNING), number == 2);
        let samples = pixel
            .bytes
            .as_chunks::<2>()
            .0
            .iter()
            .copied()
            .map(u16::from_le_bytes)
            .collect::<Vec<_>>();
        capture.with_device(|m, cx| {
            assert_eq!(m.pixels(cx, &samples, &[]).written, 1);
            assert_eq!(
                m.capture(
                    cx,
                    Path::Rdi0,
                    &[Payload {
                        port: Port::Rdi0,
                        rows: 4,
                        bytes: &raw.bytes
                    }]
                )
                .written,
                1 << 7
            );
        });
        capture.run(tfe.wait(&capture, job)).unwrap();
        let mut full = [0; 32];
        let mut packed = [0; 128];
        tfe.read(&capture, job, Port::Full, 0, &mut full).unwrap();
        tfe.read(&capture, job, Port::Rdi0, 0, &mut packed).unwrap();
        for (y, line) in packed.as_chunks::<32>().0.iter().enumerate() {
            let mut row = [0; 16];
            Raw::Bits10.unpack_wire(&line[..20], &mut row).unwrap();
            for (x, value) in row.into_iter().enumerate() {
                assert_eq!(value, (x + y * 3) as u16 + number - 1);
            }
            if (1..=2).contains(&y) {
                let actual = full.as_chunks::<16>().0[y - 1]
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .copied()
                    .map(u16::from_le_bytes)
                    .collect::<Vec<_>>();
                assert_eq!(
                    actual,
                    row[4..12].iter().map(|v| v << 6).collect::<Vec<_>>()[..]
                );
            }
        }
        tfe.release(job).unwrap();
    }
    assert_eq!(sensor.last_frame(), Some(2));
    io.with_device(|m, _| {
        let sync = m
            .submissions()
            .iter()
            .filter(|op| op.queue == cci::Queue::Sync && op.words[1] & 15 == 3)
            .count();
        assert_eq!(sync, 1);
        let dev = m.bus_mut(M0).target_mut::<SensorModel>(ADDR).unwrap();
        assert_eq!(dev.violation(), None);
        assert!(!dev.held());
    });
    let counters = decoder.counters(&decode).unwrap();
    assert_eq!((counters.packets, counters.ecc, counters.crc), (28, 1, 0));
    io.run(sensor.stop(&mut port, &io)).unwrap();
    pair.stop();
    capture.run(tfe.stop(&capture)).unwrap();
    decode.run(decoder.stop(&decode)).unwrap();
    front.run(bridge.stop(&front)).unwrap();
    pad.run(pads.stop(&pad)).unwrap();
    io.run(host.stop(&io)).unwrap();
    let trace = capture.records();
    assert_eq!(audit::fences(&trace, regs::TFE).count(), 0);
    assert_eq!(audit::sync(&trace, regs::TFE).count(), 0);
}
