//! One RAW10 source through TPG, CSID and two TFE outputs, with
//! command-list dispatch through CDM.
use csi2::{Bayer, Lanes, PacketId, Phy, Raw};
use hw::Window;
use qcom_cdm as cdm;
use qcom_cdm_model as dispatcher;
use qcom_csid as csid;
use qcom_csid_model as decoder;
use qcom_tfe::{Camif, Config, Controller, Format, Path, Paths, Pattern, Port, Stream, regs};
use qcom_tfe_model::{ModelConfig, Payload, TfeModel};
use qcom_tpg as tpg;
use qcom_tpg_model as generator;
use sim::{DMA_BASE, Sim, regfile::DwordRegs};

#[test]
fn two_outputs_from_one_emitter() {
    let lanes = Lanes::new(Phy::Dphy, &[0, 1]).unwrap();
    let id = PacketId::new(1, Raw::Bits10.dt()).unwrap();
    let tx = Sim::new(
        generator::TpgModel::new(generator::ModelConfig::default()),
        DMA_BASE,
    );
    let mut source = tpg::Controller::new(
        tx.mmio(),
        Window::new(tx.mmio(), generator::TOP_BASE),
        tpg::Config::new(
            1,
            lanes,
            id.vc(),
            tpg::Slot {
                width: 8,
                height: 2,
                raw: Raw::Bits10,
                pattern: tpg::Pattern::Incrementing,
            },
        ),
    )
    .unwrap();
    let rx = Sim::new(
        decoder::CsidModel::new(decoder::ModelConfig::default()),
        DMA_BASE,
    );
    let routes = csid::Config::new(1, lanes)
        .route(
            csid::Path::Ipp,
            csid::Route::new(
                id,
                csid::Output::Pixels {
                    crop: None,
                    mode: csid::Mode::Local,
                },
            ),
        )
        .route(csid::Path::Rdi1, csid::Route::new(id, csid::Output::Packed));
    let mut sink = csid::Controller::new(rx.mmio(), routes).unwrap();

    let fabric = Sim::new(
        dispatcher::CdmModel::new(dispatcher::ModelConfig::default()),
        DMA_BASE,
    );
    let mut dc = cdm::Config::new(cdm::Arbitration::RoundRobin, 256);
    dc.depths = [4; 4];
    let lists = fabric.alloc(dc.bytes().unwrap(), 64);
    fabric.with_device(|m, _| m.map(&lists));
    let mut dispatch = cdm::Controller::new(fabric.mmio(), lists, dc).unwrap();
    fabric.run(dispatch.start(&fabric)).unwrap();

    let capture = Sim::new(TfeModel::new(ModelConfig::default()), DMA_BASE);
    let mut cfg = Config::new(2)
        .output(Stream::new(
            Port::Full,
            Format::Plain16(Raw::Bits10),
            8,
            2,
            16,
        ))
        .unwrap()
        .output(Stream::new(Port::Rdi1, Format::Mipi(Raw::Bits10), 8, 2, 16))
        .unwrap();
    cfg.camif = Some(Camif::new(Pattern::Bayer(Bayer::Rggb), 2, 0));
    let arena = capture.alloc(cfg.layout().unwrap().bytes, 64);
    capture.with_device(|m, _| m.map(&arena));
    let mut tfe = Controller::new(capture.mmio(), arena, cfg).unwrap();
    capture.run(tfe.start(&capture)).unwrap();
    let mut program = [0; 64];
    let local = 0x20000;
    let (frame, ticket) = tfe
        .submit_cdm(
            &capture,
            Paths::CAMIF | Paths::RDI1,
            local,
            &[[0x2660, 0x42]],
            &mut program,
            |w| dispatch.submit(&fabric, cdm::Fifo::F1, w),
        )
        .unwrap()
        .unwrap();
    fabric.run(dispatch.wait(&fabric, ticket)).unwrap();
    let writes = fabric.with_device(|m, _| m.take_writes());
    capture.with_device(|m, cx| {
        for write in writes {
            m.write_dword(cx, (write.addr - local) as usize, write.value);
        }
        assert_eq!(m.queued(0), 1);
        assert_eq!(m.queued(8), 1);
        assert_eq!(m.word(regs::IQ_CHANNEL_GAIN), 0x42);
    });
    assert!(!tfe.completed(frame).unwrap());
    rx.run(sink.start(&rx)).unwrap();
    tx.run(source.start(&tx)).unwrap();
    let emitter = tx.with_device(|m, _| m.source(1, 0)).unwrap();
    let mut packed = vec![0; emitter.bytes()];
    assert!(emitter.generate(&mut packed));
    let incoming = decoder::Frame {
        packet: emitter.packet,
        rows: emitter.height,
        number: 1,
        bytes: &packed,
        ticks: [11, 22],
        crc: [0; 2],
    };
    let [Some(image), None, Some(raw), None] = rx.with_device(|m, _| m.frame(incoming)) else {
        panic!("unexpected routing")
    };
    let pixels = image
        .bytes
        .as_chunks::<2>()
        .0
        .iter()
        .map(|p| u16::from_le_bytes(*p))
        .collect::<Vec<_>>();
    capture.with_device(|m, cx| {
        assert_eq!(m.pixels(cx, &pixels, &[]).written, 1);
        assert_eq!(
            m.capture(
                cx,
                Path::Rdi1,
                &[Payload {
                    port: Port::Rdi1,
                    rows: 2,
                    bytes: &raw.bytes
                }]
            )
            .written,
            1 << 8
        );
    });
    capture.run(tfe.wait(&capture, frame)).unwrap();
    let mut data = [0; 32];
    tfe.read(&capture, frame, Port::Full, 0, &mut data).unwrap();
    assert_eq!(
        data.as_chunks::<2>()
            .0
            .iter()
            .map(|p| u16::from_le_bytes(*p) >> 6)
            .collect::<Vec<_>>(),
        (0..16).collect::<Vec<_>>()
    );
    tfe.read(&capture, frame, Port::Rdi1, 0, &mut data).unwrap();
    assert_eq!(&data[..10], &packed[..10]);
    assert_eq!(&data[16..26], &packed[10..]);
    tfe.release(frame).unwrap();
    tx.run(source.stop(&tx)).unwrap();
    rx.run(sink.stop(&rx)).unwrap();
    fabric.run(dispatch.stop(&fabric)).unwrap();
    capture.run(tfe.stop(&capture)).unwrap();
}
