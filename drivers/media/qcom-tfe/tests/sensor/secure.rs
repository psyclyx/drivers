//! Capture and unpack a camera-only frame without restoring CPU ownership
//! between the paired writers and the offline processor.
#[path = "../protected/loan.rs"]
mod loan;

use super::{Dispatch, OPE, config, convert, ope_config, queue_config, world};
use hw::{
    DmaBuffer, Segment, Window,
    dma::{Remap, memory::Memory},
};
use qcom_cdm_model::{CdmModel, ModelConfig};
use qcom_ope as ope;
use qcom_tfe::{
    Port,
    arena::Secure,
    dual::{Controller, Side},
};
use qcom_tfe_model::SIZE;
use scm::memory::Region;
use sim::{DMA_BASE, Sim};

const EMPTY: [Region; 1] = [Region { base: 0, size: 0 }];

#[test]
fn camera_only_tfe_to_cdm_ope_then_release_each_loan() {
    let s = world(DMA_BASE);
    let mut first = EMPTY;
    let mut second = EMPTY;
    let images = loan::assign(&s, &mut first);
    let output = loan::assign(&s, &mut second);
    let aperture = Segment::new(images.iova(), images.bytes() as u32);
    let target = Segment::new(output.iova(), output.bytes() as u32);
    s.with_device(|m, _| {
        m.tfe.map_protected(aperture);
        m.tfe.protect_images(true);
    });
    let mut capture = Controller::secure(
        Window::new(s.mmio(), 0),
        Window::new(s.mmio(), SIZE),
        Secure::new(images),
        &config(),
    )
    .ok()
    .unwrap();
    s.run(capture.start(&s)).unwrap();

    // Commands have ordinary CDM ownership. Only the image grants move.
    let bus = Sim::new(
        CdmModel::new(ModelConfig::default()),
        DMA_BASE.offset(0x10000),
    );
    let commands = queue_config();
    let lists = bus.alloc(commands.bytes().unwrap(), 64);
    let addr = lists.bus_addr();
    let mut dispatch = Dispatch::start(bus, Remap::new(lists, addr).ok().unwrap(), commands);

    let mark = s.records().len();
    let frame = capture.submit(&s).unwrap();
    for (side, start) in [(Side::Left, 0), (Side::Right, 8)] {
        let samples = core::array::from_fn::<_, 32, _>(|i| (start + i % 8 + i / 8 * 16) as u16);
        let status = s.with_device(|m, cx| m.tfe.pixels(cx, side, &samples, &[]));
        assert_eq!(status.written, 1);
        capture.poll(&s).unwrap();
        assert_eq!(
            capture.pending(frame).unwrap().is_empty(),
            side == Side::Right
        );
    }
    s.run(capture.wait(&s, frame)).unwrap();
    let input = capture.protected_view(&s, frame, Port::Full).unwrap();
    let source = Segment::new(input.iova(), input.bytes() as u32);
    s.with_device(|m, _| m.ope.map_protected(source, target));
    let mut engine =
        ope::Controller::secure(Window::new(s.mmio(), OPE), input, output, ope_config())
            .ok()
            .unwrap();
    let job = convert(&s, &mut engine, &mut dispatch, mark);
    let view = engine.protected_view(&s, job).unwrap();
    assert_eq!(view.iova(), target.addr);
    assert_eq!(view.bytes(), target.len as usize);

    engine.release(job).unwrap();
    dispatch.stop();
    s.run(engine.stop(&s)).unwrap();
    let (_, output) = engine.into_buffers();
    capture.release(frame).unwrap();
    s.run(capture.stop(&s)).unwrap();
    s.with_device(|m, _| {
        m.ope.unmap_all();
        m.tfe.unmap_all();
    });
    let raw = capture.into_buffers().images.into_inner().reclaim();
    assert!(raw[..20].iter().any(|b| *b != 0));
    let bytes = output.into_inner().reclaim();
    for (y, row) in bytes.as_chunks::<48>().0.iter().take(4).enumerate() {
        for (x, w) in row[..32].as_chunks::<2>().0.iter().enumerate() {
            assert_eq!(u16::from_le_bytes(*w), (y * 16 + x) as u16);
        }
        assert_eq!(&row[32..], &[0; 16]);
    }
}
