//! Synthetic correction stream feeding a synchronized writeback and
//! a JPEG camera request in one device address space.
use blit::{Address, Engine, Rect, Storage};
use exynos_gdc as gdc;
use exynos_gdc_model::{Model as Grid, ModelConfig as GridConfig};
use exynos_mcsc::{self as mc, Format, Input, Output, Pixel, Yuv};
use exynos_mcsc_model::Model as Scaler;
use exynos_smfc as jpeg;
use exynos_smfc_model::{ModelConfig as CodecConfig, SmfcModel};
use hw::{Instant, Window};
use probe::metrics::Counters;
use sim::{Ctx, DMA_BASE, Device, Sim, Width};
const SCALER: usize = 65536;
const CODEC: usize = 2 * SCALER;
const EXTENT: [u32; 2] = [96, 64];

struct Chain {
    lens: Grid,
    scale: Scaler,
    codec: SmfcModel,
    transferred: bool,
    encoded: bool,
}
impl Device for Chain {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off >= CODEC {
            self.codec.mmio_read(cx, off - CODEC, w)
        } else if off >= SCALER {
            self.scale.mmio_read(cx, off - SCALER, w)
        } else {
            self.lens.mmio_read(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off >= CODEC {
            self.codec.mmio_write(cx, off - CODEC, w, v);
        } else if off >= SCALER {
            self.scale.mmio_write(cx, off - SCALER, w, v);
        } else {
            self.lens.mmio_write(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let lens = self.lens.tick(cx);
        if !self.transferred && !self.lens.done().is_empty() {
            assert_eq!(self.lens.error(), None);
            assert_eq!(self.lens.word(gdc::regs::WRITE), 0);
            self.scale
                .feed(EXTENT[0], EXTENT[1], self.lens.stream())
                .unwrap();
            self.transferred = true;
        }
        let scale = self.scale.tick(cx);
        if !self.encoded && !self.scale.done().is_empty() {
            assert_eq!(self.scale.error(), None);
            assert_eq!(self.scale.word(mc::regs::FLOW_MODE), 2);
            assert_eq!(self.scale.word(mc::regs::FLOW_MASTER), 3);
            assert!(self.codec.camera_ready(cx));
            self.encoded = true;
        }
        lens.into_iter()
            .chain(scale)
            .chain(self.codec.tick(cx))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.lens.irq_asserted() || self.scale.irq_asserted() || self.codec.irq_asserted()
    }
}
fn setup() -> Sim<Chain> {
    let pipeline = Chain {
        lens: Grid::new(GridConfig::new(gdc::Revision::V11)),
        scale: Scaler::new(exynos_mcsc_model::ModelConfig::default()),
        codec: SmfcModel::new(CodecConfig {
            camera_handshake: true,
            ..CodecConfig::default()
        }),
        transferred: false,
        encoded: false,
    };
    Sim::new(pipeline, DMA_BASE)
}
#[test]
fn corrected_crop_reaches_camera_codec_without_cpu_frame_copy() {
    let s = setup();
    let source = [s.alloc(96 * 64 * 2, 64)];
    let input = s.alloc(8192, 64);
    let compressed = s.alloc(32768, 64);
    s.with_device(|p, _| {
        p.lens.map(&source).unwrap();
        p.codec.map(&input, &compressed);
    });
    let mut lens =
        gdc::Controller::new(s.mmio(), gdc::Config::new(gdc::Revision::V11), source, None).unwrap();
    s.run(lens.start(&s)).unwrap();
    let mut pixels = vec![128; 96 * 64 * 2];
    for line in pixels[..96 * 64].as_chunks_mut::<96>().0 {
        line[..50].fill(24);
        line[50..].fill(224);
    }
    lens.buffers().write(Address::base(0), &pixels).unwrap();

    let mut codec = jpeg::Controller::new(
        Window::new(s.mmio(), CODEC),
        input,
        compressed,
        jpeg::Config::new(jpeg::Variant::Exynos8890),
    )
    .unwrap();
    codec.start(&s).unwrap();
    let image = jpeg::Image::packed(jpeg::Format::Nv12, 64, 32, 0).unwrap();
    let mut request = jpeg::Encode::new(image, jpeg::Stream::new(0, 32768));
    request.camera = true;
    codec.prepare_camera(&s).unwrap();
    let camera = codec.submit_encode(&s, request).unwrap();
    assert!(s.with_device(|p, _| p.codec.awaiting_camera()));
    let mark = s.records().len();
    {
        // One exclusive mapping moves between two device owners. A
        // camera-ready event alone lets the JPEG encoder read the raster.
        let frame = [codec.camera_input(camera).unwrap()];
        s.with_device(|p, _| p.scale.map(&frame).unwrap());
        let mut scale = mc::Controller::new(
            Window::new(s.mmio(), SCALER),
            mc::Config::LINUX,
            frame,
            None,
        )
        .unwrap();
        s.run(scale.start(&s)).unwrap();
        let buffers = [Storage::one(0)];
        let outputs = [Output {
            hwfc: true,
            ..Output::new(
                3,
                Rect::new(16, 16, 64, 32),
                64,
                32,
                Format::new(Pixel::Yuv(Yuv::Nv12)),
                &buffers,
            )
        }];
        scale
            .submit(
                &s,
                mc::Job {
                    id: 7,
                    input: Input::new(96, 64),
                    outputs: &outputs,
                },
            )
            .unwrap();

        let format = gdc::Format::new(gdc::Pixel::Nv16);
        let stream = gdc::Target::Stream {
            format,
            width: 96,
            height: 64,
        };
        let raw = gdc::Image::new(format, 96, 64, Storage::one(0));
        let grid = gdc::Grid {
            horizontal: &[512; gdc::POINTS],
            ..gdc::Grid::IDENTITY
        };
        lens.submit(
            &s,
            gdc::Job {
                id: 7,
                source: raw,
                virtual_input: false,
                destination: stream,
                warp: gdc::Warp::Input(grid),
            },
        )
        .unwrap();
        s.run(lens.wait(&s)).unwrap();
        assert_eq!(s.run(scale.wait(&s)).unwrap().id, 7);
        s.run(scale.stop(&s)).unwrap();
    }
    s.run(lens.stop(&s)).unwrap();
    let jpeg::Completion::Encoded { main, .. } = s.run(codec.wait(&s, camera)).unwrap() else {
        panic!()
    };
    let transfers = Counters::<8>::of(&s.records()[mark..]);
    assert_eq!((transfers.dma_reads, transfers.dma_writes), (0, 0));
    assert!(s.with_device(|p, _| p.transferred && p.encoded));
    let mut bytes = vec![0; main.len as usize];
    codec.read_output(camera, 0, &mut bytes).unwrap();
    assert_eq!(&bytes[..2], &[255, 216]);
    assert_eq!(&bytes[bytes.len() - 2..], &[255, 217]);
    codec.release(camera).unwrap();

    // The two-pixel correction moves the boundary from x=50 to 48.
    // Cropping removes another 16 columns before subsampling and JPEG.
    codec.write_input(0, &bytes).unwrap();
    let decode = jpeg::Decode::new(jpeg::Stream::new(0, main.len), image);
    let (lease, _) = s
        .run(codec.decode(&s, decode, &mut jpeg::Tables::new()))
        .unwrap();
    let mut result = [0; 64 * 32];
    codec.read_output(lease, 0, &mut result).unwrap();
    for row in result.as_chunks::<64>().0 {
        assert!(row[..32].iter().all(|v| v.abs_diff(24) <= 2));
        assert!(row[32..].iter().all(|v| v.abs_diff(224) <= 2));
    }
    codec.release(lease).unwrap();
    codec.stop(&s).unwrap();
}
