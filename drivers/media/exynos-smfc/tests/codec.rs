//! Full controller path over register-based compression and decompression.
use exynos_smfc::{Completion, Config, Decode, Encode, Format, Image, Stream, Tables, Variant};
use exynos_smfc::{
    Controller, Error, Fault, Invalid, Job, Plane, Quantization, Rect, Sampling, State, Thumbnail,
    Unsupported, Wait, regs as r,
};
use exynos_smfc_model::Fault as Inject;
use exynos_smfc_model::{ModelConfig, SmfcModel};
use hw::{Bound, time::us};
use sim::{DMA_BASE, SimDma};
use sim::{Sim, SimMmio};
fn cfg() -> Config {
    Config::new(Variant::Exynos8890)
}
fn world() -> Sim<SmfcModel> {
    Sim::new(SmfcModel::new(ModelConfig::default()), DMA_BASE)
}
fn buffers(s: &Sim<SmfcModel>) -> (SimDma<SmfcModel>, SimDma<SmfcModel>) {
    let input = s.alloc(4096, 64);
    let output = s.alloc(16384, 64);
    s.with_device(|m, _| m.map(&input, &output));
    (input, output)
}
fn gray() -> Image {
    Image::packed(Format::Gray, 8, 8, 0).unwrap()
}
fn compressed() -> Stream {
    Stream::new(17, 4096)
}

type Driver = Controller<SimMmio<SmfcModel>, SimDma<SmfcModel>>;
fn start(s: &Sim<SmfcModel>, cfg: Config) -> Driver {
    let (input, output) = buffers(s);
    let mut c = Controller::new(s.mmio(), input, output, cfg).unwrap();
    c.start(s).unwrap();
    c
}
fn request() -> Encode<'static> {
    Encode::new(gray(), compressed())
}
fn stream(c: &Driver, job_id: Job, secondary: bool) -> Vec<u8> {
    let Completion::Encoded { main, thumbnail } = c.completion(job_id).unwrap().unwrap() else {
        panic!()
    };
    let payload = if secondary { thumbnail.unwrap() } else { main };
    let offset = payload.addr.0 - c.layout().output().addr.0;
    let mut bytes = vec![0; payload.len as usize];
    c.read_output(job_id, offset as usize, &mut bytes).unwrap();
    bytes
}
fn inject(s: &Sim<SmfcModel>, fault: Inject) {
    s.with_device(|m, _| m.inject(fault));
}
fn reg(s: &Sim<SmfcModel>, reg: hw::Reg<u32>) -> u32 {
    s.with_device(|m, _| m.word(reg))
}

#[test]
fn irq_capture_and_lease() {
    let s = world();
    let mut c = start(&s, cfg());
    let irq = c.irq_handle();
    assert_eq!(c.version(), Some(ModelConfig::default().version));
    assert_eq!(irq.take_irq().unwrap(), None);
    c.write_input(0, &[123; 64]).unwrap();
    let job = c.submit_encode(&s, request()).unwrap();
    assert_eq!(c.job(), Some(job));
    assert_eq!(irq.take_irq().unwrap(), None);
    assert_eq!(c.write_input(0, &[0]), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(c.release(job), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(
        c.read_output(job, 17, &mut [0; 2]),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        c.submit_encode(&s, request()),
        Err(Error::Invalid(Invalid::Busy))
    );
    s.advance(us(301));
    assert!(s.irq_asserted());
    let event = irq.take_irq();
    assert!(!s.irq_asserted());
    assert_eq!(reg(&s, r::MAIN_CNTL) & (r::CODECON_MASK | r::INTERRUPT), 0);
    let Some(output) = c.on_irq(&s, event).unwrap() else {
        panic!()
    };
    assert_eq!(c.completion(job), Ok(Some(output)));
    assert_eq!(s.run(c.wait(&s, job)), Ok(output));
    assert_eq!(c.on_irq(&s, event), Err(Error::Invalid(Invalid::Job)));
    assert_eq!(
        c.read_output(job, 16, &mut [0; 1]),
        Err(Error::Invalid(Invalid::Buffer))
    );
    let bytes = stream(&c, job, false);
    assert_eq!(&bytes[..2], &[0xff, 0xd8]);
    assert!(c.read_output(job, 17 + bytes.len(), &mut [0; 1]).is_err());
    c.release(job).unwrap();
    assert_eq!(c.completion(job), Err(Error::Invalid(Invalid::Job)));
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(reg(&s, r::MAIN_CNTL) & r::RELEASE, 0);
    assert_eq!(
        c.submit_encode(&s, request()),
        Err(Error::Invalid(Invalid::State))
    );
    c.start(&s).unwrap();
    let next = c.submit_encode(&s, request()).unwrap();
    assert!(next.serial() > job.serial());
    c.recover(&s).unwrap();
    assert_eq!(c.completion(next), Err(Error::Invalid(Invalid::Job)));
}

#[test]
fn crop_stride_and_inverse_transform() {
    let s = world();
    let mut c = start(&s, cfg());
    let mut source = Image::packed(Format::Gray, 16, 16, 3).unwrap();
    source.planes[0].stride = 20;
    let mut raw = [0x44; 323];
    for y in 0..8 {
        for x in 0..8 {
            raw[3 + (y + 3) * 20 + x + 4] = (x * 28 + y * 2) as u8;
        }
    }
    c.write_input(0, &raw).unwrap();
    let mut request = Encode::new(source, compressed());
    request.quantization = Quantization::Quality(100);
    request.crop = Rect {
        left: 4,
        top: 3,
        width: 8,
        height: 8,
    };
    let (job_id, _) = s.run(c.encode(&s, request)).unwrap();
    assert_eq!(reg(&s, r::MAIN_IMAGE_SO_PLANE), 12);
    assert_eq!(reg(&s, r::MAIN_IMAGE_PO_PLANE), 64);
    let bytes = stream(&c, job_id, false);
    c.release(job_id).unwrap();
    let mut dst = gray();
    dst.planes[0] = Plane {
        offset: 256,
        stride: 12,
    };
    let req = Decode::new(Stream::new(7, bytes.len() as u32), dst);
    c.write_input(7, &bytes).unwrap();
    let (decoded, _) = s.run(c.decode(&s, req, &mut Tables::new())).unwrap();
    let mut recovered = [0; 96];
    c.read_output(decoded, 256, &mut recovered).unwrap();
    for y in 0..8 {
        for x in 0..8 {
            assert!(recovered[y * 12 + x].abs_diff(raw[3 + (y + 3) * 20 + x + 4]) <= 1);
        }
    }
}

fn solid(f: Format) -> (Vec<u8>, [u8; 3]) {
    let rgb = [77, 85, 255];
    let yuv = [80, 109, 189];
    match f {
        Format::Gray => (vec![80; 64], [80, 128, 128]),
        Format::Rgb565 => ([0, 248].repeat(64), rgb),
        Format::Bgr565 => ([31, 0].repeat(64), rgb),
        Format::Rgb24 => ([255, 0, 0].repeat(64), rgb),
        Format::Bgr24 => ([0, 0, 255].repeat(64), rgb),
        Format::Bgra32 => ([0, 0, 255, 255].repeat(64), rgb),
        Format::Rgba32 => ([255, 0, 0, 255].repeat(64), rgb),
        Format::Yuyv => ([80, 109, 80, 189].repeat(32), yuv),
        Format::Yvyu => ([80, 189, 80, 109].repeat(32), yuv),
        Format::Uyvy => ([109, 80, 189, 80].repeat(32), yuv),
        Format::Vyuy => ([189, 80, 109, 80].repeat(32), yuv),
        _ => {
            let mut bytes = vec![80; 64];
            let size = match f {
                Format::Yuv444 => 64,
                Format::Yuv422 | Format::Nv16 | Format::Nv61 => 32,
                _ => 16,
            };
            let (a, b) = if matches!(f, Format::Nv21 | Format::Nv61 | Format::Yvu420) {
                (189, 109)
            } else {
                (109, 189)
            };
            if f.planes() == 2 {
                bytes.extend([a, b].repeat(size));
            } else {
                bytes.extend(vec![a; size]);
                bytes.extend(vec![b; size]);
            }
            (bytes, yuv)
        }
    }
}

#[test]
fn every_format_both_directions() {
    let s = world();
    let mut c = start(&s, cfg());
    for format in Format::ALL {
        let (src, expected) = solid(format);
        let image = Image::packed(format, 8, 8, 23).unwrap();
        c.write_input(23, &src).unwrap();
        let mut request = Encode::new(image, compressed());
        request.quantization = Quantization::Quality(100);
        let (job_id, _) = s.run(c.encode(&s, request)).unwrap();
        let bytes = stream(&c, job_id, false);
        c.release(job_id).unwrap();
        let mut tables = Tables::new();
        let h = jpeg::parse(bytes.as_slice(), &mut tables).unwrap();
        assert_eq!(h.frame, request.frame());
        h.decode(bytes.as_slice(), &tables, |loc, q, k| {
            assert_eq!(q, &[1; 64]);
            let dc = (i16::from(expected[usize::from(loc.component)]) - 128) * 8;
            assert_eq!(k[0], dc, "{format:?}");
            assert!(k[1..].iter().all(|&x| x == 0));
            Ok(())
        })
        .unwrap();
        c.write_input(3, &bytes).unwrap();
        let request = Decode::new(Stream::new(3, bytes.len() as u32), image);
        let (decoded, _) = s.run(c.decode(&s, request, &mut tables)).unwrap();
        let mut dst = vec![0; src.len()];
        c.read_output(decoded, 23, &mut dst).unwrap();
        if matches!(
            format,
            Format::Rgb24 | Format::Bgr24 | Format::Bgra32 | Format::Rgba32
        ) {
            assert!(dst.iter().zip(&src).all(|(a, b)| a.abs_diff(*b) <= 1));
        } else {
            assert_eq!(dst, src, "{format:?}");
        }
        c.release(decoded).unwrap();
    }
}

#[test]
fn back_to_back_custom_tables_and_restarts() {
    let model = ModelConfig {
        variant: Variant::Exynos7870,
        ..ModelConfig::default()
    };
    let s = Sim::new(SmfcModel::new(model), DMA_BASE);
    let mut c = start(&s, Config::new(model.variant));
    let image = Image::packed(Format::Yuyv, 16, 16, 0).unwrap();
    let thumb = Image::packed(Format::Yuyv, 8, 8, 512).unwrap();
    let mut request = Encode::new(image, Stream::new(0, 8192));
    let q = [[19; 64], [48; 64]];
    request.quantization = Quantization::Custom(&q);
    request.restart = 1;
    request.thumbnail = Some(Thumbnail::new(thumb, Stream::new(8192, 8192)));
    c.write_input(0, &[77, 116, 77, 134].repeat(256)).unwrap();
    c.write_input(512, &[94, 110, 94, 151].repeat(32)).unwrap();
    let job_id = c.submit_encode(&s, request).unwrap();
    assert!(job_id.dual());
    assert_ne!(reg(&s, r::MAIN_CNTL) & r::BTB, 0);
    assert_eq!(reg(&s, r::SEC_TABLE_SELECT), r::SEC_SELECT);
    assert_eq!(reg(&s, r::SEC_CNTL), 1);
    s.run(c.wait(&s, job_id)).unwrap();
    let mut parsed_tables = Tables::new();
    for second in [false, true] {
        let bytes = stream(&c, job_id, second);
        let header = jpeg::parse(bytes.as_slice(), &mut parsed_tables).unwrap();
        assert_eq!(
            header.frame,
            if second {
                request.secondary().unwrap()
            } else {
                request.frame()
            }
        );
        let expected = if second { jpeg::QUANT } else { q };
        assert_eq!(
            parsed_tables.quant,
            [Some(expected[0]), Some(expected[1]), None, None]
        );
        assert_eq!(header.check_scan(bytes.as_slice()), Ok(bytes.len()));
    }
    c.release(job_id).unwrap();
    let (next, _) = s
        .run(c.encode(&s, Encode::new(image, Stream::new(0, 8192))))
        .unwrap();
    assert!(!next.dual());
    assert_eq!(reg(&s, r::MAIN_CNTL) & r::RST_MASK, 0);
    assert_eq!(reg(&s, r::SEC_CNTL), 0);
}

#[test]
fn camera_flow_control_and_cancel() {
    let model = ModelConfig {
        camera_handshake: true,
        ..ModelConfig::default()
    };
    let s = Sim::new(SmfcModel::new(model), DMA_BASE);
    let mut cfg = cfg();
    cfg.timeouts.camera = Bound::new(us(500), us(50));
    let mut c = start(&s, cfg);
    let image = Image::packed(Format::Nv12, 16, 16, 0).unwrap();
    c.write_input(0, &[128; 384]).unwrap();
    let mut request = Encode::new(image, compressed());
    request.camera = true;
    assert_eq!(
        c.submit_encode(&s, request),
        Err(Error::Invalid(Invalid::Camera))
    );
    assert_eq!(c.prepare_camera(&s).unwrap(), c.layout().input());
    assert!(c.write_input(0, &[1]).is_err());
    let job_id = c.submit_encode(&s, request).unwrap();
    assert!(job_id.camera());
    let arena = c.layout().input();
    {
        use hw::DmaBuffer;
        let lease = c.camera_input(job_id).unwrap();
        assert_eq!(lease.bus_addr(), arena.addr);
        assert_eq!(lease.len(), arena.len as usize);
    }
    assert!(s.with_device(|m, _| m.awaiting_camera()));
    assert_eq!(reg(&s, r::INT_EN) & (1 << 5), 0);
    assert_ne!(reg(&s, r::INT_EN) & r::TIMER, 0);
    assert!(matches!(
        s.run(c.wait(&s, job_id)),
        Err(Error::Timeout {
            waiting_for: Wait::Camera,
            ..
        })
    ));
    assert_eq!(c.job(), Some(job_id));
    assert!(s.with_device(SmfcModel::camera_ready));
    s.run(c.wait(&s, job_id)).unwrap();
    assert!(matches!(
        c.camera_input(job_id),
        Err(Error::Invalid(Invalid::Camera))
    ));
    c.release(job_id).unwrap();
    assert!(matches!(
        c.camera_input(job_id),
        Err(Error::Invalid(Invalid::Job))
    ));
    c.prepare_camera(&s).unwrap();
    let bad = Encode {
        camera: true,
        ..Encode::new(gray(), compressed())
    };
    assert_eq!(
        c.submit_encode(&s, bad),
        Err(Error::Unsupported(Unsupported::Camera))
    );
    c.recover(&s).unwrap();
    c.write_input(0, &[127]).unwrap();
    assert!(!s.with_device(SmfcModel::camera_ready));
}

#[test]
fn invalid_requests_are_atomic() {
    let s = world();
    let mut c = start(&s, cfg());
    let mut req = request();
    req.stream.len = 1024;
    assert!(matches!(
        c.submit_encode(&s, req),
        Err(Error::Invalid(Invalid::Capacity(_)))
    ));
    req = request();
    req.restart = 65;
    assert_eq!(
        c.submit_encode(&s, req),
        Err(Error::Invalid(Invalid::Restart))
    );
    req = request();
    req.sampling = Sampling::Y444;
    assert_eq!(
        c.submit_encode(&s, req),
        Err(Error::Unsupported(Unsupported::Sampling))
    );
    req = request();
    req.thumbnail = Some(Thumbnail::new(gray(), Stream::new(2048, 4096)));
    assert_eq!(
        c.submit_encode(&s, req),
        Err(Error::Invalid(Invalid::Overlap))
    );
    req = request();
    req.quantization = Quantization::Quality(0);
    assert_eq!(
        c.submit_encode(&s, req),
        Err(Error::Invalid(Invalid::Quantization))
    );
    assert_eq!(s.with_device(|m, _| (m.resets(), m.launches())), (1, 0));
    assert_eq!(c.job(), None);
    assert!(c.write_input(usize::MAX, &[1]).is_err());
    c.write_input(0, &[0; 128]).unwrap();
    assert!(matches!(
        c.submit_decode(
            &s,
            Decode::new(Stream::new(0, 128), gray()),
            &mut Tables::new()
        ),
        Err(Error::Invalid(Invalid::Jpeg(_)))
    ));
    assert_eq!(s.with_device(|m, _| (m.resets(), m.launches())), (1, 0));
}

#[test]
fn encode_only_and_single_codec() {
    for variant in [Variant::Exynos3475, Variant::Exynos7420] {
        let model = ModelConfig {
            variant,
            ..ModelConfig::default()
        };
        let s = Sim::new(SmfcModel::new(model), DMA_BASE);
        let mut c = start(&s, Config::new(variant));
        assert_eq!(
            c.prepare_camera(&s),
            Err(Error::Unsupported(Unsupported::Camera))
        );
        let mut req = request();
        req.thumbnail = Some(Thumbnail::new(gray(), Stream::new(8192, 4096)));
        assert_eq!(
            c.submit_encode(&s, req),
            Err(Error::Unsupported(Unsupported::Thumbnail))
        );
        let (job_id, _) = s.run(c.encode(&s, request())).unwrap();
        let bytes = stream(&c, job_id, false);
        c.release(job_id).unwrap();
        c.write_input(27, &bytes).unwrap();
        let req = Decode::new(Stream::new(27, bytes.len() as u32), gray());
        let mut tables = Tables::new();
        let result = c.submit_decode(&s, req, &mut tables);
        if variant.decode() {
            let job = result.unwrap();
            let base = reg(&s, r::MAIN_BASE);
            let count = reg(&s, r::MAIN_STREAM_SIZE);
            let end = c.layout().input().addr.0 as u32 + 27 + bytes.len() as u32;
            assert_eq!((base & !31) + count * 32, end.next_multiple_of(32));
            s.run(c.wait(&s, job)).unwrap();
        } else {
            assert_eq!(result, Err(Error::Unsupported(Unsupported::Decode)));
        }
    }
}

#[test]
fn sparse_decoding_and_validation_levels() {
    let s = world();
    let mut c = start(&s, cfg());
    let mut parsed_tables = Tables::quality(90).unwrap();
    let counts = [1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
    parsed_tables.dc[0] = Some(jpeg::Huffman {
        counts,
        symbols: [0; 12],
    });
    parsed_tables.ac[0] = Some(jpeg::Huffman {
        counts,
        symbols: [0; 162],
    });
    let mut bytes = [0; 512];
    let f = jpeg::Frame::new(8, 8, Sampling::Gray);
    let size = jpeg::encode(f, &parsed_tables, &mut bytes, |_, _, _| Ok(())).unwrap();
    c.write_input(0, &bytes[..size]).unwrap();
    let mut req = Decode::new(Stream::new(0, size as u32), gray());
    let mut parsed = Tables::new();
    let (job_id, _) = s.run(c.decode(&s, req, &mut parsed)).unwrap();
    let mut pixel = [0];
    c.read_output(job_id, 9, &mut pixel).unwrap();
    assert_eq!(pixel, [128]);
    assert_eq!(reg(&s, r::HTBL_LUMA_ACLEN), 1);
    assert_eq!(reg(&s, r::HTBL_LUMA_ACVAL.at(42, 4)), 0);
    c.release(job_id).unwrap();
    req.image.width = 12;
    assert_eq!(
        c.submit_decode(&s, req, &mut parsed),
        Err(Error::Invalid(Invalid::Size))
    );
    req.image = gray();
    bytes[size - 3] = 0;
    c.write_input(0, &bytes[..size]).unwrap();
    req.verify_coefficients = true;
    assert_eq!(
        c.submit_decode(&s, req, &mut parsed),
        Err(Error::Invalid(Invalid::Jpeg(jpeg::Error::Scan)))
    );
    req.verify_coefficients = false;
    let job_id = c.submit_decode(&s, req, &mut parsed).unwrap();
    assert_eq!(
        s.run(c.wait(&s, job_id)),
        Err(Error::Device(Fault::Main(1)))
    );
    c.recover(&s).unwrap();
    req.stream.len -= 1;
    assert_eq!(
        c.submit_decode(&s, req, &mut parsed),
        Err(Error::Invalid(Invalid::Jpeg(jpeg::Error::Incomplete)))
    );
}

#[test]
fn decoder_table_sharing_and_sampling() {
    let s = world();
    let mut c = start(&s, cfg());
    let mut bytes = [0; 2048];
    for sampling in [Sampling::Y411, Sampling::Y422V, Sampling::Y444] {
        let mut parsed_tables = Tables::quality(81).unwrap();
        parsed_tables.quant[3] = parsed_tables.quant[1];
        let mut f = jpeg::Frame::new(17, 19, sampling);
        f.restart = 1;
        f.components[1].quant = 3;
        f.components[2].quant = 3;
        let size = jpeg::encode(f, &parsed_tables, &mut bytes, |_, _, _| Ok(())).unwrap();
        c.write_input(3, &bytes[..size]).unwrap();
        let image = Image::packed(Format::Rgb24, f.width, f.height, 0).unwrap();
        let mut req = Decode::new(Stream::new(3, size as u32), image);
        req.verify_coefficients = true;
        let (job_id, _) = s.run(c.decode(&s, req, &mut parsed_tables)).unwrap();
        assert_eq!(reg(&s, r::MAIN_TABLE_SELECT), 0x303fc);
        let mut rgb = [0; 3];
        c.read_output(job_id, 17 * 19 * 3 - 3, &mut rgb).unwrap();
        assert_eq!(rgb, [128; 3]);
        c.release(job_id).unwrap();
    }
}

#[test]
fn errors_preserve_leases_and_recover() {
    let s = world();
    let mut c = start(&s, cfg());
    for (fault, expected) in [
        (Inject::Status(0x802, 0), Fault::Main(0x802)),
        (Inject::Status(2, 4), Fault::Secondary(4)),
        (Inject::Size(0), Fault::Size(0)),
        (Inject::Size(4097), Fault::Size(4097)),
    ] {
        inject(&s, fault);
        let job = c.submit_encode(&s, request()).unwrap();
        assert_eq!(s.run(c.wait(&s, job)), Err(Error::Device(expected)));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.job(), Some(job));
        assert!(c.release(job).is_err());
        let irq = c.last_fault().unwrap();
        c.recover(&s).unwrap();
        assert_eq!(c.job(), None);
        assert_eq!(c.last_fault(), Some(irq));
    }
    inject(&s, Inject::Status(2, 0));
    let mut req = request();
    req.thumbnail = Some(Thumbnail::new(gray(), Stream::new(8192, 4096)));
    assert_eq!(
        s.run(c.encode(&s, req)),
        Err(Error::Device(Fault::Secondary(0)))
    );
    c.recover(&s).unwrap();
    s.with_device(|m, _| m.unmap_all());
    assert_eq!(
        s.run(c.encode(&s, request())),
        Err(Error::Device(Fault::Main(1)))
    );
    c.stop(&s).unwrap();
}

#[test]
fn stall_reset_and_disconnect() {
    let s = world();
    let mut cfg = cfg();
    cfg.timeouts.frame = Bound::new(us(500), us(50));
    let mut c = start(&s, cfg);
    inject(&s, Inject::Stall);
    let job_id = c.submit_encode(&s, request()).unwrap();
    assert!(matches!(
        s.run(c.wait(&s, job_id)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert!(c.job().is_some());
    inject(&s, Inject::ResetStuck);
    assert_eq!(c.recover(&s), Err(Error::Device(Fault::Reset(0))));
    assert_eq!(c.state(), State::Failed);
    inject(&s, Inject::Recover);
    c.recover(&s).unwrap();
    let next = c.submit_encode(&s, request()).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.wait(&s, next)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(c.stop(&s), Err(Error::Gone));
    assert_eq!(c.recover(&s), Err(Error::Gone));
    let (input, output) = c.into_buffers();
    assert_ne!(
        hw::DmaBuffer::bus_addr(&input),
        hw::DmaBuffer::bus_addr(&output)
    );
}
