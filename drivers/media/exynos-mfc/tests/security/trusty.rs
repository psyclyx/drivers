//! Secure-heap lending, MFC protection, direct decode and reclamation.
//! Firmware identity and DMA class values here are synthetic.
use super::*;
use gs_secure_buffer::{Config as Heap, Controller as Pool, Kind, Placement};
use gs_secure_buffer_model::Model as Trusty;

#[test]
fn lend_all_six_mappings_decode_after_wake_and_reclaim() {
    let s = world();
    let setup = Setup::decoder(Codec::Vp8, Format::new(Pixel::Nv12, 64));
    let bytes = [
        wire::FIRMWARE_BYTES,
        wire::SYSTEM_BYTES,
        wire::context_bytes(setup.mode()).unwrap(),
        1 << 20,
        65536,
        65536,
    ];
    let heap = Heap {
        protection_id: 5,
        alignment: 65536,
        kind: Kind::Contiguous,
        video_padding: false,
        dynamic: false,
    };
    let mut pages = bytes.map(|n| [s.alloc(heap.layout(n).unwrap().bytes as usize, 65536)]);
    let mut scratch = [[Segment::new(BusAddr(0), 0); 1]; 6];
    let mut pool = Pool::<_, 6>::new();
    let mut service = Trusty::default();
    let mut regions = Vec::new();
    let mut iovas = Vec::new();
    for (i, ((p, segments), n)) in pages
        .iter_mut()
        .zip(scratch.iter_mut())
        .zip(bytes)
        .enumerate()
    {
        let physical = p[0].bus_addr();
        let address = BusAddr(u64::from(IMAGE) + (i as u64) * 0x40_0000);
        let key = pool
            .reserve(&s, heap, n, Placement::At(address), p, segments)
            .unwrap();
        let window = pool.lend(&s, &mut service, &key).unwrap();
        assert_eq!(window.addr, address);
        let translated = service.translate(heap.protection_id, window.addr).unwrap();
        assert_eq!(translated, physical);
        assert_ne!(translated, window.addr);
        assert!(
            service
                .translate(heap.protection_id + 1, window.addr)
                .is_none()
        );
        let area = Arena::new(window).unwrap();
        s.with_device(|m, _| m.map_iova(area, Segment::new(translated, window.len)));
        iovas.push(area.base());
        regions.push(Protected::new(key, area));
    }
    let [code, system, context, workspace, input, output] = regions.try_into().unwrap();
    let mut c = Controller::<_, _, 1, 4>::new_protected(
        s.mmio(),
        Buffers::direct(code, system),
        cfg(),
        SECURITY,
    )
    .unwrap();
    let mut t = monitor(&s);
    s.run(c.start_protected(&s, &mut t)).unwrap();
    let storage = Storage::new(context, workspace, input, output);
    let id = c
        .register(Instance::new(storage, setup, 64).unwrap())
        .unwrap();
    s.run(c.execute(&s, id, Request::Open)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::CODEC_CONTROL) & 16, 16);
        assert_ne!(m.word(r::CODEC_TYPE) & (1 << 16), 0);
    });
    let (port, span, tag) = (Port::Input, Span::prefix(16384), Tag::new(2, 40));
    let src = c
        .session(id)
        .unwrap()
        .frames(port)
        .reserve(span, tag)
        .unwrap();
    let parsed = s
        .run(c.execute(
            &s,
            id,
            Request::Parse {
                input: src,
                data: Span::new(3, 10),
            },
        ))
        .unwrap();
    assert_eq!(parsed.input, Some(src));
    c.session(id).unwrap().frames(port).release(src).unwrap();
    s.run(c.execute(&s, id, Request::Init(None))).unwrap();
    s.run(c.suspend_protected(&s, &mut t)).unwrap();
    assert_eq!(service.grants().len(), 6);
    s.run(c.resume_protected(&s, &mut t)).unwrap();
    let input = c
        .session(id)
        .unwrap()
        .frames(port)
        .reserve(span, tag)
        .unwrap();
    let output = c
        .session(id)
        .unwrap()
        .frames(Port::Output)
        .reserve(span, Tag::default())
        .unwrap();
    s.with_device(|m, _| {
        m.decode(exynos_mfc_model::Decode {
            planes: [vec![0x85; 32], vec![0x49; 16], vec![]],
            ..Default::default()
        });
    });
    let done = s
        .run(c.execute(
            &s,
            id,
            Request::Decode {
                input,
                data: Span::new(1, 12),
                output,
            },
        ))
        .unwrap();
    assert_eq!(done.output, Some(output));
    assert!(!c.instance(id).unwrap().queue_eligible());
    s.with_device(|m, _| {
        assert_eq!(m.failure(), None);
        let tx = m.transfers().last().unwrap();
        assert_eq!(tx.planes[0], iovas[5]);
        assert_eq!(tx.queued, None);
    });
    for (p, ticket) in [(Port::Input, input), (Port::Output, output)] {
        c.session(id).unwrap().frames(p).release(ticket).unwrap();
    }
    s.run(c.execute(&s, id, Request::Close)).unwrap();
    s.run(c.stop_protected(&s, &mut t)).unwrap();
    let returned = c.into_protected_buffers().ok().unwrap();
    let [Some(instance)] = returned.instances else {
        panic!("missing context");
    };
    let storage = instance.into_storage();
    for d in [
        storage.output,
        storage.input,
        storage.workspace,
        storage.context,
        returned.buffers.system,
        returned.buffers.firmware,
    ] {
        let key = d.into_inner();
        assert!(pool.release(&s, &key).is_err());
        pool.reclaim(&s, &mut service, &key).unwrap();
        let allocation = pool.release(&s, &key).unwrap();
        assert_eq!(allocation.pages[0].read_u32_le(0), 0);
    }
    assert_eq!(pool.occupied(), 0);
    assert!(service.grants().is_empty());
}
