//! Process-group method numbers, lengths and utility payloads.
use fastrpc::{
    Error, Page, Protocol, Scalars,
    service::{Attributes, Call, Create, Input, Mapping, Mode, Pages, Request, initial_bytes},
};
const DOWN: Protocol = Protocol::Downstream;
const MAIN: Protocol = Protocol::Mainline;
fn page() -> Page {
    Page::new(0x1000, 8 * 1024 * 1024).unwrap()
}
fn args(call: &Call, i: usize) -> &[u8] {
    let Some(Input::Bytes(bytes)) = call.input(i) else {
        panic!()
    };
    bytes
}
#[test]
fn service_matrix() {
    for (request, handle, method, inputs, out) in [
        (Request::Attach, 1, 0, 1, 0),
        (Request::Release, 1, 1, 1, 0),
        (Request::ReleaseHeap, 1, 9, 1, 1),
        (Request::Capabilities(255), 2, 0, 1, 1020),
        (Request::CpuInfo(3), 2, 1, 1, 0),
        (
            Request::Static {
                name: 5,
                heap: None,
            },
            1,
            8,
            3,
            0,
        ),
    ] {
        let call = Call::new(DOWN, 9, request).unwrap();
        assert_eq!(call.handle(), handle);
        assert_eq!(call.scalars().get(Scalars::METHOD), method);
        assert_eq!(call.scalars().get(Scalars::INPUTS), inputs);
        assert_eq!(call.output_bytes(), out);
        assert_eq!(
            call.client(),
            if request == Request::Release { 9 } else { 0 }
        );
        for n in 0..inputs {
            assert!(call.input(n as usize).is_some());
        }
        assert!(call.input(inputs as usize).is_none());
    }
    let call = Call::new(
        DOWN,
        3,
        Request::Static {
            name: 5,
            heap: None,
        },
    )
    .unwrap();
    assert_eq!(args(&call, 0), [3, 0, 0, 0, 5, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(args(&call, 2), [0; 16]);
}
#[test]
fn dynamic_inputs() {
    let attrs = Attributes::CRC;
    let create = Create {
        name: 5,
        image: 100,
        heap: page(),
        attributes: attrs,
        signature: 4,
    };
    let call = Call::new(DOWN, 2, Request::Create(create)).unwrap();
    assert_eq!(call.scalars().0, 0x0706_0000);
    assert_eq!(
        args(&call, 0),
        [
            2, 0, 0, 0, 5, 0, 0, 0, 100, 0, 0, 0, 1, 0, 0, 0, 4, 0, 0, 0, 4, 0, 0, 0
        ]
    );
    assert_eq!(call.input(1), Some(Input::Name(5)));
    assert_eq!(call.input(2), Some(Input::Image(100)));
    assert_eq!(args(&call, 3), page().bytes());
    assert_eq!(args(&call, 4), [4, 0, 0, 0]);
    assert_eq!(args(&call, 5), [4, 0, 0, 0]);
    let linux = Call::new(MAIN, 2, Request::Create(create)).unwrap();
    assert_eq!(linux.scalars().0, 0x0704_0000);
    let legacy = Call::new(
        DOWN,
        2,
        Request::Create(Create {
            attributes: Attributes::NONE,
            ..create
        }),
    )
    .unwrap();
    assert_eq!(legacy.scalars().0, 0x0604_0000);
    for bad in [
        Create { image: 1, ..create },
        Create {
            heap: Page::new(0, 4096).unwrap(),
            ..create
        },
        Create {
            attributes: Attributes(0x80),
            ..create
        },
    ] {
        assert!(Call::new(DOWN, 2, Request::Create(bad)).is_err());
    }
}
#[test]
fn mapping_abis() {
    for (mapping, method, num) in [
        (Mapping::Legacy(Pages::Add), 2, 1),
        (Mapping::Compat(Pages::Add), 4, 16),
        (
            Mapping::Memory {
                fd: 4,
                offset: 11,
                mode: Mode::Descriptor,
            },
            10,
            16,
        ),
    ] {
        let alias = 0x1234_5678_1234_5678;
        let map = Call::new(
            DOWN,
            33,
            Request::Map {
                mapping,
                alias,
                pages: page(),
            },
        )
        .unwrap();
        assert_eq!(map.scalars().get(Scalars::METHOD), method);
        let b = args(&map, 0);
        let offset = if method == 10 { 16 } else { 8 };
        assert_eq!(&b[offset..offset + 8], alias.to_le_bytes());
        assert_eq!(b[offset + 8], num);
        assert_eq!(args(&map, 1), page().bytes());
        if method == 10 {
            assert_eq!(args(&map, 2).len(), 0);
        }
        assert_eq!(map.output_bytes(), 8);
        let unmap = Call::new(
            DOWN,
            33,
            Request::Unmap {
                mapping,
                alias,
                bytes: 8192,
            },
        )
        .unwrap();
        assert_eq!(unmap.scalars().get(Scalars::METHOD), method + 1);
        assert_eq!(args(&unmap, 0).len(), 24);
        assert_eq!(&args(&unmap, 0)[16..], 8192u64.to_le_bytes());
    }
}
#[test]
fn allocation_bounds() {
    let mb = 1 << 20;
    assert_eq!(initial_bytes(DOWN, 0, Attributes::NONE), Ok(3 * mb));
    assert_eq!(initial_bytes(MAIN, 0, Attributes::NONE), Ok(2 * mb));
    assert_eq!(initial_bytes(DOWN, 128, Attributes::UNSIGNED), Ok(5 * mb));
    assert_eq!(initial_bytes(DOWN, mb + 1, Attributes::NONE), Ok(5 * mb));
    assert_eq!(initial_bytes(MAIN, 2 * mb, Attributes::NONE), Ok(8 * mb));
    assert!(initial_bytes(DOWN, 2 * mb + 1, Attributes::NONE).is_err());
    for n in [0, 256] {
        assert!(Call::new(DOWN, 7, Request::Capabilities(n)).is_err());
    }
}
#[test]
fn modern_process_calls() {
    const NEW: Protocol = Protocol::Modern;
    const MIB: u32 = 1 << 20;
    let none = Attributes::NONE;
    assert_eq!(initial_bytes(NEW, 0, none), Ok(5 * MIB));
    assert_eq!(initial_bytes(NEW, 5 * MIB, none), Ok(20 * MIB));
    assert!(initial_bytes(NEW, 5 * MIB + 1, none).is_err());
    let trusted = Attributes::UNSIGNED | Attributes::SYSTEM_UNSIGNED;
    assert!(initial_bytes(NEW, 0, trusted).is_ok());
    assert!(initial_bytes(DOWN, 0, trusted).is_err());
    assert!(initial_bytes(MAIN, 0, trusted).is_err());
    let create = Create {
        name: 5,
        image: 100,
        heap: Page::new(4096, u64::from(5 * MIB)).unwrap(),
        attributes: trusted,
        signature: 7,
    };
    let call = Call::new(NEW, 2, Request::Create(create)).unwrap();
    assert_eq!(call.scalars().0, 0x0704_0000);
    // The process releases itself, the root process does the rest.
    assert_eq!(call.client(), 0);
    let release = Call::new(NEW, 2, Request::Release).unwrap();
    assert_eq!((release.client(), release.scalars().0), (2, 0x0101_0000));
    assert_eq!(Call::new(NEW, 2, Request::ReleaseHeap), Err(Error::Service));
}
