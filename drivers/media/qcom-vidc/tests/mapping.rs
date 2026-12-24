//! IOVA binding, firmware requirement negotiation and scratch planning.
use hw::{BusAddr, DmaBuffer, Segment, dma::HostDma, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_vidc::{
    Buffers, Config, Controller, Error, Fault, Instance, Invalid, Memory, Metadata, Pixel, Policy,
    Setup, Storage, Trace, Unsupported,
    transport::{SCRATCH_WORDS, SHARED},
};
use vidc_hfi::{Buffer, Region, Requirements};
use video::{Arena, Codec, Port, Rate, Size, Span};

type Map = HostDma<Vec<u8>>;
type Stream = Instance<Map, 9>;
type Core<'a> = Controller<'a, ZeroMmio, Map, 4, 9>;
fn dma(base: u64, len: usize) -> Map {
    Map::new(vec![0; len], BusAddr(base))
}
fn arena(base: u32, len: u32) -> Arena {
    Arena::new(Segment::new(BusAddr(u64::from(base)), len)).unwrap()
}
fn storage(base: u64) -> Storage<Map> {
    Storage::new(
        dma(base, 8192),
        dma(base + 8192, 4096),
        dma(base + 12288, 4096),
    )
}
fn setup(pixel: Pixel) -> Setup {
    Setup::decoder(
        Codec::Hevc,
        Size {
            width: 256,
            height: 128,
        },
        pixel,
        Rate::new(30, 1).unwrap(),
    )
}
fn stream(base: u64, codec: Codec) -> Stream {
    let s = Setup::decoder(
        codec,
        Size {
            width: 128,
            height: 128,
        },
        Pixel::Nv12Ubwc,
        Rate::new(30, 1).unwrap(),
    );
    Instance::new(storage(base), s).unwrap()
}
fn core<'a>(scratch: &'a mut [u32], trace: &'a [Trace]) -> Core<'a> {
    let mut cfg = Config::new(Policy {
        rates: &[1],
        peak: 1,
    });
    cfg.trace = trace;
    Core::new(
        ZeroMmio,
        Buffers {
            shared: dma(0x0100_0000, SHARED),
            scratch,
        },
        cfg,
    )
    .unwrap()
}
#[test]
fn separate_complete_iova_ranges() {
    let s = setup(Pixel::P010);
    for (mut buffers, why) in [
        (storage(0), Invalid::Mapping),
        (storage(0x1_0001), Invalid::Mapping),
        (storage(0x2_0000), Invalid::Overlap),
        (storage(0x3_0000), Invalid::Overlap),
    ] {
        match buffers.private.bus_addr().0 {
            0x2_0000 => buffers.input = dma(0x2_1000, 4096),
            0x3_0000 => buffers.output = dma(0x3_2000, 4096),
            _ => {}
        }
        assert_eq!(Stream::new(buffers, s).err(), Some(why.into()));
    }
    assert_eq!(
        Instance::<_, 3>::new(storage(0x1_0000), s).err(),
        Some(Invalid::Capacity.into())
    );
    assert!(Stream::new(storage(0xffff_c000), s).is_ok());
    assert!(Stream::new(storage(0xffff_d000), s).is_err());
}
#[test]
fn private_ranges_cannot_alias_queues_trace_or_other_streams() {
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = core(
        &mut scratch,
        &[Trace {
            iova: Region {
                addr: 0x0800_0000,
                len: 4096,
            },
            physical: 0x0400_0000,
        }],
    );
    let id = c.register(stream(0x0040_0000, Codec::Hevc)).unwrap();
    for overlap in [
        0x003f_d000,
        0x0040_0000,
        0x0040_3000,
        0x0100_0000,
        0x012f_f000,
        0x07ff_d000,
        0x0800_0000,
    ] {
        assert_eq!(
            c.register(stream(overlap, Codec::H264)),
            Err(Invalid::Overlap.into())
        );
    }
    let old = c.unregister(id).unwrap();
    assert!(c.instance(id).is_err());
    let new = c.register(old).unwrap();
    assert_ne!(id, new);
    let released = c.into_buffers();
    assert_eq!(released.buffers.shared.bus_addr(), BusAddr(0x0100_0000));
    let memory = released
        .instances
        .into_iter()
        .flatten()
        .next()
        .unwrap()
        .into_storage();
    assert_eq!(memory.input.bus_addr(), BusAddr(0x0040_2000));
}
#[test]
fn vp9_limit_is_per_core() {
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = core(&mut scratch, &[]);
    let ids =
        [0x1_0000, 0x2_0000, 0x3_0000].map(|base| c.register(stream(base, Codec::Vp9)).unwrap());
    assert_eq!(
        c.register(stream(0x4_0000, Codec::Vp9)),
        Err(Invalid::Capacity.into())
    );
    c.register(stream(0x4_0000, Codec::H264)).unwrap();
    c.unregister(ids[1]).unwrap();
    c.register(stream(0x2_0000, Codec::Vp9)).unwrap();
}
fn row(kind: Buffer, bytes: u32, n: u32) -> [u32; 8] {
    [kind as u32, bytes, 0, n, 0, 0, 0, 4096]
}
fn plan(s: Setup, words: &[u32], old: Option<&Memory>, floor: u32) -> qcom_vidc::Result<Memory> {
    Memory::plan(
        s,
        arena(0x10_0000, 32 << 20),
        Requirements::parse(words).unwrap(),
        16,
        false,
        old,
        floor,
    )
}
#[test]
fn split_dpb_and_per_slot_metadata_follow_host_and_firmware_floors() {
    let mut s = setup(Pixel::Nv12);
    s.metadata = Metadata::TIMESTAMP;
    let words = [
        row(Buffer::Persist1, 4112, 1),
        row(Buffer::Scratch2, 4096, 4),
        [Buffer::Scratch as u32, 33, 10_000, 2, 3, 1, 0, 8192],
        row(Buffer::Output, 94_080, 4),
        row(Buffer::ExtraOutput, 16, 1),
        row(Buffer::ExtraOutput2, 24_576, 1),
        row(Buffer::Output2, 212_992, 3),
        [Buffer::Input as u32, 4096, 8_388_608, 1, 4, 3, 0, 16_384],
    ];
    let m = plan(s, words.as_flattened(), None, 7).unwrap();
    assert_eq!(m.persistent, 8192);
    assert_eq!(
        m.internal[1].region(0),
        Some(Region {
            addr: 0x10_0000,
            len: 4112
        })
    );
    assert_eq!(m.internal[2].count, 3);
    assert_eq!(
        m.internal[2].region(2),
        Some(Region {
            addr: 0x10_a000,
            len: 33
        })
    );
    assert_eq!(m.internal[4].region(0).unwrap().addr, 0x10_e000);
    assert_eq!((m.dpb.count, m.dpb.bytes), (7, 94_080));
    assert_eq!((m.dpb_extra.count, m.dpb_extra.bytes), (7, 16_384));
    assert_eq!(m.port(Port::Input).bytes, 8_388_608);
    assert_eq!(m.input.alignment, 16_384);
    assert_eq!(m.input.metadata.count, 0);
    assert_eq!(m.output.metadata.kind, Buffer::ExtraOutput2);
    assert_eq!(
        (m.output.metadata.count, m.output.metadata.bytes),
        (16, 24_576)
    );
    assert_eq!(m.output.count, 4);
    assert_eq!(m.output.bytes.max(212_992), m.output.bytes);
    let last = m.output.metadata.region(15).unwrap();
    assert_eq!(last.addr + last.len, 0x10_0000 + m.used);
    assert!(m.output.metadata.region(16).is_none());
    assert!(m.dpb.region(7).is_none());
}
#[test]
fn persistent_state_must_survive_refresh_in_place() {
    let s = setup(Pixel::Nv12);
    let mut rows = [row(Buffer::Persist, 1024, 1), row(Buffer::Scratch, 4096, 2)];
    let first = plan(s, rows.as_flattened(), None, 0).unwrap();
    rows[1][1] = 0x10_0000;
    let second = plan(s, rows.as_flattened(), Some(&first), 7).unwrap();
    assert_eq!(first.internal[0], second.internal[0]);
    assert!(second.used > first.used);
    // So do the places of the packets, of which there may be some inside.
    let large = Setup {
        size: Size {
            width: 1280,
            height: 720,
        },
        ..s
    };
    let next = plan(large, rows.as_flattened(), Some(&first), 7).unwrap();
    assert_eq!(next.input, first.input);
    assert!(next.output.bytes > first.output.bytes);
    // The firmware goes on with the buffer it has, whatever size it names.
    for bytes in [512, 0x2000] {
        rows[0][1] = bytes;
        let third = plan(s, rows.as_flattened(), Some(&second), 7).unwrap();
        assert_eq!(third, second);
    }
    // One it never had can't come from a refresh.
    let more = [rows[0], rows[1], row(Buffer::Persist1, 4096, 1)];
    assert_eq!(
        plan(s, more.as_flattened(), Some(&second), 7),
        Err(Unsupported::Feature.into())
    );
}
#[test]
fn address_and_size_boundaries() {
    let s = setup(Pixel::Nv12Ubwc);
    let r = row(Buffer::Scratch, 8192, 2);
    let req = Requirements::parse(&r).unwrap();
    let fit = |base, bytes, slots| Memory::plan(s, arena(base, bytes), req, slots, false, None, 0);
    for slots in [0, 1, 3, 65] {
        assert_eq!(
            fit(0x10_0000, 0x2_0000, slots),
            Err(Invalid::Capacity.into())
        );
    }
    assert_eq!(fit(0, 0x2_0000, 16), Err(Invalid::Capacity.into()));
    assert_eq!(fit(0xffff_c001, 16383, 16), Err(Invalid::Workspace.into()));
    assert_eq!(fit(0xffff_c000, 16384, 16).unwrap().used, 16384);
    assert_eq!(fit(0x10_0001, 20479, 16).unwrap().used, 20479);
    let mut port = fit(0x10_0000, 16384, 4).unwrap().output;
    port.bytes = 5000;
    port.alignment = 8192;
    let area = arena(0x10_1000, 33672);
    assert_eq!(port.slot(area, 0), Ok(Span::new(4096, 5000)));
    assert_eq!(port.slot(area, 3), Ok(Span::new(28672, 5000)));
    assert_eq!(port.slot(area, 4), Err(Invalid::Mapping.into()));
    assert_eq!(
        port.slot(arena(0x10_1000, 33671), 3),
        Err(Invalid::Mapping.into())
    );
    port.bytes = u32::MAX;
    assert_eq!(port.slot(area, 0), Err(Invalid::Mapping.into()));
}
#[test]
fn malformed_or_unsatisfiable_requirements() {
    let s = setup(Pixel::Nv12Ubwc);
    let invalid = Error::Device(Fault::Requirements);
    for (words, expected) in [
        (row(Buffer::Scratch, 0, 1), invalid),
        (row(Buffer::Recon, 4096, 65), invalid),
        ([4, 512, 0, 1, 1, 1, 0, 17], invalid),
        (row(Buffer::Output, 4096, 5), Invalid::Capacity.into()),
        (row(Buffer::ExtraOutput, 4096, 17), Invalid::Capacity.into()),
        (row(Buffer::Scratch, u32::MAX, 1), Invalid::Workspace.into()),
        (
            row(Buffer::Scratch, 0x8000_0000, 2),
            Invalid::Workspace.into(),
        ),
        (
            [4, 128, u32::MAX, 1, 1, 1, 0, 16],
            Invalid::Workspace.into(),
        ),
    ] {
        assert_eq!(plan(s, &words, None, 0), Err(expected), "{words:?}");
    }
    let contiguous = [5, 8192, 0, 1, 1, 1, 1, 4096];
    let req = Requirements::parse(&contiguous).unwrap();
    assert_eq!(
        plan(s, &contiguous, None, 0),
        Err(Unsupported::Feature.into())
    );
    assert!(Memory::plan(s, arena(0x10_0000, 8192), req, 16, true, None, 0).is_ok());
    assert_eq!(
        plan(s, &row(Buffer::Output, 0, 1), None, 5),
        Err(Invalid::Capacity.into())
    );
    assert_eq!(plan(s, &row(Buffer::Output, 0, 1), None, 51), Err(invalid));
}
#[test]
fn firmware_can_require_metadata_without_optional_properties() {
    let base = setup(Pixel::Nv12Ubwc);
    let encoder = Setup::encoder(Codec::H264, base.size, base.pixel, base.rate, 1_000_000);
    let words = [
        row(Buffer::ExtraInput, 24, 1),
        row(Buffer::ExtraOutput, 8192, 1),
    ];
    let m = plan(encoder, words.as_flattened(), None, 0).unwrap();
    assert_eq!(
        (m.input.metadata.bytes, m.output.metadata.bytes),
        (4096, 8192)
    );
    let m = plan(base, &words[1], None, 0).unwrap();
    assert_eq!(m.output.metadata.bytes, 16384);
}
proptest! {
    #[test]
    fn private_groups_are_aligned_disjoint_and_bounded(
        start in 0u32..4096,align in 5u32..=16,bytes in 1u32..0x10_0000,
        region in 0u32..0x10_0000,count in 1u32..=32,
    ){
        let words=[[5,8192,0,1,1,1,0,4096],[6,bytes,region,count,0,0,0,1<<align],[7,128,0,2,1,1,0,8192]];
        let area=arena(0x10_0000+start,64<<20);
        let s=setup(Pixel::Nv12);
        let req=Requirements::parse(words.as_flattened()).unwrap();
        let m=Memory::plan(s,area,req,16,false,None,0).unwrap();
        let mut end=u64::from(area.base());
        for g in m.internal.into_iter().chain([m.dpb,m.dpb_extra,m.input.metadata,m.output.metadata]){
            for slot in 0..g.count{
                let r=g.region(usize::from(slot)).unwrap();
                prop_assert!(u64::from(r.addr)>=end);
                let (alignment,stride)=if g.kind==Buffer::Scratch{((1<<align).max(4096),r.len.max(region))}else{(4096,r.len)};
                prop_assert_eq!(r.addr%alignment,0);
                end=u64::from(r.addr)+u64::from(stride);
                prop_assert!(end<=area.segment().end());
            }
            prop_assert!(g.region(usize::from(g.count)).is_none());
        }
        prop_assert!(end<=u64::from(area.base()+m.used));
        prop_assert!(m.used<=area.bytes());
    }
    #[test]
    fn increasing_metadata_limits_never_shrink_storage(low in 0u32..32768,increment in 0u32..32768){
        let mut s=setup(Pixel::Nv12Ubwc);
        let row=row(Buffer::ExtraOutput,low,1);
        let small=plan(s,&row,None,0).unwrap();
        s.extra_bytes[1]=low+increment;
        let big=plan(s,&row,None,0).unwrap();
        prop_assert!(small.used<=big.used);
        prop_assert!(big.output.metadata.bytes>=low+increment);
    }
}

#[path = "mapping/protection.rs"]
mod protection;
