//! IOVA and admission boundaries for protected contexts.
use super::*;
use qcom_vidc::{Class, ContextBanks, Control, Nal, Settings, Work, Workspace};
use video::{Allocation, Protected};
type Lease = Protected<()>;
type ProtectedStream = Instance<Map, 9, Lease>;
type ProtectedCore<'a> = Controller<'a, ZeroMmio, Map, 4, 9, Lease>;

fn secure() -> Work<Arena> {
    Work {
        bitstream: arena(0x10_0000, 0x10_0000),
        pixel: arena(0x30_0000, 0x10_0000),
        nonpixel: arena(0x50_0000, 0x10_0000),
    }
}
fn ordinary() -> Arena {
    arena(0x0100_0000, 0x0100_0000)
}
fn banked() -> ContextBanks {
    ContextBanks::new(ordinary(), secure()).unwrap()
}
fn lease(bank: Arena, slot: u32) -> Lease {
    Protected::new((), arena(bank.base() + slot * 4096, 4096))
}
fn buffers(slot: u32) -> (Storage<Map, Lease>, Work<Lease>) {
    let work = secure().map(|v| lease(v, slot * 2));
    let storage = Storage::new(
        dma(0x0180_0000 + u64::from(slot) * 4096, 4096),
        lease(secure().bitstream, slot * 2 + 1),
        lease(secure().pixel, slot * 2 + 1),
    );
    (storage, work)
}
fn stream_at(slot: u32) -> ProtectedStream {
    let (storage, work) = buffers(slot);
    Instance::protected(storage, work, setup(Pixel::Nv12)).unwrap()
}
fn attach(scratch: &mut [u32]) -> ProtectedCore<'_> {
    ProtectedCore::new(
        ZeroMmio,
        Buffers {
            shared: dma(0x0100_0000, SHARED),
            scratch,
        },
        Config::new(Policy {
            rates: &[1],
            peak: 1,
        }),
    )
    .unwrap()
}

#[test]
fn admission_preserves_owners_and_enforces_all_secure_classes() {
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = attach(&mut scratch);
    let mut pending = Some(stream_at(0));
    assert_eq!(
        c.register_slot(&mut pending),
        Err(Invalid::Protection.into())
    );
    assert!(pending.is_some());
    c.bind_contexts(banked()).unwrap();
    assert_eq!(c.contexts(), Some(banked()));
    let first = c.register_slot(&mut pending).unwrap();
    assert_eq!(c.register_slot(&mut pending), Err(Invalid::Session.into()));
    assert_eq!(c.bind_contexts(banked()), Err(Invalid::State.into()));
    for i in 0..5 {
        let (mut storage, mut work) = buffers(1);
        match i {
            0 => core::mem::swap(&mut storage.input, &mut storage.output),
            1 => core::mem::swap(&mut work.pixel, &mut work.bitstream),
            2 => core::mem::swap(&mut work.nonpixel, &mut work.bitstream),
            3 => storage.private = dma(0x20_0000, 4096),
            _ => work.nonpixel = Protected::new((), arena(0x5f_f000, 4097)),
        }
        let stream = Instance::protected(storage, work, setup(Pixel::Nv12)).unwrap();
        assert_eq!(c.register(stream), Err(Invalid::Protection.into()));
    }
    let (storage, mut work) = buffers(1);
    work.pixel = lease(secure().pixel, 0);
    let alias = Instance::protected(storage, work, setup(Pixel::Nv12)).unwrap();
    assert_eq!(c.register(alias), Err(Invalid::Overlap.into()));
    c.register(stream_at(1)).unwrap();
    c.register(stream_at(2)).unwrap();
    pending = Some(stream_at(3));
    assert_eq!(c.register_slot(&mut pending), Err(Invalid::Capacity.into()));
    let (_, returned) = c.unregister(first).unwrap().into_parts();
    assert!(returned.is_some());
    c.register_slot(&mut pending).unwrap();
    assert!(pending.is_none());
}

#[test]
fn pool_aliases_alignment_and_ordinary_exclusions() {
    let normal = ordinary();
    let work = secure();
    let mut alias = work;
    alias.pixel = work.nonpixel;
    assert_eq!(
        ContextBanks::new(normal, alias),
        Err(Invalid::Overlap.into())
    );
    for bad in [
        arena(0x10_0001, 4096),
        arena(0x10_0000, 4095),
        arena(normal.base() - 4096, 8192),
    ] {
        assert_eq!(
            ContextBanks::new(
                normal,
                Work {
                    bitstream: bad,
                    ..work
                }
            ),
            Err(Invalid::Protection.into())
        );
    }
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = core(&mut scratch, &[]);
    let shifted = ContextBanks::new(arena(normal.base() + 4096, normal.bytes()), work).unwrap();
    assert_eq!(c.bind_contexts(shifted), Err(Invalid::Protection.into()));
    c.bind_contexts(banked()).unwrap();
    assert_eq!(
        c.register(stream(0x10_0000, Codec::H264)),
        Err(Invalid::Protection.into())
    );
    let trace = [Trace {
        iova: Region {
            addr: 0x10_0000,
            len: 4096,
        },
        physical: 4096,
    }];
    let mut c = core(&mut scratch, &trace);
    assert_eq!(c.bind_contexts(banked()), Err(Invalid::Protection.into()));
}

#[test]
fn mixed_mode_cannot_smuggle_a_cpu_mapping_into_protected_payloads() {
    type Mixed = Instance<Map, 9, Allocation<Map, ()>>;
    let decode = setup(Pixel::Nv12);
    let (storage, work) = buffers(0);
    let mut clients = storage.map_frames(Allocation::Protected);
    clients.input = Allocation::Mapped(dma(0x10_0000, 4096));
    assert_eq!(
        Mixed::protected(clients, work.map(Allocation::Protected), decode).err(),
        Some(Invalid::Protection.into())
    );
    let (storage, work) = buffers(0);
    let mut private = work.map(Allocation::Protected);
    private.nonpixel = Allocation::Mapped(dma(0x50_0000, 4096));
    assert_eq!(
        Mixed::protected(storage.map_frames(Allocation::Protected), private, decode).err(),
        Some(Invalid::Protection.into())
    );
    let (storage, _) = buffers(0);
    assert_eq!(
        Mixed::new(storage.map_frames(Allocation::Protected), decode).err(),
        Some(Invalid::Protection.into())
    );
}

fn encoder() -> Setup {
    Setup::encoder(
        Codec::Hevc,
        Size {
            width: 128,
            height: 128,
        },
        Pixel::Nv12,
        Rate::new(30, 1).unwrap(),
        35_000_000,
    )
}
#[test]
fn secure_encoder_checks_metadata_rate_and_framing() {
    let base = encoder();
    base.check_protected().unwrap();
    for i in 0..5 {
        let mut stream = base;
        let Settings::Encode(e) = &mut stream.settings else {
            unreachable!()
        };
        match i {
            0 => e.nal = Nal::One,
            1 => e.bitrate += 1,
            2 => e.control = Control::Quality,
            3 => stream.metadata = Metadata::ROI,
            _ => stream.extra_bytes[0] = 1,
        }
        stream.check().unwrap();
        assert_eq!(
            stream.check_protected(),
            Err(if i < 3 {
                Invalid::Parameters
            } else {
                Invalid::Metadata
            }
            .into())
        );
    }
}
#[test]
fn private_firmware_groups_stay_in_their_own_pools() {
    let work = secure();
    let workspace = Workspace {
        private: ordinary(),
        protected: Some(work),
    };
    let rows = [
        Buffer::Persist,
        Buffer::Persist1,
        Buffer::Scratch,
        Buffer::Scratch1,
        Buffer::Scratch2,
        Buffer::ExtraInput,
        Buffer::ExtraOutput,
    ]
    .map(|kind| row(kind, 4096, 1));
    let req = Requirements::parse(rows.as_flattened()).unwrap();
    for setup in [encoder(), setup(Pixel::Nv12Ubwc)] {
        let decode = setup.mode().decoding();
        let plan = Memory::plan(setup, workspace, req, 9, false, None, 0).unwrap();
        assert_eq!(plan.input.metadata.count, 0);
        assert_eq!(
            plan.output.metadata.region(0).unwrap().addr,
            ordinary().base()
        );
        let persist = if decode {
            work.bitstream
        } else {
            work.nonpixel
        };
        let expected = [
            persist,
            work.nonpixel,
            work.bitstream,
            work.nonpixel,
            work.pixel,
        ];
        for (g, bank) in plan.internal.iter().zip(expected) {
            assert!(bank.offset(g.region(0).unwrap().addr).is_some());
        }
        let sizes = plan.protected_used.unwrap();
        assert_eq!(
            sizes,
            Work {
                bitstream: if decode { 8192 } else { 4096 },
                nonpixel: if decode { 8192 } else { 12288 },
                pixel: 4096
            }
        );
        assert_eq!(Class::for_buffer(Buffer::ExtraInput, decode), Ok(None));
    }
    let recon = row(Buffer::Recon, 4096, 1);
    let req = Requirements::parse(&recon).unwrap();
    assert_eq!(
        Memory::plan(encoder(), workspace, req, 9, false, None, 0),
        Err(Unsupported::Feature.into())
    );
    let tiny = Workspace {
        private: ordinary(),
        protected: Some(work.map(|v| arena(v.base(), 4096))),
    };
    let req = Requirements::parse(rows.as_flattened()).unwrap();
    assert_eq!(
        Memory::plan(encoder(), tiny, req, 9, false, None, 0),
        Err(Invalid::Workspace.into())
    );
}

proptest! {
    #[test]
    fn end_of_each_bank_is_exclusive(which in 0u8..5,pages in 1u32..=128,extra in 0u32..8192){
        let mut scratch=[0;SCRATCH_WORDS];
        let mut c=attach(&mut scratch);
        c.bind_contexts(banked()).unwrap();
        let (mut storage,mut work)=buffers(0);
        let (bank,target)=match which{
            0=>(secure().pixel,&mut storage.output),
            1=>(secure().bitstream,&mut storage.input),
            2=>(secure().pixel,&mut work.pixel),
            3=>(secure().bitstream,&mut work.bitstream),
            _=>(secure().nonpixel,&mut work.nonpixel),
        };
        let bytes=pages*4096;
        let base=bank.base()+bank.bytes()-bytes;
        *target=Protected::new((),arena(base,bytes+extra));
        let stream=Instance::protected(storage,work,setup(Pixel::Nv12)).unwrap();
        let result=c.register(stream);
        prop_assert_eq!(result.is_ok(),extra==0);
        if extra!=0 {prop_assert_eq!(result,Err(Invalid::Protection.into()));}
    }
}
