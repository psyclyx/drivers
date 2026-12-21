//! Pure binding and DMA ownership tests without a firmware peer.

use exynos_mfc::{
    Buffers, Config, Controller, Decoder, Error, Features, Format, Instance, Invalid, Pixel,
    QueueBuffers, Setup, State, Storage, Timeouts, Unsupported, nal, wire,
};
use hw::{Bound, BusAddr, DmaBuffer, dma::HostDma, testing::ZeroMmio, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};
use video::{Codec, Mode, Port, Session, Span, Tag};

type Map = HostDma<Vec<u8>>;
type Core = Controller<'static, ZeroMmio, Map, 2, 4>;

fn dma(base: u64, len: u32) -> Map {
    Map::new(vec![0; len as usize], BusAddr(base))
}
fn cfg() -> Config<'static> {
    Config::new(Features(u32::MAX))
}
fn core() -> Buffers<Map> {
    Buffers::direct(
        dma(0x10_0000, wire::FIRMWARE_BYTES),
        dma(0x20_0000, wire::SYSTEM_BYTES),
    )
}
fn rings() -> QueueBuffers<Map> {
    QueueBuffers {
        input: dma(0x30_0000, nal::BUFFER as u32),
        output: dma(0x32_0000, nal::BUFFER as u32),
    }
}
fn setup() -> Setup {
    Setup::decoder(Codec::Vp9, Format::new(Pixel::Nv12, 64))
}
fn storage(base: u64) -> Storage<Map> {
    Storage::new(
        dma(
            base,
            wire::context_bytes(Mode::decoder(Codec::Vp9)).unwrap(),
        ),
        dma(base + 0x1_0000, 8192),
        dma(base + 0x2_0000, 4096),
        dma(base + 0x3_0000, 4096),
    )
}
fn session(base: u64) -> Instance<Map, 4> {
    Instance::new(storage(base), setup(), 64).unwrap()
}
fn invalid(buffers: Buffers<Map>, policy: Config<'static>, why: Invalid) {
    assert_eq!(Core::new(ZeroMmio, buffers, policy).err(), Some(why.into()));
}
#[test]
fn bad_firmware_or_queue_mappings() {
    for (pos, n) in [
        (0, wire::FIRMWARE_BYTES),
        (1, wire::FIRMWARE_BYTES),
        (4096, wire::FIRMWARE_BYTES - 1),
        (0x21_0000, wire::FIRMWARE_BYTES),
    ] {
        invalid(
            Buffers {
                firmware: dma(pos, n),
                ..core()
            },
            cfg(),
            Invalid::Buffer,
        );
    }
    invalid(
        Buffers {
            system: dma(0x1f_f000, wire::SYSTEM_BYTES),
            ..core()
        },
        cfg(),
        Invalid::Overlap,
    );
    invalid(
        Buffers {
            system: dma(0xffff_f000, wire::SYSTEM_BYTES),
            ..core()
        },
        cfg(),
        Invalid::Video(video::Error::Buffer),
    );
    let bad = |address, size| Buffers {
        queue: Some(QueueBuffers {
            output: dma(address, size),
            ..rings()
        }),
        ..core()
    };
    for addr in [0x10_0000, 0x20_0000, 0x30_0000, 0x31_0000] {
        invalid(bad(addr, nal::BUFFER as u32), cfg(), Invalid::Overlap);
    }
    invalid(bad(0x32_0100, nal::BUFFER as u32), cfg(), Invalid::Buffer);
    invalid(bad(0x32_0000, nal::SIZE), cfg(), Invalid::Buffer);
}
#[test]
fn policy_limits_and_wait_intervals() {
    let mut policy = cfg();
    policy.frequency = u32::MAX;
    invalid(core(), policy, Invalid::Frequency);
    policy.frequency = 0;
    for ip in [0, u32::MAX] {
        invalid(core(), Config { ip, ..policy }, Invalid::Parameters);
    }
    let zero = Bound::new(ms(100), ms(0));
    for timeouts in [
        Timeouts {
            command: zero,
            ..Timeouts::LINUX
        },
        Timeouts {
            bus: zero,
            ..Timeouts::LINUX
        },
    ] {
        invalid(core(), Config { timeouts, ..policy }, Invalid::Interval);
    }
    assert_eq!(
        Controller::<_, _, 0, 1>::new(ZeroMmio, core(), cfg()).err(),
        Some(Invalid::Capacity.into())
    );
    assert_eq!(
        Controller::<_, _, 1, 0>::new(ZeroMmio, core(), cfg()).err(),
        Some(Invalid::Capacity.into())
    );
    assert_eq!(
        Controller::<_, _, 1, 65>::new(ZeroMmio, core(), cfg()).err(),
        Some(Invalid::Capacity.into())
    );
}
#[test]
fn per_context_boundaries_and_metadata_ownership() {
    let base = 0x40_0000;
    let check = |buf, params, align, reason| {
        assert_eq!(
            Instance::<_, 4>::new(buf, params, align).err(),
            Some(Error::Invalid(reason))
        );
    };
    for alignment in [0, 8, 48, 8192] {
        check(storage(base), setup(), alignment, Invalid::Buffer);
    }
    check(storage(base + 64), setup(), 64, Invalid::Buffer);
    check(
        Storage {
            workspace: dma(base + 4096, 1024),
            ..storage(base)
        },
        setup(),
        64,
        Invalid::Overlap,
    );
    check(
        Storage {
            input: dma(base + 0x3_0000 - 64, 4096),
            ..storage(base)
        },
        setup(),
        64,
        Invalid::Overlap,
    );
    let with_metadata = |bytes| Storage {
        metadata: Some(dma(base + 0x4_0000, bytes)),
        ..storage(base)
    };
    let hdr = Setup::Decode {
        codec: Codec::Vp9,
        format: setup().format(),
        controls: Decoder {
            raw_hdr: true,
            ..Decoder::default()
        },
    };
    check(with_metadata(65_536), setup(), 64, Invalid::Metadata);
    check(storage(base), hdr, 64, Invalid::Metadata);
    check(with_metadata(1024), hdr, 64, Invalid::Buffer);
}
#[test]
fn disjoint_registration_rejects_all_cross_context_aliases() {
    let mut c = Core::new(
        ZeroMmio,
        Buffers {
            queue: Some(rings()),
            ..core()
        },
        cfg(),
    )
    .unwrap();
    for base in [0x10_0000, 0x20_0000, 0x30_0000, 0x32_0000] {
        assert_eq!(c.register(session(base)), Err(Invalid::Overlap.into()));
    }
    let first = c.register(session(0x40_0000)).unwrap();
    for base in [0x40_0000, 0x41_0000, 0x42_0000, 0x43_0000] {
        assert_eq!(c.register(session(base)), Err(Invalid::Overlap.into()));
    }
    let second = c.register(session(0x50_0000)).unwrap();
    assert_eq!(
        c.register(session(0x60_0000)),
        Err(Invalid::Capacity.into())
    );
    let prior = c.detach(first).unwrap();
    let next = c.register(prior).unwrap();
    assert_eq!(next.slot(), first.slot());
    assert!(next.generation() > second.generation());
    assert!(matches!(
        c.instance(first),
        Err(Error::Invalid(Invalid::Session))
    ));
    assert_eq!(c.detach(next).unwrap().into_storage().workspace.len(), 8192);
    let released = c.into_buffers();
    assert_eq!(released.buffers.queue.unwrap().input.len(), nal::BUFFER);
    assert_eq!(released.instances.iter().flatten().count(), 1);
}
#[test]
fn registration_observes_features() {
    let mut config = cfg();
    config.features = Features(0);
    let mut c = Core::new(ZeroMmio, core(), config).unwrap();
    let a = Setup::decoder(Codec::Av1, Format::new(Pixel::Nv12, 64));
    let ctx = Storage {
        context: dma(0x80_0000, wire::context_bytes(a.mode()).unwrap()),
        ..storage(0x50_0000)
    };
    assert_eq!(
        c.register(Instance::new(ctx, a, 64).unwrap()),
        Err(Unsupported::Features(Features::AV1.0).into())
    );
}
#[test]
fn attached_and_stopped_state_revoke_prestaged_input() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Core::new(ZeroMmio, core(), cfg()).unwrap();
    let id = c.register(session(0x40_0000)).unwrap();
    for n in [1, 2] {
        let t = c
            .session(id)
            .unwrap()
            .frames(Port::Input)
            .reserve(Span::prefix(1024), Tag::default())
            .unwrap();
        assert_eq!(t.generation(), n);
        sim.run(c.stop(&sim)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(
            c.instance(id).unwrap().queue(Port::Input).frame(t),
            Err(video::Error::Stale)
        );
    }
}
