//! Real register path, audit and removal after every access.
use exynos_mfc::{
    Buffers, Config, Features, Format, Instance, Pixel, QueueBuffers, Setup, Storage, nal, wire,
};
use exynos_mfc::{Controller, Error, Result, regs::MFC};
use exynos_mfc_model::{MfcModel, ModelConfig};
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim, SimDma};
use video::Codec;
type World = Sim<MfcModel>;
type Map = SimDma<MfcModel>;
fn world() -> World {
    Sim::new(MfcModel::new(ModelConfig::default()), DMA_BASE)
}
fn cfg() -> Config<'static> {
    Config::new(
        Features::MEM_CLEAR | Features::WAIT_READY | Features::NAL_QUEUE | Features::WAIT_QUEUE,
    )
}
fn alloc(s: &World, bytes: usize) -> Map {
    let d = s.alloc(bytes, 4096);
    s.with_device(|m, _| m.map(&d));
    d
}
fn buffers(s: &World) -> Buffers<Map> {
    Buffers {
        firmware: alloc(s, wire::FIRMWARE_BYTES as usize),
        system: alloc(s, wire::SYSTEM_BYTES as usize),
        queue: Some(QueueBuffers {
            input: alloc(s, nal::BUFFER),
            output: alloc(s, nal::BUFFER),
        }),
    }
}
fn decoder(s: &World) -> Instance<Map, 8> {
    let setup = Setup::decoder(Codec::H264, Format::new(Pixel::Nv12, 64));
    let storage = Storage::new(
        alloc(s, wire::context_bytes(setup.mode()).unwrap() as usize),
        alloc(s, 65536),
        alloc(s, 8192),
        alloc(s, 65536),
    );
    Instance::new(storage, setup, 64).unwrap()
}
use exynos_mfc::{Coding, Encoder, encoder::Avc};
use exynos_mfc::{Invalid, Request};
use exynos_mfc_model::Decode;
use video::{Port, Session, Span, Tag};
use video::{Rate, Size};

async fn path<M: Mmio>(s: &Sim<MfcModel>, m: M) -> Result<()> {
    let mut c = Controller::<_, _, 1, 8>::new(m, buffers(s), cfg())?;
    let id = c.register(decoder(s))?;
    let version = c
        .start(s, &vec![0x36; wire::FIRMWARE_BYTES as usize])
        .await?;
    assert_eq!(version.ip, wire::IP_16_6);
    c.execute(s, id, Request::Open).await?;
    let input = c
        .session(id)?
        .frames(Port::Input)
        .reserve(Span::prefix(1024), Tag::new(1, 0))
        .map_err(Invalid::Video)?;
    c.session(id)?
        .frames(Port::Input)
        .write(s, input, 3, b"header")
        .map_err(Invalid::Video)?;
    let parsed = c
        .execute(
            s,
            id,
            Request::Parse {
                input,
                data: Span::new(3, 6),
            },
        )
        .await?;
    assert_eq!(parsed.bytes, 6);
    c.session(id)?
        .frames(Port::Input)
        .release(input)
        .map_err(Invalid::Video)?;
    c.execute(s, id, Request::Init(None)).await?;
    let surface = c.instance(id)?.layout().unwrap().surface;
    assert_eq!(surface.size().width, 64);
    c.suspend(s).await?;
    c.resume(s).await?;
    c.start_queue(s).await?;
    let input = c
        .session(id)?
        .frames(Port::Input)
        .reserve(Span::prefix(1024), Tag::new(9, 2300))
        .map_err(Invalid::Video)?;
    c.session(id)?
        .frames(Port::Input)
        .write(s, input, 7, b"frame")
        .map_err(Invalid::Video)?;
    let output = c
        .session(id)?
        .frames(Port::Output)
        .reserve(Span::prefix(8192), Tag::default())
        .map_err(Invalid::Video)?;
    s.with_device(|d, _| {
        d.decode(Decode {
            planes: [vec![5, 6, 7, 8], vec![120, 130], vec![]],
            used: output.bit(),
            ..Decode::default()
        });
    });
    let token = c.enqueue(
        s,
        id,
        Request::Decode {
            input,
            data: Span::new(7, 5),
            output,
        },
    )?;
    let result = c.wait_next(s).await?;
    assert_eq!(result.token, token);
    assert_eq!(result.output, Some(output));
    let mut luma = [0; 4];
    c.session(id)?
        .frames(Port::Output)
        .read(s, output, 0, &mut luma)
        .map_err(Invalid::Video)?;
    assert_eq!(luma, [5, 6, 7, 8]);
    assert_eq!(
        c.instance(id)?
            .queue(Port::Output)
            .frame(output)
            .unwrap()
            .tag,
        Tag::new(9, 2300)
    );
    c.session(id)?
        .frames(Port::Input)
        .release(input)
        .map_err(Invalid::Video)?;
    c.session(id)?
        .frames(Port::Output)
        .release(output)
        .map_err(Invalid::Video)?;
    assert_eq!(c.instance(id)?.queue(Port::Output).retained(), output.bit());
    c.stop_queue(s).await?;
    let flushed = c.execute(s, id, Request::Flush).await?;
    assert_eq!(flushed.released, output.bit());
    let input = c
        .session(id)?
        .frames(Port::Input)
        .reserve(Span::prefix(1024), Tag::new(10, 4000))
        .map_err(Invalid::Video)?;
    let output = c
        .session(id)?
        .frames(Port::Output)
        .reserve(Span::prefix(8192), Tag::default())
        .map_err(Invalid::Video)?;
    c.execute(
        s,
        id,
        Request::Decode {
            input,
            data: Span::new(7, 5),
            output,
        },
    )
    .await?;
    let out = c
        .session(id)?
        .frames(Port::Output)
        .reserve(Span::new(8192, 8192), Tag::default())
        .map_err(Invalid::Video)?;
    c.execute(
        s,
        id,
        Request::Drain {
            output: Some(out),
            offset: 0,
        },
    )
    .await?;
    s.with_device(|d, _| {
        assert_eq!(d.transfers()[0].input, b"frame");
        assert_eq!(d.failure(), None);
    });
    c.execute(s, id, Request::Close).await?;
    c.detach(id)?;
    let enc = Encoder::new(
        Coding::Avc(Avc {
            profile: 2,
            cabac: true,
            level: 41,
            ..Avc::default()
        }),
        Size::new(64, 32).unwrap(),
        Format::new(Pixel::Nv12, 64),
        Rate::new(30, 1).unwrap(),
    );
    let storage = Storage::new(
        alloc(s, 131_072),
        alloc(s, 65536),
        alloc(s, 8192),
        alloc(s, 4096),
    );
    let id = c.register(Instance::new(storage, Setup::Encode(enc), 64)?)?;
    c.execute(s, id, Request::Open).await?;
    let output = c
        .session(id)?
        .frames(Port::Output)
        .reserve(Span::prefix(1024), Tag::default())
        .map_err(Invalid::Video)?;
    c.execute(
        s,
        id,
        Request::Header {
            output: Some(output),
            offset: 11,
        },
    )
    .await?;
    c.session(id)?
        .frames(Port::Output)
        .release(output)
        .map_err(Invalid::Video)?;
    c.execute(s, id, Request::Init(None)).await?;
    let output = c
        .session(id)?
        .frames(Port::Output)
        .reserve(Span::prefix(1024), Tag::default())
        .map_err(Invalid::Video)?;
    let input = c
        .session(id)?
        .frames(Port::Input)
        .reserve(Span::prefix(8192), Tag::new(17, 5000))
        .map_err(Invalid::Video)?;
    c.session(id)?
        .frames(Port::Input)
        .write(s, input, 0, &[3; 16])
        .map_err(Invalid::Video)?;
    let done = c
        .execute(
            s,
            id,
            Request::Encode {
                input,
                output: Some(output),
                offset: 7,
                changes: None,
            },
        )
        .await?;
    assert_eq!(done.bytes, 4);
    let mut bytes = [0; 4];
    c.session(id)?
        .frames(Port::Output)
        .read(s, output, 0, &mut bytes)
        .map_err(Invalid::Video)?;
    assert_eq!(bytes, 17u32.to_le_bytes());
    c.execute(s, id, Request::Close).await?;
    c.detach(id)?;
    c.flush_cache(s).await?;
    c.stop(s).await
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(5000), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        s.with_device(|m, _| assert_eq!(m.failure(), None, "commands: {:?}", m.commands()));
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, MFC).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, MFC).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 1400);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos_mfc removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use exynos_mfc::qos::{Governor, Vote};
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let mut base = DMA_BASE;
    let mut alloc = |n| {
        let d = hw::dma::HostDma::new(vec![0u8; n], base);
        base = base.offset((n as u64).next_multiple_of(4096));
        d
    };
    let mut c = Controller::<_, _, 1, 8>::new(
        ZeroMmio,
        Buffers::direct(
            alloc(wire::FIRMWARE_BYTES as usize),
            alloc(wire::SYSTEM_BYTES as usize),
        ),
        cfg(),
    )
    .unwrap();
    let storage = Storage::new(alloc(65536), alloc(65536), alloc(8192), alloc(65536));
    let setup = Setup::decoder(Codec::Vp8, Format::new(Pixel::Nv12, 64));
    let id = c
        .register(Instance::new(storage, setup, 64).unwrap())
        .unwrap();
    let mut governor = Governor::new();
    let mut power = exynos_mfc_model::Performance::default();
    let sizes = [
        measured(c.start(&h, &[0; 8])),
        measured(c.execute(&h, id, Request::Open)),
        measured(c.start_queue(&h)),
        measured(c.wait_next(&h)),
        measured(c.stop_queue(&h)),
        measured(c.suspend(&h)),
        measured(c.resume(&h)),
        measured(c.recover(&h)),
        measured(c.stop(&h)),
        measured(governor.apply(&mut power, &h, Vote::OFF)),
        measured(governor.restore(&mut power, &h)),
        measured(governor.stop(&mut power, &h)),
        measured(c.scale(&mut governor, &mut power, &h, Vote::OFF)),
        measured(c.restore_scale(&mut governor, &mut power, &h)),
    ];
    eprintln!("exynos_mfc future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}
