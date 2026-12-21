//! Boot, parse, issue a queued frame, release a reference and stop.
use exynos_mfc::{
    Buffers, Config, Controller, Features, Format, Instance, Pixel, QueueBuffers, Setup, Storage,
    nal, qos, wire,
};
use exynos_mfc_model::{MfcModel, ModelConfig, Performance};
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
use exynos_mfc::{Invalid, Request};
use exynos_mfc_model::Decode;
use video::{Port, Session, Span, Tag};

fn main() {
    protected();
    let sim = world();
    let s = &sim;
    sim.run(async {
        let m = s.mmio();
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
        let load = c
            .instance(id)?
            .workload(video::Rate::new(30, 1).map_err(Invalid::Video)?)?;
        let rows = [qos::Row {
            threshold: 0,
            mfc: 300_000,
            internal: 100_000,
            memory: 200_000,
            firmware_us: 1000,
            scenario: None,
        }];
        let references = [qos::Reference {
            key: load.key(),
            peak: 3600,
            read: 2400,
            write: 1200,
        }];
        let policy = qos::Policy::new(qos::Calibration {
            maximum: 1_000_000,
            weights: qos::Weights::UNIT,
            mixed: &rows,
            encoding: &rows,
            frequencies: &[300_000],
            kibps: [12_000, 6000],
            references: Some(&references),
        })?;
        let plan = policy.plan([load])?;
        let mut power = Performance::default();
        let mut governor = qos::Governor::new();
        let running = c.scale(&mut governor, &mut power, s, plan.vote).await?;
        println!(
            "MFC clock {running} kHz, {} blocks/s, {} read bytes/s",
            plan.blocks, plan.vote.traffic.read
        );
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
        println!(
            "MFC {:08x}, {}x{} frame, {} compressed bytes, scripted luma {luma:?}",
            version.ip,
            surface.size().width,
            surface.size().height,
            result.bytes
        );
        c.stop_queue(s).await?;
        let flushed = c.execute(s, id, Request::Flush).await?;
        assert_eq!(flushed.released, output.bit());
        s.with_device(|d, _| {
            assert_eq!(d.transfers()[0].input, b"frame");
            assert_eq!(d.failure(), None);
        });
        c.execute(s, id, Request::Close).await?;
        c.detach(id)?;
        c.flush_cache(s).await?;
        c.stop(s).await?;
        governor.stop(&mut power, s).await
    })
    .unwrap();
}

fn protected() {
    use exynos_mfc::security::{Core, Security};
    use exynos_mfc_model::MONITOR;
    use video::{Arena, Protected};

    let firmware_iova = u32::try_from(DMA_BASE.0).unwrap();
    let policy = Security {
        core: Core::First,
        firmware_iova,
    };
    let expected = exynos_mfc_model::Security {
        engine: 0,
        firmware: firmware_iova,
        metadata: false,
    };
    let s = Sim::new(
        MfcModel::new(ModelConfig {
            security: Some(expected),
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let region = |bytes: u32| {
        let d = alloc(&s, bytes as usize);
        let a = Arena::of(&d).unwrap();
        Protected::new(d, a)
    };
    let buffers = Buffers::direct(region(wire::FIRMWARE_BYTES), region(wire::SYSTEM_BYTES));
    let mut c = Controller::<_, _, 1, 4>::new_protected(s.mmio(), buffers, cfg(), policy).unwrap();
    let mut monitor = smccc_model::Conduit::new(&s, hw::Window::new(s.mmio(), MONITOR));
    s.run(c.start_protected(&s, &mut monitor)).unwrap();
    s.run(c.suspend_protected(&s, &mut monitor)).unwrap();
    s.run(c.resume_protected(&s, &mut monitor)).unwrap();
    s.run(c.stop_protected(&s, &mut monitor)).unwrap();
    assert!(c.into_protected_buffers().is_ok());
    s.with_device(|m, _| {
        assert_eq!(m.failure(), None);
        assert_eq!(m.monitor().calls().len(), 6);
        println!(
            "Protected MFC completed {} monitor operations",
            m.monitor().calls().len()
        );
    });
}
