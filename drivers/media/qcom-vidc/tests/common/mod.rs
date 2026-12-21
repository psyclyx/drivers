//! Common synthetic streams. All IOVAs are allocated by the simulator.
use hw::Mmio;
use qcom_vidc::{
    Buffers, Config, Controller, Decoder, Id, Input, Instance, Pixel, Policy, Request, Result,
    Settings, Setup, Storage, Trace, Ubwc, transport,
};
use qcom_vidc_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim, SimDma};
use vidc_hfi::{Cache, Flags, Region};
use video::{Codec, Port, Rate, Session, Size, Span, Tag};
pub(crate) const SLOTS: usize = 16;
pub(crate) type Core<'a, M, F = SimDma<Model>> = Controller<'a, M, SimDma<Model>, 2, SLOTS, F>;

pub(crate) fn fast() -> qcom_vidc::Timeouts {
    use hw::{Bound, time::us};
    qcom_vidc::Timeouts {
        bridge: us(80),
        boot: Bound::new(us(500), us(50)),
        response: Bound::new(us(1000), us(50)),
        collapse: Bound::new(us(500), us(50)),
    }
}
pub(crate) fn cfg() -> Config<'static> {
    Config {
        bridges: 2,
        timeouts: fast(),
        trace: &[Trace {
            iova: Region {
                addr: 0x2000,
                len: 4096,
            },
            physical: 0x4000,
        }],
        caches: &[Cache { id: 5, size: 1024 }, Cache { id: 2, size: 32 }],
        debug: 3,
        hardware_power: true,
        ubwc: Some(Ubwc {
            channels: Some(2),
            spread: Some(1),
            ..Ubwc::default()
        }),
        ..Config::new(Policy {
            rates: &[80_000_000, 400_000_000, 1_000_000_000],
            peak: 8_000_000_000,
        })
    }
}
pub(crate) fn world() -> Sim<Model> {
    world_with(ModelConfig::default())
}
pub(crate) fn world_with(config: ModelConfig) -> Sim<Model> {
    Sim::new(Model::new(config), DMA_BASE)
}
pub(crate) fn decoder(pixel: Pixel) -> Setup {
    let mut setup = Setup::decoder(
        if pixel.ten_bit() {
            Codec::Hevc
        } else {
            Codec::H264
        },
        Size {
            width: 128,
            height: 128,
        },
        pixel,
        Rate::new(30, 1).unwrap(),
    );
    setup.settings = Settings::Decode(Decoder {
        input_limit: 4096,
        ..Decoder::default()
    });
    setup
}
pub(crate) fn alloc(s: &Sim<Model>, n: usize) -> SimDma<Model> {
    let d = s.alloc(n, 4096);
    s.with_device(|m, _| m.map(&d));
    d
}
pub(crate) fn instance(s: &Sim<Model>, setup: Setup) -> Instance<SimDma<Model>, SLOTS> {
    let [i, o] = setup.capacities().unwrap();
    let n = if setup.secondary() {
        1024 * 1024
    } else if setup.metadata.output() {
        512 * 1024
    } else {
        256 * 1024
    };
    Instance::new(
        Storage::new(
            alloc(s, n),
            alloc(s, i as usize * usize::from(setup.input_count)),
            alloc(s, o as usize * usize::from(setup.output_count)),
        ),
        setup,
    )
    .unwrap()
}
pub(crate) fn open<'a, M: Mmio>(
    s: &Sim<Model>,
    m: M,
    scratch: &'a mut [u32],
) -> Result<Core<'a, M>> {
    Controller::new(
        m,
        Buffers {
            shared: alloc(s, transport::SHARED),
            scratch,
        },
        cfg(),
    )
}
pub(crate) fn stage<M: Mmio, F: video::Mappable>(
    s: &Sim<Model>,
    c: &mut Core<'_, M, F>,
    id: Id,
    index: u32,
) -> Request {
    let stream = c.instance(id).unwrap();
    let plan = *stream.memory().unwrap();
    let decoding = stream.setup().mode().decoding();
    let protected = stream.is_protected();
    let mut view = c.session(id).unwrap();
    let mut input = view.frames(Port::Input);
    let bytes = plan.input.bytes.next_multiple_of(4096);
    let ticket = input
        .reserve(
            Span::new(index * bytes, bytes),
            Tag::new(0x41 + index, 0x1_2233_4455 + u64::from(index)),
        )
        .unwrap();
    let offset = if decoding { 8 } else { 0 };
    let write = input.write(s, ticket, offset, b"source");
    if protected {
        assert_eq!(write, Err(video::Error::Ownership));
    } else {
        write.unwrap();
    }
    let data = if decoding {
        Span::new(offset, 6)
    } else {
        Span::prefix(bytes)
    };
    let input = Input {
        ticket,
        data,
        flags: Flags::END,
    };
    let bytes = plan.output.bytes.next_multiple_of(4096);
    let output = view
        .frames(Port::Output)
        .reserve(Span::new(index * bytes, bytes), Tag::new(0x80 + index, 0))
        .unwrap();
    Request {
        input: Some(input),
        output: Some(output),
    }
}

pub(crate) async fn bring_up<M: Mmio>(
    s: &Sim<Model>,
    c: &mut Core<'_, M>,
    p: &mut qcom_vidc_model::Power,
) -> Result<()> {
    c.start(s, p).await?;
    assert_eq!(c.wait_next(s).await?.event, qcom_vidc::Event::Version);
    assert!(c.poll(s)?.is_none());
    Ok(())
}
