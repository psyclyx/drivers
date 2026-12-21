//! Route selection, format packing and channel masks.
use csi2::{DataType, Lanes, Link, PacketId, Phy, Raw};
use exynos_csis::{
    Config, Decompress, Interleave, Invalid, Irq, Parallel, Pixels, Receiver, Revision, Stream,
    Summary, Unsupported, regs,
};
use proptest::prelude::*;
fn config() -> Config {
    Config::new(
        Revision::V54,
        Link::new(Lanes::new(Phy::Dphy, &[0, 1]).unwrap(), 90_000_000).unwrap(),
    )
}
fn stream(vc: u8, dt: DataType) -> Stream {
    Stream::new(PacketId::new(vc, dt).unwrap(), 20, 10)
}
#[test]
fn reject_aliases_under_each_interleave_mode() {
    let first = stream(2, DataType::RGB888);
    for (mode, second, conflict) in [
        (Interleave::Both, first, true),
        (Interleave::Both, stream(2, DataType::EMBEDDED8), false),
        (
            Interleave::VirtualChannel,
            stream(2, DataType::EMBEDDED8),
            true,
        ),
        (Interleave::DataType, stream(3, DataType::RGB888), true),
        (Interleave::DataType, stream(2, DataType::EMBEDDED8), false),
        (
            Interleave::ChannelZero,
            stream(2, DataType::EMBEDDED8),
            true,
        ),
    ] {
        let mut c = config()
            .output(0, first)
            .unwrap()
            .output(5, second)
            .unwrap();
        c.interleave = mode;
        assert_eq!(c.plan().is_err(), conflict);
        if conflict {
            assert_eq!(c.plan(), Err(Invalid::Ambiguous(5).into()));
        }
    }
    let mut c = config().output(1, first).unwrap();
    c.interleave = Interleave::ChannelZero;
    assert_eq!(c.plan(), Err(Invalid::Routes.into()));
}
#[test]
fn decompression_predictor_and_rgb_fields() {
    for (bits, pred, field) in [
        (Raw::Bits6, Decompress::Advanced, 3),
        (Raw::Bits7, Decompress::Simple, 1),
        (Raw::Bits8, Decompress::Simple, 1),
        (Raw::Bits10, Decompress::Advanced, 3),
    ] {
        let s = Stream {
            decompress: pred,
            ..stream(3, bits.dt())
        };
        let w = s.words(Revision::V54).unwrap();
        assert_eq!((w.format >> 8) & 3, field);
        assert_eq!(w.sync, 7 << 18);
    }
    let mut s = stream(1, DataType::RGB565);
    s.swap_rgb = true;
    s.parallel = Parallel::Bits32;
    assert_eq!(s.words(Revision::V80).unwrap().format, 0x0001_7488);
    s.pixels = Some(Pixels::Eight);
    assert_eq!(s.words(Revision::V54), Err(Unsupported::Pixels.into()));
    s.decompress = Decompress::Advanced;
    assert_eq!(
        s.words(Revision::V80),
        Err(Unsupported::Format(0x22).into())
    );
}
#[test]
fn reject_channels_and_dimensions_without_truncation() {
    let mut s = stream(1, DataType::RGB888);
    s.line = Some(11);
    assert_eq!(s.words(Revision::V80), Err(Invalid::Geometry.into()));
    s.height = 0;
    assert_eq!(s.words(Revision::V54), Err(Invalid::Geometry.into()));
    assert!(matches!(
        config().output(6, s),
        Err(exynos_csis::Error::Invalid(Invalid::Channel(6)))
    ));
    assert_eq!(config().plan(), Err(Invalid::Routes.into()));
    let mut c = config();
    c.link = Link::new(Lanes::new(Phy::Dphy, &[1, 0]).unwrap(), 100_000_000).unwrap();
    assert_eq!(
        c.output(0, stream(1, DataType::EMBEDDED8)).unwrap().plan(),
        Err(Invalid::Lanes.into())
    );
}
proptest! {
    #[test]
    fn wire_format_fields(vc in 0u8..32,dt in 0u8..64,width in 1u16..=u16::MAX,height in 1u16..=u16::MAX){
        let id=PacketId::new(vc,DataType::new(dt).unwrap()).unwrap();
        let s=Stream::new(id,width,height);
        if let Ok(w)=s.words(Revision::V80){
            prop_assert_eq!(w.size&65535,u32::from(width));
            prop_assert_eq!(w.size>>16,u32::from(height));
            prop_assert_eq!((w.format>>2)&63,u32::from(dt));
            prop_assert_eq!(w.format>>16,u32::from(vc));
            prop_assert_eq!(w.format&!regs::FILTER,0);
            prop_assert!(!id.dt().short());
        }
    }
    #[test]
    fn coalescing_preserves_errors_and_output_bits(a in any::<u32>(),b in any::<u32>()){
        let mut first=Irq{receiver:Receiver(a),start:a,end:b,..Irq::default()};
        let second=Irq{summary:Summary(b),start:b,end:a,..Irq::default()};
        first.merge(second);
        prop_assert_eq!(first.start,a|b);
        prop_assert_eq!(first.end,a|b);
        prop_assert_eq!(first.has_errors(),a!=0||b&0x78!=0);
        prop_assert_eq!(first.receiver.sot(),((a>>16)&15) as u8);
    }
}
