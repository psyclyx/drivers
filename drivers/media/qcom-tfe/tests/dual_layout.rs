//! Dual route, cadence, aperture and DMA interval checks.
mod common;
use common::dual::*;
use csi2::{Bayer, Raw};
use hw::{BusAddr, dma::HostDma, testing::ZeroMmio};
use proptest::prelude::*;
use qcom_tfe::{
    Camif, Config, Format, Invalid, Layout, Pattern, Port, Sampling, Stream, Sync, Unsupported,
    dual::{
        self,
        Side::{Left, Right},
    },
};

#[test]
fn selectors_and_cadence_are_coupled() {
    let cfg = pair(Sampling::EVERY);
    for indices in [[0, 0], [1, 1], [2, 2], [0, 3], [3, 1], [255, 0]] {
        assert!(dual::Config::new(indices, cfg.left, cfg.right).is_err());
    }
    let mut bad = cfg;
    bad.right.camif.as_mut().unwrap().sync = Sync::Slave(IDS[1]);
    assert_eq!(bad.layout().unwrap_err(), Invalid::Pair.into());
    bad = cfg;
    bad.right.slots += 1;
    assert_eq!(bad.layout().unwrap_err(), Invalid::Pair.into());
    bad = cfg;
    bad.left.camif.as_mut().unwrap().lines += 1;
    assert_eq!(bad.layout().unwrap_err(), Invalid::Pair.into());
    bad = cfg;
    bad.right = pair(Sampling {
        period: 2,
        frames: 3,
        interrupts: 2,
    })
    .right;
    assert_eq!(bad.layout().unwrap_err(), Invalid::Pair.into());
    bad = cfg;
    bad.left = bad
        .left
        .output(Stream::statistics(Port::Focus, 24))
        .unwrap();
    assert_eq!(bad.layout().unwrap_err(), Invalid::Pair.into());
    bad = cfg;
    bad.left = bad
        .left
        .output(Stream::new(Port::Rdi0, Format::Plain8, 4, 1, 8))
        .unwrap();
    assert_eq!(bad.layout().unwrap_err(), Unsupported::Sync.into());
}

#[test]
fn include_all_secondary_statistics_in_the_arena_limit() {
    let cfg = pair(Sampling::EVERY);
    let single = cfg.left.layout().unwrap().bytes;
    let layout = cfg.layout().unwrap();
    let bytes = layout.bytes();
    assert_eq!(bytes, single + 4 * Layout::GRAIN);
    let mapped = |size, base| {
        dual::Controller::new(
            ZeroMmio,
            ZeroMmio,
            HostDma::new(vec![0; size], BusAddr(base)),
            &cfg,
        )
    };
    assert_eq!(mapped(single, 0).err(), Some(Invalid::Buffer.into()));
    assert_eq!(mapped(bytes - 1, 0).err(), Some(Invalid::Buffer.into()));
    let last = (1u64 << 32) - bytes as u64;
    assert!(mapped(bytes, last).is_ok());
    assert_eq!(mapped(bytes, last + 64).err(), Some(Invalid::Buffer.into()));
    assert_eq!(mapped(bytes, 1).err(), Some(Invalid::Buffer.into()));
}

fn output(width: u16, x: u16, pitch: u32, rows: u16, format: Format) -> Config {
    let mut stream = Stream::new(Port::Full, format, width, rows, pitch);
    stream.stripe = x;
    let mut cfg = Config::new(2).output(stream).unwrap();
    cfg.camif = Some(Camif::new(Pattern::Bayer(Bayer::Gbrg), rows, 31));
    cfg
}
#[test]
fn reject_reordered_overlapping_or_incompatible_destinations() {
    let fmt = Format::Mipi(Raw::Bits12);
    let l = output(32, 0, 128, 4, fmt);
    for r in [
        output(16, 0, 128, 4, fmt),
        output(16, 30, 128, 4, fmt),
        output(16, 34, 128, 4, fmt),
        output(16, 32, 128, 4, Format::Mipi(Raw::Bits10)),
        output(16, 32, 128, 5, fmt),
        output(16, 32, 136, 4, fmt),
    ] {
        assert_eq!(
            dual::Config::new(IDS, l, r).unwrap().layout().unwrap_err(),
            Invalid::Pair.into()
        );
    }
    let cfg =
        dual::Config::new(IDS, output(32, 0, 128, 4, fmt), output(16, 32, 128, 4, fmt)).unwrap();
    assert!(cfg.layout().is_ok());
}

proptest! {
    #[test]
    fn packed_images_share_one_non_overlapping_rectangle(
        left in 1u16..=1024,right in 1u16..=1024,rows in 1u16..=128,mode in 0..4u8,pad in 0..=64u32
    ) {
        let fmt=match mode{0=>Format::Mipi(Raw::Bits8),1=>Format::Mipi(Raw::Bits10),2=>Format::Mipi(Raw::Bits12),_=>Format::Plain16(Raw::Bits12)};
        let left=left*4;
        let right=right*4;
        let row=fmt.row(left+right).unwrap();
        let pitch=(row+pad).next_multiple_of(8);
        let l=output(left,0,pitch,rows,fmt);
        let r=output(right,left,pitch,rows,fmt);
        let layout=dual::Config::new(IDS,l,r).unwrap().layout().unwrap();
        let a=layout.left.plane(Port::Full).unwrap();
        let b=layout.right.plane(Port::Full).unwrap();
        prop_assert_eq!(a.offset,b.offset);
        prop_assert_eq!(a.geometry.start,0);
        prop_assert_eq!(fmt.row(b.geometry.start as u16).unwrap(),a.geometry.row);
        prop_assert_eq!(a.geometry.row+b.geometry.row,row);
        prop_assert_eq!(a.geometry.bytes,b.geometry.bytes);
        prop_assert!(a.geometry.bytes as usize<=layout.slot_bytes());
        prop_assert_eq!(layout.bytes(),layout.slot_bytes()*2);
    }

    #[test]
    fn statistics_capacities_never_alias(a in 1u32..1024,b in 1u32..1024) {
        let mut cfg=pair(Sampling::EVERY);
        cfg.left=cfg.left.output(Stream::statistics(Port::Focus,a*8)).unwrap();
        cfg.right=cfg.right.output(Stream::statistics(Port::Focus,b*8)).unwrap();
        let layout=cfg.layout().unwrap();
        let mut bytes=Vec::new();
        for (side,view) in [(Left,layout.left),(Right,layout.right)]{
            for p in view.planes(){
                if side==Right && !p.port.statistics(){continue;}
                let end=p.offset+p.geometry.bytes as usize;
                prop_assert_eq!(p.offset%64,0);
                prop_assert!(end<=layout.slot_bytes());
                bytes.push((p.offset,end));
            }
        }
        bytes.sort_unstable();
        prop_assert!(bytes.windows(2).all(|ranges|ranges[0].1<=ranges[1].0));
    }
}
