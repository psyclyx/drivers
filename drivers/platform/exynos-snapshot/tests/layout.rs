//! ABI sizes, invalid layouts and retained-policy edge cases.
use exynos_snapshot::{
    Config, Controller, Event, Format, Item, Kind, Mode, Region,
    events::{ALL, KINDS, MAX_RECORD},
    kinfo, wire,
};
use hw::{BusAddr, DmaBuffer, NopHal, dma::HostDma};
use proptest::prelude::*;

fn item(id: Item, address: u64, virt: u64, bytes: usize) -> Region<HostDma<Vec<u8>>> {
    Region {
        item: id,
        memory: HostDma::new(vec![0x71; bytes], BusAddr(address)),
        virt,
    }
}
const CFG: Config = Config {
    cpus: 8,
    mode: Mode::Full,
    events: None,
};
#[test]
fn placement_before_access() {
    let base = || item(Item::Header, 0x10000, 0x80000, wire::HEADER);
    for invalid in [
        item(Item::Header, 0x40000, 0x20000, wire::HEADER),
        item(Item::Bcm, 0x1f000, 0x60000, 4096),
        item(Item::S2d, 0x40000, 0x8f000, 4096),
        item(Item::Bcm, 0x40001, 0x70000, 4096),
        item(Item::Slc, 0xffff_f000, 0x90000, 8192),
        item(Item::PreSlc, 0x1_0000_0000, 0x90000, 4096),
        item(Item::Itmon, 0x20000, 0x40000, 4096),
        item(Item::Bcm, u64::MAX - 4095, 0x40000, 8192),
        item(Item::Bcm, 0x20000, 0x40000, 4097),
        item(Item::Quick, 0x20000, 0x40000, 4096),
        item(Item::Events, 0x20000, 0x40000, 4096),
    ] {
        let mut regions = [base(), invalid];
        assert!(Controller::new(&mut regions, CFG).is_err());
        assert_eq!(regions[0].memory.read_u32_le(wire::ENABLED), 0x7171_7171);
    }
    for cfg in [
        Config { cpus: 10, ..CFG },
        Config { cpus: 0, ..CFG },
        Config {
            mode: Mode::Quick,
            ..CFG
        },
        Config {
            events: Some(Format::ZUMA),
            ..CFG
        },
    ] {
        assert!(Controller::new(&mut [base()], cfg).is_err());
    }
    assert!(Controller::new(&mut [item(Item::Header, 0x10000, 0x80000, 4096)], CFG).is_err());
    assert!(Controller::new(&mut [item(Item::Bcm, 0x10000, 0x80000, 4096)], CFG).is_err());
}
#[test]
fn log_abi() {
    let mut last = Format::ZUMA.array(Kind::Print);
    last.offset = usize::MAX - usize::from(last.stride) + 1;
    assert_eq!(last.address(0, 0), None);
    last.stride = 0;
    assert_eq!(last.address(0, 0), None);
    // sizeof(struct dbg_snapshot_log) and sizeof each element, in DSS_LOG ID order.
    assert_eq!(Format::ZUMA.bytes(), 4_218_880);
    assert_eq!(
        KINDS.map(Kind::stride),
        [48, 24, 32, 40, 40, 40, 40, 32, 48, 40, 56, 48, 32, 144]
    );
    for (n, d, mask) in [
        (255, 6, ALL),
        (1025, 6, ALL),
        (512, 3, ALL),
        (512, 33, ALL),
        (512, 9, u16::MAX),
    ] {
        assert!(Format::new(n, d, mask).is_err());
    }
    let mut out = [0xff; MAX_RECORD];
    let ev = |delta| Event::Suspend {
        action: 1,
        device: 3,
        flag: 4,
        event: 0x1234,
        delta,
    };
    let b = ev(0xfedc_ba98_7654).encode(8, 42, &mut out).unwrap();
    assert_eq!(b.len(), 40);
    assert_eq!(&b[32..], &[8, 0, 0xdc, 0xfe, 0x54, 0x76, 0x98, 0xba]);
    assert!(ev(1 << 48).encode(8, 42, &mut out).is_err());
    let print = Event::Print {
        message: "test\0invisible",
    }
    .encode(8, 3, &mut out)
    .unwrap();
    assert_eq!(&print[12..16], b"test");
    assert!(print[16..].iter().all(|&x| x == 0));
}
#[test]
fn metadata_checksum_and_handoff() {
    let mut page = HostDma::new(vec![0x55; 4096], BusAddr(4096));
    let mut generic = [0; kinfo::GENERIC];
    let mut info = kinfo::Info {
        release: "os-6.1",
        names_len: 900,
        suspend: 0x1234,
        va_bits: 48,
        page_offset: 0x1000,
        page_end: 0x8000,
        phys_offset: 0,
        image_offset: 1024,
        frequencies: &["INT", "MIF", "DSU"],
    };
    assert!(kinfo::update(&NopHal, &mut page, &info).is_err());
    assert!(kinfo::publish(&NopHal, &mut page, &generic, &info).is_err());
    assert!(page.bytes().iter().all(|&x| x == 0x55));
    generic[0] = 1;
    generic[5] = 8;
    kinfo::publish(&NopHal, &mut page, &generic, &info).unwrap();
    let half = 2048;
    assert_eq!(page.read_u32_le(0), kinfo::MAGIC);
    assert_eq!(page.read_u32_le(4), 0x801);
    assert_eq!(page.read_u32_le(half), kinfo::MAGIC);
    assert_eq!(page.read_u64_le(half + 76), 0x1234);
    assert_eq!(page.read_u32_le(half + 376), 3);
    assert_eq!(page.read_u8(half + 380), 0x55);
    info.frequencies = &["ABC"];
    kinfo::update(&NopHal, &mut page, &info).unwrap();
    assert_eq!(
        page.read_u32_le(half + 4),
        kinfo::checksum(&page.bytes()[half + 8..half + 380])
    );
    assert_eq!(page.read_u32_le(half + 376), 1);
    assert_eq!(page.read_u32_le(half + 128), 0);
    page.write_u32_le(8, 3);
    assert!(kinfo::update(&NopHal, &mut page, &info).is_err());
    info.frequencies = &["12345678"];
    assert!(info.encode().is_err());
}
proptest! {
    #[test]
    fn contiguous_arrays(depth in 256u16..=1024,domains in 4u8..=32,mask in 0u16..=ALL){
        let f=Format::new(depth,domains,mask).unwrap();
        let mut arrays=KINDS.map(|k|f.array(k));
        arrays.sort_by_key(|a|a.offset);
        let mut offset=0;
        for a in arrays{
            prop_assert_eq!(a.offset,offset);
            prop_assert_eq!(a.address(0,0),Some(offset));
            prop_assert_eq!(a.address(a.lanes,0),None);
            prop_assert_eq!(a.address(0,a.depth),None);
            offset+=a.bytes();
            prop_assert_eq!(a.address(a.lanes-1,a.depth-1),Some(offset-usize::from(a.stride)));
        }
        prop_assert_eq!(offset,f.bytes());
    }
    #[test]
    fn suspended_interval(delta in 0u64..(1u64<<48),cpu in 0u8..9){
        let mut dst=[0;MAX_RECORD];
        let b=Event::Suspend{action:0,device:0,flag:1,event:4,delta}.encode(cpu,0,&mut dst).unwrap();
        let hi=u16::from_le_bytes(b[34..36].try_into().unwrap());
        let lo=u32::from_le_bytes(b[36..40].try_into().unwrap());
        prop_assert_eq!(u64::from(hi)<<32|u64::from(lo),delta);
    }
}
