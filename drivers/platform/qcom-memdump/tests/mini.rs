//! ELF64 publication, validation and firmware ownership.
use hw::{BusAddr, DmaBuffer, NopHal, Segment, dma::HostDma};
use proptest::prelude::*;
use qcom_memdump::{
    Error, Fault, Invalid, Record, Slot, Unsupported,
    mini::{
        Config, Controller, Encryption, Entry, Layout, Name, State,
        wire::{self, TOC},
    },
};
use qcom_memdump_model::Model;
use sim::{DMA_BASE, Sim, SimDma};
const IDENTITY: Config<'static> = Config {
    slots: 8,
    encryption: Encryption::Required,
    table_virtual: 0x0010_0000,
    banner_virtual: 0x0011_0000,
    banner_physical: BusAddr(0x0012_0000),
    banner: "example host",
};
type Buf = HostDma<Vec<u8>>;
fn toc() -> Buf {
    let mut t = HostDma::new(vec![0; TOC], DMA_BASE);
    t.write_u32_le(0, 1);
    t.write_u32_le(4, 1);
    t
}
fn area() -> Buf {
    HostDma::new(
        vec![0; IDENTITY.layout().unwrap().bytes],
        BusAddr(0x2000_0000),
    )
}
fn binding(t: Buf, cfg: Config<'static>) -> Controller<'static, Buf, Buf> {
    Controller::new(t, area(), cfg).map_err(|e| e.0).unwrap()
}
fn entry() -> Entry {
    Entry {
        name: Name::new("testing").unwrap(),
        virtual_addr: 0x40_0000,
        payload: Segment::new(BusAddr(0x50_0000), 4096),
    }
}
#[test]
fn elf_fields() {
    let h = NopHal::new();
    let mut c = binding(toc(), IDENTITY);
    let layout = IDENTITY.layout().unwrap();
    let mut entries = [entry(); 4];
    for (i, e) in entries.iter_mut().enumerate() {
        e.name = Name::client(i as u32).unwrap();
        e.payload.addr = e.payload.addr.offset(i as u64 * 4096);
        e.virtual_addr += i as u64 * 4096;
    }
    c.publish(&h, &entries).unwrap();
    assert_eq!(c.count(), 5);
    let mut c = c.into_buffers().err().unwrap();
    assert_eq!(c.publish(&h, &[entry(); 5]), Err(Invalid::Capacity.into()));
    assert_eq!(c.count(), 5);
    c.stop(&h).unwrap();
    let (toc, b) = c.into_buffers().ok().unwrap();
    assert_eq!(toc.read_u32_le(wire::POLICY), wire::REQUIRED);
    assert_eq!(toc.read_u32_le(wire::INIT), 0);
    assert_eq!(toc.read_u64_le(wire::BASE), 0);
    let elf = layout.elf;
    assert_eq!(b.read_u64_le(24), b.bus_addr_at(elf).0);
    assert_eq!(b.read_u64_le(32), layout.header as u64);
    assert_eq!(b.read_u16_le(elf + 16), 4);
    assert_eq!(b.read_u16_le(elf + 18), 183);
    assert_eq!(b.read_u16_le(elf + 56), 5);
    assert_eq!(b.read_u16_le(elf + 60), 8);
    let off = elf + layout.banner;
    assert_eq!(
        &b.bytes()[off..off + IDENTITY.banner.len()],
        IDENTITY.banner.as_bytes()
    );
    for (i, e) in entries.iter().enumerate() {
        let sh = elf + 64 + (4 + i) * 64;
        let ph = elf + layout.programs + (1 + i) * 56;
        let name = elf + layout.strings + b.read_u32_le(sh) as usize;
        assert_eq!(
            &b.bytes()[name..name + e.name.bytes().len()],
            e.name.bytes()
        );
        assert_eq!(
            b.read_u64_le(ph + 8),
            layout.header as u64 + i as u64 * 4096
        );
        assert_eq!(b.read_u64_le(ph + 16), e.virtual_addr);
        assert_eq!(b.read_u64_le(ph + 24), e.payload.addr.0);
        assert_eq!(b.read_u64_le(sh + 16), e.virtual_addr);
        assert_eq!(b.read_u64_le(sh + 24), b.read_u64_le(ph + 8));
        assert_eq!(b.read_u64_le(sh + 32), 4096);
        assert_eq!(b.read_u32_le((i + 1) * 40 + 20), wire::VALID);
    }
}
#[test]
fn names() {
    for bad in ["", "KELF_HEADER", "123456789012", "bad\0name"] {
        assert_eq!(Name::new(bad), Err(Invalid::Name.into()));
    }
    assert_eq!(Name::client(0).unwrap().bytes(), b"KMDT0x0");
    assert_eq!(Name::client(0xa_bcde).unwrap().bytes(), b"KMDT0xABCDE");
    assert!(Name::client(0x10_0000).is_err());
    let slot = Slot {
        record: Record {
            id: 0xab,
            name: "very_long_name_a",
            bytes: 64,
        },
        offset: 0,
        payload: entry().payload,
    };
    assert_eq!(Entry::slot(slot, 0x1000).unwrap().name.bytes(), b"KMDT0xAB");
}
#[test]
fn check_policy() {
    let h = NopHal::new();
    for (offset, value, err) in [
        (0, 0, Unsupported::Service.into()),
        (0, u32::MAX, Error::Gone),
        (4, 9, Unsupported::Version(9).into()),
        (8, wire::DISABLED, Unsupported::Service.into()),
        (wire::INIT, 1, Fault::Busy.into()),
        (wire::ENABLE, wire::ENABLED, Fault::Busy.into()),
        (wire::STATUS, wire::START, Fault::Busy.into()),
        (wire::POLICY, wire::REQUIRED, Invalid::Encryption.into()),
    ] {
        let mut image = toc();
        image.write_u32_le(offset, value);
        let snapshot = image.bytes().to_vec();
        let mut c = binding(
            image,
            Config {
                encryption: Encryption::NotRequired,
                ..IDENTITY
            },
        );
        assert_eq!(c.publish(&h, &[]), Err(err));
        assert_eq!(c.into_buffers().ok().unwrap().0.bytes(), snapshot);
    }
}
#[test]
fn aliases_and_overflow() {
    let h = NopHal::new();
    let mut c = binding(toc(), IDENTITY);
    c.publish(&h, &[entry()]).unwrap();
    let one = entry();
    for p in [
        DMA_BASE,
        IDENTITY.banner_physical,
        area().bus_addr(),
        BusAddr(u64::MAX - 4095),
        BusAddr(0),
    ] {
        assert!(
            c.publish(
                &h,
                &[Entry {
                    payload: Segment::new(p, 4096),
                    ..one
                }]
            )
            .is_err()
        );
    }
    assert_eq!(
        c.publish(
            &h,
            &[
                one,
                Entry {
                    payload: Segment::new(BusAddr(0x4000_0000), 4096),
                    ..one
                }
            ]
        ),
        Err(Invalid::Overlap.into())
    );
    assert_eq!(
        c.publish(
            &h,
            &[
                one,
                Entry {
                    name: Name::new("new").unwrap(),
                    ..one
                }
            ]
        ),
        Err(Invalid::Overlap.into())
    );
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.count(), 2);
    c.stop(&h).unwrap();
    let (_, bytes) = c.into_buffers().ok().unwrap();
    assert_eq!(&bytes.bytes()[40..47], b"testing");
    assert!(Controller::new(toc(), HostDma::new([0; 16], BusAddr(0x1000)), IDENTITY).is_err());
}
fn live(s: &Sim<Model>) -> Controller<'static, SimDma<Model>, SimDma<Model>> {
    let mut t = s.alloc(TOC, 8);
    t.write_u32_le(0, 1);
    t.write_u32_le(4, 1);
    let mut c = Controller::new(t, s.alloc(IDENTITY.layout().unwrap().bytes, 64), IDENTITY)
        .map_err(|e| e.0)
        .unwrap();
    c.publish(s, &[entry()]).unwrap();
    c
}
#[test]
fn do_not_replace_a_live_capture() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = live(&s);
    s.with_bus(|b| b.write_u32_le(DMA_BASE.offset(wire::STATUS as u64), wire::START));
    assert_eq!(c.publish(&s, &[]), Err(Fault::Busy.into()));
    assert_eq!(c.stop(&s), Err(Fault::Busy.into()));
    s.with_bus(|b| {
        b.write_u32_le(DMA_BASE.offset(wire::STATUS as u64), wire::DONE);
        b.write_u64_le(DMA_BASE.offset(wire::BASE as u64), 0x1000);
    });
    assert_eq!(c.stop(&s), Err(Fault::Changed.into()));
    c.after_reset(&s);
    assert!(c.into_buffers().is_ok());
}
proptest! {
    #[test]
    fn sections_fit(slots in any::<u16>(),len in 0usize..1_200_000){
        if let Ok(l)=Layout::new(slots,len){
            prop_assert_eq!(l.capacity+4,usize::from(slots));
            prop_assert!(l.programs>=64+(l.capacity+4)*64);
            prop_assert!(l.strings>=l.programs+(l.capacity+1)*56);
            prop_assert!(l.banner>=l.strings+38+l.capacity*12);
            prop_assert!(l.header>l.banner+len);
            prop_assert_eq!(l.header%4,0);
        }
    }
}
