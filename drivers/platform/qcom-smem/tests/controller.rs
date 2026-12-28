//! Heap publication, lock races and failure recovery.
mod common;
use common::{LEN, fast, map, partitions, world, world_with};
use hw::{DmaBuffer, dma::HostDma};
use proptest::prelude::*;
use qcom_smem::{Controller, Error, Fault, Invalid, State, Target, Unsupported, Version, Wait};
use qcom_smem_model::{Fault as Injection, ModelConfig, firmware};
use sim::DMA_BASE;

#[test]
fn bootloader_items_and_two_sided_heap() {
    let (s, mut c) = world();
    let offsets = partitions(&s);
    let peer = Target::Private(2);
    let (forward, reverse) = map(&s, |b| {
        let one = firmware::uncached(b, offsets[1], 80, b"123456789", 16);
        let two = firmware::cached(b, offsets[1], 81, b"firmware");
        firmware::cached(b, offsets[1], 82, &[4; 101]);
        (one, two)
    });
    let info = s.run(c.start(&s)).unwrap();
    assert_eq!(info.items, 650);
    assert_eq!(info.private, 0x24);
    assert_eq!(info.version, Version::Partition);
    let a = s.run(c.get(&s, peer, 80)).unwrap().unwrap();
    let cached = s.run(c.get(&s, peer, 81)).unwrap().unwrap();
    assert_eq!(a.len(), 9);
    assert_eq!(a.offset(), forward);
    assert_eq!(a.bus_addr(), DMA_BASE.offset(forward as u64));
    assert!(cached.cached() && !a.cached() && !cached.overlaps(a));
    assert_eq!(cached.offset(), reverse);
    assert_eq!(
        s.run(c.allocate(&s, peer, 81, 8)),
        Err(Error::Invalid(Invalid::Exists))
    );
    let mut contents = [0; 8];
    let view = c.view(cached).unwrap();
    view.sync_for_cpu(0, 8);
    view.read_bytes(0, &mut contents);
    assert_eq!(&contents, b"firmware");
    let before = s.run(c.free_space(&s, peer)).unwrap();
    let item = s.run(c.allocate(&s, peer, 566, 11)).unwrap();
    assert_eq!(s.run(c.free_space(&s, peer)).unwrap(), before - 32);
    assert_eq!(item.len(), 11);
    assert_eq!(item.offset(), forward + 32);
    {
        let mut bytes = c.view(item).unwrap();
        bytes.write_bytes(0, b"new message");
        bytes.sync_for_device(0, 11);
    }
    assert_eq!(s.run(c.ensure(&s, peer, 566, 11)).unwrap(), item);
    assert_eq!(
        s.run(c.ensure(&s, peer, 566, 12)),
        Err(Error::Device(Fault::Size))
    );
    map(&s, |b| {
        let entries = firmware::unpack(b, offsets[1]);
        assert_eq!(
            entries,
            [(80, b"123456789".as_slice()), (566, b"new message")]
        );
    });
    assert_eq!(s.run(c.get(&s, Target::Global, 566)), Ok(None));
    assert_eq!(s.run(c.get(&s, Target::Remote(5), 566)), Ok(None));
    assert_eq!(s.with_device(|m, _| m.owner), 0);
    c.stop(&s);
    assert_eq!(c.state(), State::Stopped);
    assert!(c.view(item).is_err());
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.run(c.get(&s, peer, 566)), Ok(Some(item)));
}
#[test]
fn fallback_and_private_routing() {
    let (s, mut c) = world();
    partitions(&s);
    s.run(c.start(&s)).unwrap();
    let item = s.run(c.ensure(&s, Target::Remote(1), 9, 61)).unwrap();
    assert_eq!(s.run(c.get(&s, Target::Global, 9)), Ok(Some(item)));
    assert_eq!(
        s.run(c.get(&s, Target::Private(1), 9)),
        Err(Error::Invalid(Invalid::Host))
    );
    assert_eq!(
        s.run(c.get(&s, Target::Remote(30), 9)),
        Err(Error::Invalid(Invalid::Host))
    );
    for (id, n, e) in [
        (7, 1, Invalid::Item),
        (650, 8, Invalid::Item),
        (20, usize::MAX, Invalid::Size),
        (20, LEN, Invalid::Space),
        (20, 0, Invalid::Size),
    ] {
        assert_eq!(
            s.run(c.allocate(&s, Target::Global, id, n)),
            Err(Error::Invalid(e))
        );
        assert_eq!(s.with_device(|m, _| m.owner), 0);
    }
    assert_eq!(s.run(c.get(&s, Target::Global, 20)), Ok(None));
    let mut other = HostDma::new([0u8; 512], hw::BusAddr(5));
    assert!(matches!(
        item.view(&mut other),
        Err(Error::Invalid(Invalid::Mapping))
    ));
}
#[test]
fn legacy_publication_and_aux_base() {
    let (s, mut c) = world();
    map(&s, firmware::legacy);
    let info = s.run(c.start(&s)).unwrap();
    assert_eq!(info.version, Version::Heap);
    let global = Target::Global;
    let item = s.run(c.ensure(&s, global, 473, 17)).unwrap();
    assert_eq!((item.len(), item.offset()), (24, 8400));
    assert_eq!(s.run(c.ensure(&s, global, 473, 17)), Ok(item));
    assert_eq!(s.run(c.free_space(&s, global)), Ok(LEN - 8424));
    map(&s, |b| {
        let entry = 208 + 16 * 473;
        assert_eq!(&b[entry..entry + 4], &1u32.to_le_bytes());
        b[entry + 12..entry + 16].copy_from_slice(&0x3440_0003u32.to_le_bytes());
    });
    assert_eq!(
        s.run(c.get(&s, global, 473)),
        Err(Error::Unsupported(Unsupported::Auxiliary(0x3440_0000)))
    );
}
#[test]
fn malformed_boot_directory_and_free_offsets() {
    let table = LEN - 4096;
    for (i, value, err) in [
        (192, 0, Fault::Uninitialized),
        (table, 0, Fault::Directory),
        (table + 8, 96, Fault::Directory),
        (table + 36, u32::MAX - 3, Fault::Directory),
        (table + 48, 17, Fault::Directory),
        (4096, 0, Fault::Partition),
        (4096 + 12, 12, Fault::Partition),
        (4096 + 16, 24, Fault::Partition),
    ] {
        let (s, mut c) = world();
        partitions(&s);
        map(&s, |b| b[i..i + 4].copy_from_slice(&value.to_le_bytes()));
        assert_eq!(s.run(c.start(&s)), Err(Error::Device(err)));
        assert_eq!(s.with_device(|m, _| m.owner), 0);
    }
    let (s, mut c) = world();
    map(&s, |b| firmware::partitioned(b, &[1, 1], 512));
    assert_eq!(s.run(c.start(&s)), Err(Error::Device(Fault::Directory)));
}
#[test]
fn corrupt_private_entry_does_not_get_overwritten() {
    for (i, v, err) in [
        (0, 0, Fault::Canary),
        (4, u32::MAX, Fault::Entry),
        (8, 16, Fault::Entry),
    ] {
        let (s, mut c) = world();
        let p = partitions(&s)[1];
        map(&s, |b| {
            firmware::uncached(b, p, 10, b"data", 0);
            b[p + 32 + i..p + 36 + i].copy_from_slice(&v.to_le_bytes());
        });
        let before = map(&s, |b| b.to_vec());
        s.run(c.start(&s)).unwrap();
        assert_eq!(
            s.run(c.allocate(&s, Target::Private(2), 20, 8)),
            Err(Error::Device(err))
        );
        map(&s, |b| assert_eq!(b, before));
    }
}
#[test]
fn contention_loss_and_recovery() {
    let (s, mut c) = world_with(ModelConfig {
        owner: 6,
        busy_reads: 0,
    });
    partitions(&s);
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Mutex,
            ..
        })
    ));
    s.with_device(|m, _| {
        assert_eq!(m.releases, 0);
        m.owner = 0;
        m.inject(Injection::Race(3));
    });
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Lost(7)));
    assert_eq!(
        s.run(c.get(&s, Target::Global, 53)),
        Err(Error::Device(Fault::Ownership(7)))
    );
    assert_eq!(s.with_device(|m, _| (m.owner, m.releases)), (7, 1));
}
#[test]
fn futures() {
    let h = hw::NopHal;
    let mut c = Controller::new(
        hw::testing::ZeroMmio,
        HostDma::new([0; LEN], DMA_BASE),
        fast(),
    )
    .unwrap();
    let host = Target::Global;
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.allocate(&h, host, 9, 32);
        hw::testing::assert_send(&f);
        println!("allocate {}", size_of_val(&f));
    }
    {
        let f = c.get(&h, host, 9);
        hw::testing::assert_send(&f);
        println!("get {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn allocation_deltas_match_eight_byte_packing(sizes in prop::collection::vec(1usize..140,1..12)){
let (s,mut c)=world();
let p=partitions(&s)[0];
s.run(c.start(&s)).unwrap();
let mut addr=p+32;
for (i,len) in sizes.iter().copied().enumerate(){
let id=12+i as u16;
let item=s.run(c.ensure(&s,Target::Global,id,len)).unwrap();
prop_assert_eq!(item.offset(),addr+16);prop_assert_eq!(item.len(),len);
addr+=16+len.div_ceil(8)*8;
prop_assert_eq!(s.run(c.get(&s,Target::Global,id)),Ok(Some(item)));
}
let peer=map(&s,|b|firmware::unpack(b,p).iter().map(|(_,bytes)|bytes.len()).collect::<Vec<_>>());
prop_assert_eq!(peer,sizes);
}
#[test]
fn peer_padding_is_skipped(size in 1usize..192,pad in 0u16..16){
let (s,mut c)=world();
let p=partitions(&s)[2];
let data=map(&s,|b|firmware::uncached(b,p,8,&vec![5;size],pad*8));
s.run(c.start(&s)).unwrap();
let item=s.run(c.get(&s,Target::Private(5),8)).unwrap().unwrap();
prop_assert_eq!(item.offset(),data);
prop_assert_eq!(item.len(),size);
}
}
/// SM8850 has partitions for the SoCCP and DCP above the 16th host.
#[test]
fn high_hosts_and_a_crashed_lock_owner() {
    let (s, mut c) = world();
    map(&s, |b| firmware::partitioned(b, &[2, 19, 22], 1024));
    let info = s.run(c.start(&s)).unwrap();
    assert_eq!(info.private, 1 << 2 | 1 << 19 | 1 << 22);
    let item = s
        .run(c.allocate(&s, Target::Private(19), 617, 340))
        .unwrap();
    assert_eq!(s.run(c.get(&s, Target::Private(22), 617)), Ok(None));
    // Another owner keeps it, and so does the local processor.
    s.with_device(|m, _| m.owner = 20);
    assert_eq!(c.bust(&s, 22), Ok(false));
    assert_eq!(c.bust(&s, 0), Err(Error::Invalid(Invalid::Host)));
    assert_eq!(c.bust(&s, 30), Err(Error::Invalid(Invalid::Host)));
    assert_eq!(s.with_device(|m, _| m.owner), 20);
    assert_eq!(c.bust(&s, 19), Ok(true));
    assert_eq!(s.run(c.get(&s, Target::Remote(19), 617)), Ok(Some(item)));
}
