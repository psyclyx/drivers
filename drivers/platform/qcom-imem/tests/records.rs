//! Every record at its place in the memory of the SM8850.
use core::num::NonZeroU32;
use hw::{Kind, mmio::Window};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_imem::{
    Error, Fault, Invalid,
    boot::{Span, Stats},
    download::{Dump, Target},
    kernel::Slide,
    regs,
    remote::{modem_partitions, partition, timeouts_disabled},
    usb::{self, Identity},
};
use qcom_imem_model::{DUMP_MODE, Model, Monitor, node};
use scm::memory::Region;
use sim::{DMA_BASE, Sim, SimMmio};

fn world() -> Sim<Model> {
    Sim::new(Model::default(), DMA_BASE)
}
fn at(s: &Sim<Model>, n: (usize, usize)) -> Window<SimMmio<Model>> {
    Window::new(s.mmio(), n.0)
}
fn words(s: &Sim<Model>, n: (usize, usize)) -> Vec<u32> {
    s.with_device(|m, _| m.node(n).to_vec())
}
#[test]
fn download_target() {
    let s = world();
    let m = at(&s, node::DOWNLOAD);
    assert_eq!(Target::load(&m, 4), Ok(Target::Usb));
    Target::Storage.store(&m, 4).unwrap();
    assert_eq!(s.with_device(|m, _| m.words[7]), 2);
    assert_eq!(Target::load(&m, 4), Ok(Target::Storage));
    assert_eq!(Target::load(&m, 3), Err(Invalid::Window.into()));
    s.with_device(|m, _| m.words[7] = 1);
    assert_eq!(Target::load(&m, 4), Err(Fault::Target(1).into()));
    s.with_device(|m, _| m.stuck = Some(0x1c));
    assert_eq!(Target::Usb.store(&m, 4), Err(Fault::Write(0).into()));
}
#[test]
fn dump_mode() {
    let s = world();
    let mut fw = Monitor::default();
    for (mode, word) in [
        (Dump::Full, 0x10),
        (Dump::Mini, 0x20),
        (Dump::Both, 0x30),
        (Dump::None, 0),
    ] {
        s.run(mode.store(&s, &mut fw, DUMP_MODE)).unwrap();
        assert_eq!(fw.mode, word);
        assert_eq!(s.run(Dump::load(&s, &mut fw, DUMP_MODE)), Ok(mode));
    }
    // The emergency mode is nothing to dump.
    fw.mode = 1;
    let r = s.run(Dump::load(&s, &mut fw, DUMP_MODE));
    assert_eq!(r, Err(Fault::Mode(1).into()));
    // A lost reply leaves the register changed. Setting it again is safe.
    for (kind, want) in [
        (Kind::Timeout, Fault::Monitor(Kind::Timeout).into()),
        (Kind::Gone, Error::Gone),
    ] {
        for done in [false, true] {
            fw.fail = Some((kind, done));
            let r = s.run(Dump::Full.store(&s, &mut fw, DUMP_MODE));
            assert_eq!(r, Err(want));
            s.run(Dump::None.store(&s, &mut fw, DUMP_MODE)).unwrap();
            assert_eq!(fw.mode, 0);
        }
    }
    fw.hang = true;
    let dropped = s.run_within(hw::time::ms(1), Dump::Full.store(&s, &mut fw, DUMP_MODE));
    assert_eq!((dropped, fw.mode), (None, 0x10));
    s.run(Dump::None.store(&s, &mut fw, DUMP_MODE)).unwrap();
    assert_eq!(fw.mode, 0);
    let nop = hw::NopHal::new();
    let f = Dump::Full.store(&nop, &mut fw, DUMP_MODE);
    hw::testing::assert_send(&f);
    println!("store {}", size_of_val(&f));
    drop(f);
    let f = Dump::load(&nop, &mut fw, DUMP_MODE);
    hw::testing::assert_send(&f);
    println!("load {}", size_of_val(&f));
}
#[test]
fn kernel_slide() {
    let s = world();
    assert_eq!(
        Slide::new(at(&s, node::KASLR), 11).err(),
        Some(Invalid::Window.into())
    );
    let k = Slide::new(at(&s, node::KASLR), 12).unwrap();
    assert_eq!(k.load(), Ok(None));
    for offset in [0x12_3456_0000, u64::MAX, 0] {
        k.publish(&s, offset).unwrap();
        assert_eq!(
            words(&s, node::KASLR),
            [0xdead_4ead, offset as u32, (offset >> 32) as u32]
        );
        assert_eq!(k.load(), Ok(Some(offset)));
    }
    k.retract(&s).unwrap();
    assert_eq!(k.load(), Ok(None));
}
#[test]
fn boot_times() {
    let s = world();
    s.with_device(|m, _| {
        m.node(node::BOOT)
            .copy_from_slice(&[1, 2, u32::MAX, 31, 5, 6, 7, u32::MAX]);
    });
    let m = at(&s, node::BOOT);
    let t = Stats::load(&m, 32).unwrap();
    assert_eq!(t.bootloader, Span { start: 1, end: 2 });
    assert_eq!(t.boot.ticks(), 32);
    assert_eq!(t.boot.micros(NonZeroU32::new(32_000).unwrap()), 1000);
    assert_eq!((t.vendor_boot.start, t.init_boot.start), (5, 7));
    assert_eq!(Stats::load(&m, 31), Err(Invalid::Window.into()));
}
#[test]
fn remote_processors() {
    let s = world();
    let m = at(&s, node::PIL);
    assert_eq!(timeouts_disabled(&m, 4), Ok(false));
    s.with_device(|m, _| m.words[0x6dc / 4] = 0x5344_4247);
    assert_eq!(timeouts_disabled(&m, 4), Ok(true));
    let m = at(&s, node::MODEM);
    assert_eq!(modem_partitions(&m, 16), Ok([None; 4]));
    s.with_device(|m, _| {
        // Good, no size, no address, beyond 4 GiB.
        m.node(node::MODEM)
            .copy_from_slice(&[0x0400_c000, 0xc000, 0x0400_0000, 0x0002_ffff]);
    });
    let good = Region {
        base: 0xc000_0000,
        size: 0x0400_0000,
    };
    assert_eq!(modem_partitions(&m, 16), Ok([Some(good), None, None, None]));
    assert_eq!(modem_partitions(&m, 4), Ok([Some(good), None, None, None]));
    for bytes in [0, 6, 20] {
        assert_eq!(modem_partitions(&m, bytes), Err(Invalid::Window.into()));
    }
    assert!(partition(0x0001_ffff).is_some());
}
#[test]
fn usb_identity() {
    let s = world();
    let m = at(&s, node::USB);
    let id = Identity::new(0x901d, b"0a1b2c3d").unwrap();
    id.store(&m, &s, node::USB.1).unwrap();
    let w = words(&s, node::USB);
    assert_eq!(w[0], 0x901d);
    assert_eq!(w[1..4], [0x6231_6130, 0x6433_6332, 0]);
    assert_eq!(w[33..35], [0x7143_2909, 0x6194_5374]);
    usb::clear(&m, &s, node::USB.1).unwrap();
    assert_eq!(words(&s, node::USB)[33..35], [0, 0]);
    assert_eq!(id.store(&m, &s, 0x8b), Err(Invalid::Window.into()));
    for bad in [&b""[..], b"a b", b"a\0", &[b'x'; 128]] {
        assert_eq!(Identity::new(1, bad), Err(Invalid::Serial.into()));
    }
    assert!(Identity::new(1, &[b'x'; 127]).is_ok());
}
/// One use of every record.
fn cycle(plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = world();
    let m = |n: (usize, usize)| Window::new(Faulty::new(s.mmio(), plan), n.0);
    let r = (|| {
        Target::Storage.store(&m(node::DOWNLOAD), 4)?;
        Target::load(&m(node::DOWNLOAD), 4)?;
        let k = Slide::new(m(node::KASLR), 12)?;
        k.publish(&s, 0x1000)?;
        k.load()?;
        Stats::load(&m(node::BOOT), 32)?;
        timeouts_disabled(&m(node::PIL), 4)?;
        modem_partitions(&m(node::MODEM), 16)?;
        Identity::new(1, b"serial")?.store(&m(node::USB), &s, 0xc8)
    })();
    (s, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, r) = cycle(&plan);
    r.unwrap();
    let trace = s.records();
    for map in [
        regs::DOWNLOAD,
        regs::KASLR,
        regs::BOOT,
        regs::PIL,
        regs::MODEM,
        regs::USB,
    ] {
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    println!("{} accesses", plan.accesses());
    for k in 0..plan.accesses() {
        assert_eq!(cycle(&Removal::after(k)).1, Err(Error::Gone), "k={k}");
    }
}
#[test]
fn values_come_before_their_magic() {
    // Alone in the window, so that the map fits the trace.
    let s = world();
    Slide::new(s.mmio(), 12).unwrap().publish(&s, 5).unwrap();
    assert_eq!(audit::fences(&s.records(), regs::KASLR).count(), 0);
    s.clear_trace();
    let id = Identity::new(1, b"serial").unwrap();
    id.store(&s.mmio(), &s, 0xc8).unwrap();
    assert_eq!(audit::fences(&s.records(), regs::USB).count(), 0);
    // Losing the write of the serial number leaves the record invalid.
    s.with_device(|m, _| m.stuck = Some(8));
    let id = Identity::new(1, b"other-serial").unwrap();
    assert_eq!(id.store(&s.mmio(), &s, 0xc8), Err(Fault::Write(8).into()));
    s.with_device(|m, _| assert_eq!(m.words[33..35], [0, 0]));
}
proptest! {
    #[test]
    fn serial_numbers(serial in "[!-~]{1,127}", product in any::<u16>()) {
        let s = world();
        let id = Identity::new(product, serial.as_bytes()).unwrap();
        id.store(&s.mmio(), &s, 0xc8).unwrap();
        let bytes: Vec<u8> = s.with_device(|m, _| {
            m.words[1..33].iter().flat_map(|w| w.to_le_bytes()).collect()
        });
        prop_assert_eq!(&bytes[..serial.len()], serial.as_bytes());
        prop_assert!(bytes[serial.len()..].iter().all(|b| *b == 0));
    }
}
