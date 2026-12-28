//! Descriptor bounds and VM permissions.
use crate::{
    Arg, Request,
    memory::{Grant, scratch_bytes},
    service::ASSIGN,
};
#[kani::proof]
fn grants_are_one_hot() {
    let vmid: u8 = kani::any();
    let permissions: u8 = kani::any();
    let g = Grant { vmid, permissions };
    if let Some(bit) = g.bit() {
        assert!(vmid < 64 && permissions > 0 && permissions <= 7);
        assert_eq!(bit.count_ones(), 1);
    } else {
        assert!(vmid >= 64 || permissions == 0 || permissions > 7);
    }
}
#[kani::proof]
fn storage_bounds() {
    let owners: u64 = kani::any();
    let count = kani::any::<u8>() as usize;
    let grants = kani::any::<u8>() as usize;
    if let Some(size) = scratch_bytes(owners, count, grants) {
        assert!(size.is_multiple_of(64));
        assert!(size >= owners.count_ones() as usize * 4 + count * 16 + grants * 24);
    }
}
#[kani::proof]
#[kani::unwind(11)]
fn maximum_descriptor() {
    let a: u64 = kani::any();
    let r = Request::new(ASSIGN, [Arg::BufferValue(a); 10]);
    assert!(r.indirect());
    assert_eq!(r.words()[9], a);
    assert_eq!(r.arginfo(), 0x00ff_fffa);
}

#[kani::proof]
#[kani::unwind(5)]
fn bridge_keeps_pages_and_order() {
    use crate::{
        bridge::{Access, PAGE, Policy},
        memory::{READ, RW, Region},
    };
    let a = Access {
        vmid: kani::any(),
        permissions: READ,
    };
    let b = Access {
        vmid: kani::any(),
        permissions: RW,
    };
    let p = Policy {
        access: &[a, b],
        secure: RW,
        hypervisor: kani::any(),
    };
    let region = Region {
        base: kani::any::<u64>() & !(PAGE - 1),
        size: kani::any::<u64>() & !(PAGE - 1),
    };
    if let Ok(r) = p.create(region) {
        assert!(region.end().is_some() && a.vmid != b.vmid);
        let words = r.words();
        assert_eq!(words[0] & !(PAGE - 1), region.base);
        assert_eq!(words[0] & (PAGE - 1), 0x26);
        assert_eq!(words[1], region.base | 6);
        assert_eq!(words[2] & !(PAGE - 1), region.size);
        assert_eq!(
            words[2] & (PAGE - 1),
            if p.hypervisor { 0x41a } else { 0x400 }
        );
        assert_eq!(words[3], (u64::from(a.vmid) << 16) | u64::from(b.vmid));
    } else {
        assert!(region.end().is_none() || a.vmid == b.vmid)
    }
}

#[kani::proof]
#[kani::unwind(3)]
fn owner_mask_rejects_duplicate_vms() {
    use crate::memory::{READ, RW, owner_mask};
    let a = Grant {
        vmid: kani::any(),
        permissions: READ,
    };
    let b = Grant {
        vmid: kani::any(),
        permissions: RW,
    };
    if let Ok(mask) = owner_mask(&[a, b]) {
        assert!(a.vmid != b.vmid && a.vmid < 64 && b.vmid < 64);
        assert_eq!(mask.count_ones(), 2);
        assert_eq!(mask, (1u64 << a.vmid) | (1u64 << b.vmid));
    } else {
        assert!(a.vmid == b.vmid || a.vmid >= 64 || b.vmid >= 64)
    }
}
#[kani::proof]
fn io_requests() {
    use crate::{
        Mode,
        io::{read, write},
    };
    let address: u64 = kani::any();
    let word: u32 = kani::any();
    let r = read(address);
    assert_eq!(r.mode, Mode::Fast);
    assert_eq!(r.arginfo(), 1);
    assert_eq!(r.words()[0], address);
    let w = write(address, word);
    assert_eq!(w.mode, Mode::Fast);
    assert_eq!(w.arginfo(), 2);
    assert_eq!(w.words()[0], address);
    assert_eq!(w.words()[1], u64::from(word));
}

#[kani::proof]
#[kani::unwind(6)]
fn video_windows() {
    use crate::memory::Video;
    use hw::{BusAddr, Segment};
    let outer = Segment::new(BusAddr(kani::any()), kani::any());
    let inner = Segment::new(BusAddr(kani::any()), kani::any());
    let plan = Video::new(outer, Some(inner));
    let valid = outer.len > 0
        && inner.len > 0
        && outer.addr.0 <= inner.addr.0
        && u64::from(outer.len)
            .checked_add(outer.addr.0)
            .is_some_and(|end| {
                end <= 1u64 << 32
                    && u64::from(inner.len)
                        .checked_add(inner.addr.0)
                        .is_some_and(|n| n <= end)
            });
    assert_eq!(plan.is_ok(), valid);
    if let Ok(video) = plan {
        let req = video.request();
        assert_eq!(req.command, crate::service::VIDEO_PROTECT);
        assert_eq!(req.arginfo(), 4);
        assert_eq!(req.words()[0], outer.addr.0);
        assert_eq!(req.words()[1], u64::from(outer.len));
        assert_eq!(req.words()[2], inner.addr.0);
        assert_eq!(req.words()[3], u64::from(inner.len));
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn stream_lists() {
    use crate::display::{Device, descriptor, request};
    use hw::BusAddr;
    let rot: bool = kani::any();
    let device = if rot {
        Device::Rotator
    } else {
        Device::Display
    };
    let addr = BusAddr(kani::any());
    let capacity: usize = kani::any();
    let count: usize = kani::any();
    let vmid: u8 = kani::any();
    let result = descriptor(device, addr, capacity, count);
    let expected = count >= 1
        && count <= if rot { 1 } else { 12 }
        && count <= capacity / 4
        && addr.0 % 4 == 0
        && count as u64 <= (u64::MAX - addr.0) / 4;
    assert_eq!(result.is_ok(), expected);
    if let Ok(n) = result {
        let r = request(device, addr, n, vmid);
        assert_eq!(r.command.id(), 0x0200_0c18);
        assert_eq!(r.arginfo(), 0x84);
        assert_eq!(r.words()[0], if rot { 21 } else { 26 });
        assert_eq!(r.words()[1], addr.0);
        assert_eq!(r.words()[2], count as u64 * 4);
        assert_eq!(r.words()[3], u64::from(vmid));
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn gpu_aperture() {
    let bank: u8 = kani::any();
    let r = crate::aperture::request(bank);
    assert_eq!(r.command.id(), 0x0200_0c1b);
    assert_eq!(r.arginfo(), 4);
    assert_eq!(r.words()[0], 0xffff_0000 + u64::from(bank));
    let i: usize = kani::any();
    kani::assume(0 < i && i < r.words().len());
    assert_eq!(r.words()[i], if i < 4 { 0xffff_ffff } else { 0 });
}

#[kani::proof]
#[kani::unwind(4)]
fn gic_class() {
    let mpidr: u32 = kani::any();
    let class: u32 = kani::any();
    let r = crate::service::gic_cpu_class(mpidr, class);
    assert_eq!(r.command.id(), 0x0200_1d02);
    assert_eq!(r.mode, crate::Mode::Fast);
    assert_eq!(r.arginfo(), 2);
    assert_eq!(r.words()[0], u64::from(mpidr));
    assert_eq!(r.words()[1], u64::from(class));
}
