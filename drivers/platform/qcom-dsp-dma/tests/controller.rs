//! DMA ownership, tag rules, domain fault and invalidation recovery.
use fastrpc::Space as Rpc;
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, time::ms};
use iommu::{Access, Domain, PageSizes, Prot};
use iommu_model::{Channel, Space};
use proptest::prelude::*;
use qcom_dsp_dma::{Controller, Error, Fault, Invalid, Request, Slot, State, Window};
use qcom_dsp_dma_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};

fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn window() -> Window {
    Window::audio(0x1000, 0x8000, 0x1123, 0x3f).unwrap()
}
fn request() -> Request<'static> {
    Request::contiguous(0x1000, Prot::RW | Prot::CACHE)
}

#[test]
fn window_edges_are_checked_before_tagging() {
    assert!(Window::audio(0, 0, 1, 7).is_err());
    assert!(Window::audio(4096, 1 << 32, 1, 7).is_err());
    assert!(Window::audio(0, 1 << 32, u32::MAX, u32::MAX).is_err());
    let last = Window::audio(0xffff_f000, 4096, 0xffff_fffe, u32::MAX).unwrap();
    assert_eq!(last.end(), 1 << 32);
    assert_eq!(
        last.address(0xffff_ffff, 1).unwrap().0,
        u64::MAX - (1 << 32)
    );
    assert!(last.address(0xffff_ffff, 2).is_err());
    assert!(last.address(0xffff_f000, 0).is_err());
    assert!(last.address(0xffff_efff, 4096).is_err());
    assert!(window().address(0x9000, 1).is_err());
    assert!(window().address(0x8fff, 2).is_err());
}
#[test]
fn domain_geometry_and_slots() {
    let h = sim();
    for (page, bits) in [
        (PageSizes::default(), 32),
        (PageSizes(2048), 32),
        (PageSizes(8192), 32),
        (PageSizes::SZ_4K, 15),
    ] {
        let mut domain = Space::new(page, bits, false);
        let mut channel = Channel::default();
        let mut slots = [Slot::<HostDma<[u8; 4096]>>::EMPTY];
        assert_eq!(
            Controller::new(&mut slots, &mut domain, &mut channel, window()).err(),
            Some(Error::Invalid(Invalid::Window))
        );
    }
    let mut domain = Space::default();
    let mut channel = Channel::default();
    let mut empty: [Slot<'_, HostDma<[u8; 4096]>>; 0] = [];
    assert_eq!(
        Controller::new(&mut empty, &mut domain, &mut channel, window()).err(),
        Some(Error::Invalid(Invalid::Slots))
    );
    let mut slots = [Slot::EMPTY];
    let mut c = Controller::new(&mut slots, &mut domain, &mut channel, window()).unwrap();
    assert_eq!(c.state(), State::Attached);
    let buffer = h.alloc(4096, 4096);
    let (e, buffer) = c.reserve(request(), buffer).err().unwrap();
    assert_eq!(e, Error::Invalid(Invalid::State));
    c.start(&h).unwrap();
    assert!(c.start(&h).is_err());
    let first = c.reserve(request(), buffer).ok().unwrap();
    assert_eq!(first.index(), 0);
    assert!(c.stop(&h).is_err());
    let second = Request::contiguous(0x2000, Prot::READ);
    let (e, ret) = c.reserve(second, h.alloc(4096, 4096)).err().unwrap();
    assert_eq!(e, Error::Invalid(Invalid::Slots));
    assert_eq!(ret.len(), 4096);
    assert!(c.port(first).is_err());
    assert!(h.run(c.unmap(&h, first)).is_err());
    let old = c.take(first).unwrap();
    c.stop(&h).unwrap();
    c.start(&h).unwrap();
    let next = c.reserve(second, old).ok().unwrap();
    assert_ne!(next, first);
    assert_eq!(c.take(first).err(), Some(Error::Invalid(Invalid::Ticket)));
    c.take(next).unwrap();
    c.stop(&h).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn malformed_or_aliasing_buffers_rejected_without_page_edits() {
    let h = sim();
    let mut domain = Space::default();
    let mut channel = Channel::default();
    let mut slots = [const { Slot::EMPTY }; 2];
    let mut c = Controller::new(&mut slots, &mut domain, &mut channel, window()).unwrap();
    c.start(&h).unwrap();
    let first = c.reserve(request(), h.alloc(8192, 4096)).ok().unwrap();
    for (iova, len, p, why) in [
        (4096, 4096, Prot::READ, Invalid::Alias),
        (8192, 8192, Prot::RW, Invalid::Alias),
        (1, 4096, Prot::READ, Invalid::Pages),
        (16384, 4095, Prot::RW, Invalid::Pages),
        (16384, 0, Prot::RW, Invalid::Pages),
        (0x8000, 8192, Prot::RW, Invalid::Window),
        (0x3000, 4096, Prot::CACHE, Invalid::Permission),
        (0x3000, 4096, Prot::RW | Prot::MMIO, Invalid::Permission),
        (0x3000, 4096, Prot(u32::MAX), Invalid::Permission),
    ] {
        let result = c.reserve(Request::contiguous(iova, p), h.alloc(len, 4096));
        assert_eq!(result.err().unwrap().0, Error::Invalid(why));
    }
    assert_eq!(c.domain().maps.len(), 0);
    c.take(first).unwrap();
}
#[test]
fn simultaneous_views_and_remote_dma() {
    let h = sim();
    let mut d = Space::default();
    let mut flush = Channel::default();
    let mut slots = [const { Slot::EMPTY }; 2];
    let mut c = Controller::new(&mut slots, &mut d, &mut flush, window()).unwrap();
    c.start(&h).unwrap();
    let peer = Model::new(window());
    let mut data = h.alloc(4096, 4096);
    let pa = data.bus_addr();
    data.write_u32_le(12, 0xabcd);
    let tx = c.reserve(request(), data).ok().unwrap();
    let rx = c
        .reserve(Request::contiguous(0x2000, Prot::READ), h.alloc(4096, 4096))
        .ok()
        .unwrap();
    let mapped = h.run(c.map(&h, tx)).unwrap();
    assert_eq!(mapped.permissions, Prot::RW | Prot::CACHE | Prot::NOEXEC);
    assert!(h.run(c.map(&h, tx)).is_err());
    h.run(c.map(&h, rx)).unwrap();
    assert_eq!(c.reservations(), 2);
    assert_eq!(
        c.ports([tx, tx]).err(),
        Some(Error::Invalid(Invalid::Alias))
    );
    let [second, first] = c.ports([rx, tx]).unwrap();
    assert_eq!(second.iova().unwrap().bus_addr(), BusAddr(8192));
    assert_eq!(first.mapping(), mapped);
    let mut buffer = first.tagged().unwrap();
    assert_eq!(buffer.bus_addr(), BusAddr(0x23_0000_1000));
    assert_eq!(buffer.original(), pa);
    buffer.write_u16_le(4, 0x1234);
    buffer.sync_for_device(4, 2);
    let adr = buffer.bus_addr_at(12);
    h.with_bus(|bus| {
        let mut bytes = [0; 4];
        assert!(peer.read(c.domain(), bus, adr, &mut bytes));
        assert_eq!(u32::from_le_bytes(bytes), 0xabcd);
        assert!(peer.write(c.domain(), bus, adr, &42u32.to_le_bytes()));
        assert!(!peer.write(c.domain(), bus, BusAddr(0x23_0000_2004), &bytes));
        assert!(!peer.read(c.domain(), bus, BusAddr(0x22_0000_1000), &mut bytes));
        assert!(!peer.read(c.domain(), bus, BusAddr(0x23_0000_2fff), &mut bytes));
        assert!(!peer.read(c.domain(), bus, BusAddr(0x23_ffff_ffff), &mut bytes));
    });
    assert!(c.take(tx).is_err());
    h.run(c.unmap(&h, tx)).unwrap();
    let returned = c.take(tx).unwrap();
    assert_eq!(returned.read_u32_le(12), 42);
    assert_eq!(returned.read_u16_le(4), 0x1234);
    assert_eq!(c.domain().translate(4096, Access::Read), None);
    assert!(c.mapping(rx).is_ok());
    h.run(c.unmap(&h, rx)).unwrap();
    c.take(rx).unwrap();
    c.stop(&h).unwrap();
    assert_eq!(d.done, flush.log);
}
#[test]
fn domain_rejections_preserve_ownership() {
    let h = sim();
    let mut d = Space::default();
    d.fail = Some(0);
    d.reject_unmap = true;
    let mut channel = Channel::default();
    let mut slots = [Slot::EMPTY];
    let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
    c.start(&h).unwrap();
    let ticket = c.reserve(request(), h.alloc(4096, 4096)).ok().unwrap();
    assert_eq!(
        h.run(c.map(&h, ticket)),
        Err(Error::Device(Fault::Map(Kind::Device)))
    );
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.pending(), None);
    h.run(c.map(&h, ticket)).unwrap();
    assert_eq!(
        h.run(c.unmap(&h, ticket)),
        Err(Error::Device(Fault::Unmap(Kind::Device)))
    );
    assert_eq!(c.state(), State::Unmapping);
    assert_eq!(c.pending(), Some(ticket));
    assert!(!c.needs_invalidation());
    assert!(c.take(ticket).is_err());
    assert!(c.port(ticket).is_err());
    h.run(c.unmap(&h, ticket)).unwrap();
    assert!(c.take(ticket).is_ok());
}
#[test]
fn cancellation_and_failed_invalidation_keep_one_token() {
    let h = sim();
    let mut d = Space::default();
    let mut channel = Channel {
        delay: ms(9),
        ..Channel::default()
    };
    let mut slots = [const { Slot::EMPTY }; 2];
    let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
    c.start(&h).unwrap();
    let ticket = c.reserve(request(), h.alloc(4096, 4096)).ok().unwrap();
    let other = c
        .reserve(Request::contiguous(0x2000, Prot::READ), h.alloc(4096, 4096))
        .ok()
        .unwrap();
    for revoke in [false, true] {
        if revoke {
            assert!(h.run_within(ms(1), c.unmap(&h, ticket)).is_none());
        } else {
            assert!(h.run_within(ms(1), c.map(&h, ticket)).is_none());
        }
        assert_eq!(
            c.state(),
            if revoke {
                State::Unmapping
            } else {
                State::Mapping
            }
        );
        assert_eq!(c.pending(), Some(ticket));
        assert_eq!(c.domain().pending().unwrap().release, revoke);
        assert!(c.needs_invalidation());
        assert!(c.mapping(ticket).is_err());
        assert!(c.take(ticket).is_err());
        assert!(c.take(other).is_err());
        assert!(h.run(c.map(&h, other)).is_err());
        assert!(h.run(c.unmap(&h, other)).is_err());
        assert_eq!(c.domain().translate(0x1000, Access::Read).is_some(), revoke);
        c.transport().1.fail = true;
        let retry = if revoke {
            h.run(c.unmap(&h, ticket))
        } else {
            h.run(c.map(&h, ticket)).map(|_| ())
        };
        assert_eq!(retry, Err(Error::Device(Fault::Invalidate(Kind::Device))));
        assert!(c.needs_invalidation());
        if revoke {
            h.run(c.unmap(&h, ticket)).unwrap();
        } else {
            h.run(c.map(&h, ticket)).unwrap();
        }
        assert_eq!(c.state(), State::Running);
        assert!(!c.needs_invalidation());
    }
    assert_eq!(c.domain().done.len(), 2);
    c.take(ticket).unwrap();
    c.take(other).unwrap();
    c.stop(&h).unwrap();
    assert_eq!(channel.log, d.done);
}
#[test]
fn abort_an_unconfirmed_map() {
    let h = sim();
    let mut d = Space::default();
    let mut channel = Channel {
        fail: true,
        ..Channel::default()
    };
    let mut slots = [Slot::EMPTY];
    let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
    c.start(&h).unwrap();
    let ticket = c.reserve(request(), h.alloc(4096, 4096)).ok().unwrap();
    assert!(h.run(c.map(&h, ticket)).is_err());
    assert_eq!(c.state(), State::Mapping);
    assert_eq!(c.domain().iova_to_phys(4096), Some(DMA_BASE.0));
    h.run(c.unmap(&h, ticket)).unwrap();
    assert_eq!(c.domain().iova_to_phys(4096), None);
    assert_eq!(c.domain().done.len(), 2);
    c.take(ticket).unwrap();
}
#[test]
fn future_sizes_and_send() {
    let mut d = Space::default();
    let mut channel = Channel::default();
    let mut slots = [Slot::EMPTY];
    let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
    c.start(&NopHal).unwrap();
    let t = c
        .reserve(request(), HostDma::new([0; 4096], BusAddr(8192)))
        .ok()
        .unwrap();
    {
        let f = c.map(&NopHal, t);
        hw::testing::assert_send(&f);
        println!("map {}", size_of_val(&f));
    }
    {
        let f = c.unmap(&NopHal, t);
        hw::testing::assert_send(&f);
        println!("unmap {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn upper_word_matches_audio_and_fastrpc(sid:u32,mask:u32,start in 0u32..0x000f_ffff){
        let base=start<<12;
        let w=Window::audio(base,4096,sid,mask).unwrap();
        let tagged=w.address(base,4096).unwrap();
        prop_assert_eq!(tagged.0,(u64::from(sid&mask)<<32)|u64::from(base));
        let rpc=Window::fastrpc(base,4096,sid).unwrap();
        let dsp=Rpc::Bank((sid&0xf) as u8);
        let page=dsp.region(u64::from(base),4096).unwrap();
        prop_assert_eq!(page.address(),rpc.address(base,4096).unwrap().0);
        prop_assert_eq!(dsp.untag(page).unwrap(),u64::from(base));
    }
    #[test]
    fn wide_bank_matches_the_fastrpc_client(bank:u8,start in 0u32..0x000f_ffff){
        let base=start<<12;
        let window=Window::fastrpc_wide(base,4096,bank).unwrap();
        let dsp=Rpc::Wide(bank);
        let page=dsp.region(u64::from(base),4096).unwrap();
        prop_assert_eq!(page.address(),window.address(base,4096).unwrap().0);
        prop_assert_eq!(dsp.untag(page).unwrap(),u64::from(base));
    }
}

proptest! {
    #[test]
    fn arbitrary_window_matches_byte_interval(base:u32,count:u64,tag:u32,offset:u32,bytes:u64){
        let end=u128::from(base)+u128::from(count);
        let full=(u128::from(tag)<<32)+end;
        let window=Window::audio(base,count,tag,u32::MAX);
        let allowed=count>0&&end<=(1u128<<32)&&full<=u128::from(u64::MAX);
        prop_assert_eq!(window.is_ok(),allowed);
        if let Ok(w)=window{
            let valid=offset>=base&&bytes>0&&u128::from(offset)+u128::from(bytes)<=end;
            prop_assert_eq!(w.address(offset,bytes).is_ok(),valid);
        }
    }
    #[test]
    fn extent_intersection_is_half_open(start in 1u32..=8,len in 1u32..=4){
        let h=sim();
        let mut domain=Space::default();
        let mut ch=Channel::default();
        let mut slots=[const{Slot::EMPTY};2];
        let w=Window::audio(0x1000,0x10000,1,1).unwrap();
        let mut c=Controller::new(&mut slots,&mut domain,&mut ch,w).unwrap();
        c.start(&h).unwrap();
        let fixed=Request::contiguous(0x4000,Prot::RW);
        let first=c.reserve(fixed,h.alloc(8192,4096)).ok().unwrap();
        let req=Request::contiguous(start*4096,Prot::RW);
        let second=c.reserve(req,h.alloc(len as usize*4096,4096));
        let intersects=(start..start+len).any(|page|(4..6).contains(&page));
        prop_assert_eq!(second.is_err(),intersects);
        if let Ok(ticket)=second{ c.take(ticket).unwrap(); }
        c.take(first).unwrap();
    }
}
