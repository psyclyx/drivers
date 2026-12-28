//! Video queue ownership and geometry against independent models.
use hw::{BusAddr, Mmio, NopHal, Reg, Segment, dma::HostDma};
use probe::audit;
use proptest::prelude::*;
use sim::{Ctx, DMA_BASE, Device, Sim, Width};
use video::{
    Arena, Client, Codec, Crop, Error, Mode, Ownership, Port, Queue, Rate, Session, Size, Span, Tag,
};

type Buf = HostDma<[u8; 1024]>;
struct Decoder(Queue<Buf, 4>, Queue<Buf, 4>);
impl Session<4> for Decoder {
    type Buffer = Buf;
    fn mode(&self) -> Mode {
        Mode::decoder(Codec::H264)
    }
    fn frames(&mut self, port: Port) -> Client<'_, Buf, 4> {
        match port {
            Port::Input => self.0.client(),
            Port::Output => self.1.client(),
        }
    }
}
fn queue<const N: usize>(base: u64) -> Queue<Buf, N> {
    Queue::new(HostDma::new([0; 1024], BusAddr(base)), 64).unwrap()
}

#[test]
fn sequence_geometry() {
    let coded = Size::new(1920, 1088).unwrap();
    let visible = coded.crop(0, 0, 0, 8).unwrap();
    assert!(visible.fits(coded));
    assert_eq!(visible.size, Size::new(1920, 1080).unwrap());
    assert_eq!(visible.size.blocks(16).unwrap(), 120 * 68);
    assert!(coded.crop(1, 0, 1919, 0).is_err());
    assert!(
        !Crop {
            left: u16::MAX,
            top: 0,
            size: coded
        }
        .fits(coded)
    );
    let fps = Rate::new(30_000, 1001).unwrap();
    assert_eq!(fps.scaled(1 << 16).unwrap(), 1_964_116);
    assert_eq!(fps.period(1_000_000), Ok(33_367));
    assert_eq!(Rate::new(30, 1).unwrap().units(coded, 16), Ok(244_800));
    assert!(Rate::new(0, 1).is_err());
    assert!(Rate::new(1, 0).is_err());
    assert!(Rate::new(u32::MAX, 1).unwrap().scaled(2).is_err());
    assert!(Rate::new(1, u32::MAX).unwrap().scaled(1).is_err());
}

#[test]
fn address_boundary_and_planning() {
    let a = Arena::new(Segment::new(BusAddr(0xffff_f001), 4095)).unwrap();
    let mut c = a.cursor();
    let first = c.take(256, 256).unwrap();
    assert_eq!(first.addr, BusAddr(0xffff_f100));
    let used = c.used();
    assert!(c.take(1, 0).is_err());
    assert!(c.take(1, 3).is_err());
    assert!(c.take(4096, 64).is_err());
    assert_eq!(c.used(), used);
    let last = c.take(c.remaining(), 1).unwrap();
    assert_eq!(last.end(), 1 << 32);
    assert_eq!(c.remaining(), 0);
    assert!(a.overlaps(Arena::new(last).unwrap()));
    assert_eq!(a.offset(u32::MAX), Some(4094));
    assert_eq!(a.resolve(Span::new(4094, 1)).unwrap().end(), 1 << 32);
    assert!(Arena::new(Segment::new(BusAddr(u64::MAX), 1)).is_err());
}

#[test]
fn delayed_output_and_reference() {
    let h = NopHal::new();
    let mut dec = Decoder(queue(0x1000), queue(0x2000));
    assert!(dec.mode().decoding());
    let tag = Tag::new(34, 45_000);
    let src = dec
        .frames(Port::Input)
        .reserve(Span::prefix(128), tag)
        .unwrap();
    let one = dec
        .frames(Port::Output)
        .reserve(Span::prefix(512), Tag::default())
        .unwrap();
    let two = dec
        .frames(Port::Output)
        .reserve(Span::new(512, 512), Tag::default())
        .unwrap();
    assert_eq!(dec.1.staged(src), Err(Error::Stale));
    dec.0.publish(&h, src).unwrap();
    dec.1.publish(&h, one).unwrap();
    dec.1.publish(&h, two).unwrap();
    assert_eq!(dec.1.state().pending(), 3);
    dec.1
        .complete(&h, two, Span::prefix(512), tag, true)
        .unwrap();
    dec.1
        .complete(&h, one, Span::prefix(512), tag, true)
        .unwrap();
    dec.1.client().release(one).unwrap();
    assert_eq!(dec.1.state().retained(), 3);
    assert_eq!(dec.1.update_references(two.bit()), Ok(one.bit()));
    assert_eq!(dec.1.state().frame(one), Err(Error::Stale));
    assert_eq!(dec.1.state().frame(two).unwrap().tag, tag);
    assert_eq!(dec.1.update_references(0), Ok(two.bit()));
    assert_eq!(dec.1.state().occupied(), two.bit());
    dec.frames(Port::Output).release(two).unwrap();
    assert_eq!(dec.1.state().occupied(), 0);
    dec.0
        .complete(&h, src, Span::new(4, 4), tag, false)
        .unwrap();
    dec.frames(Port::Input).release(src).unwrap();
}

#[test]
fn slot_sixty_three_and_capacity() {
    let h = NopHal::new();
    let mut q = Queue::<_, 64>::new(HostDma::new([0; 4096], BusAddr(8192)), 64).unwrap();
    for i in 0..64 {
        let t = q
            .client()
            .reserve(Span::new(i * 64, 64), Tag::default())
            .unwrap();
        assert_eq!(t.bit(), 1u64 << i);
        q.publish(&h, t).unwrap();
        q.complete(&h, t, Span::prefix(64), Tag::default(), true)
            .unwrap();
    }
    assert_eq!(q.state().occupied(), u64::MAX);
    assert_eq!(q.update_references(0), Ok(u64::MAX));
    q.reset(&h);
    assert_eq!(q.state().occupied(), 0);
    assert!(Queue::<_, 65>::new(HostDma::new([0; 64], BusAddr(0)), 64).is_err());
    assert!(Queue::<_, 0>::new(HostDma::new([0; 64], BusAddr(0)), 64).is_err());
}

#[test]
fn transfer_and_reset_do_not_revive_old_tickets() {
    let mut q = queue::<1>(0x1000);
    let h = NopHal::new();
    let t = q
        .client()
        .reserve(Span::prefix(128), Tag::default())
        .unwrap();
    assert_eq!(
        q.client().reserve(Span::new(128, 128), Tag::default()),
        Err(Error::Capacity)
    );
    assert_eq!(
        q.client().reserve(Span::new(64, 128), Tag::default()),
        Err(Error::Overlap)
    );
    q.publish(&h, t).unwrap();
    let (mapping, state) = q.into_parts();
    let mut q = Queue::from_parts(mapping, state).unwrap();
    assert_eq!(q.state().find(0x1000).unwrap().ticket, t);
    q.reset(&h);
    let s = q
        .client()
        .reserve(Span::prefix(128), Tag::default())
        .unwrap();
    assert_eq!(t.index(), s.index());
    assert_ne!(t, s);
    assert_eq!(q.client().cancel(t), Err(Error::Stale));
    q.client().cancel(s).unwrap();
    let (_, state) = q.into_parts();
    assert!(Queue::from_parts(HostDma::new([0; 1024], BusAddr(0x2000)), state).is_err());
}

#[test]
fn invalid_transitions_leave_the_slot_unchanged() {
    let mut q = queue::<4>(0);
    let h = NopHal::new();
    for span in [
        Span::prefix(0),
        Span::new(1, 64),
        Span::prefix(65),
        Span::new(1024, 64),
    ] {
        assert_eq!(q.client().reserve(span, Tag::default()), Err(Error::Buffer));
    }
    let t = q
        .client()
        .reserve(Span::new(64, 64), Tag::default())
        .unwrap();
    assert!(q.client().write(&h, t, 64, &[1]).is_err());
    assert!(q.client().read(&h, t, 0, &mut [0]).is_err());
    q.publish(&h, t).unwrap();
    assert_eq!(q.client().write(&h, t, 0, &[1]), Err(Error::Ownership));
    assert_eq!(q.client().cancel(t), Err(Error::Ownership));
    let before = q.state().frame(t).unwrap();
    assert_eq!(
        q.complete(&h, t, Span::new(u32::MAX, 3), Tag::default(), false),
        Err(Error::Buffer)
    );
    assert_eq!(q.state().frame(t), Ok(before));
    q.withdraw(&h, t).unwrap();
    q.publish(&h, t).unwrap();
    q.complete(&h, t, Span::prefix(4), Tag::default(), true)
        .unwrap();
    assert_eq!(q.client().read(&h, t, 3, &mut [0; 2]), Err(Error::Buffer));
    q.client().release(t).unwrap();
    assert_eq!(q.state().frame(t).unwrap().ownership, Ownership::Reference);
    assert!(q.client().read(&h, t, 0, &mut [0]).is_err());
    q.unpin(t).unwrap();
    assert!(q.unpin(t).is_err());
}

struct DeviceCopy;
impl Device for DeviceCopy {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, _: Width) -> u64 {
        0
    }
    fn mmio_write(&mut self, cx: &mut Ctx, _: usize, _: Width, v: u64) {
        let base = BusAddr(v);
        let mut bytes = [0; 4];
        cx.read(base, &mut bytes);
        bytes.reverse();
        cx.write(base.offset(8), &bytes);
    }
}

#[test]
fn dma_audit_with_intervening_doorbell() {
    let s = Sim::new(DeviceCopy, DMA_BASE);
    let mut q = Queue::<_, 2>::new(s.alloc(128, 64), 64).unwrap();
    let t = q
        .client()
        .reserve(Span::new(64, 64), Tag::default())
        .unwrap();
    q.client().write(&s, t, 0, &[1, 2, 3, 4]).unwrap();
    let addr = q.publish(&s, t).unwrap().addr.0 as u32;
    s.mmio().write(Reg::new(0), addr);
    q.complete(&s, t, Span::new(8, 4), Tag::default(), false)
        .unwrap();
    s.mmio().write(Reg::new(0), DMA_BASE.0 as u32);
    let mut bytes = [0; 4];
    q.client().read(&s, t, 0, &mut bytes).unwrap();
    assert_eq!(bytes, [4, 3, 2, 1]);
    assert_eq!(audit::fences(&s.records(), &[]).count(), 0);
    assert_eq!(audit::sync(&s.records(), &[]).count(), 0);
}

proptest! {
    #[test]
    fn ranges_use_wide_ends(start in any::<u32>(),len in any::<u32>(),cap in any::<u32>()){
        let s=Span::new(start,len);
        prop_assert_eq!(s.fits(cap),u64::from(start)+u64::from(len)<=u64::from(cap));
        if let Ok(arena)=Arena::new(Segment::new(BusAddr(0),cap)){
            prop_assert_eq!(arena.resolve(s).is_ok(),s.fits(cap)&&len!=0);
        }
    }

    #[test]
    fn layouts_align_absolute_addresses(base in 0u32..65536,shift in 0u8..12,len in 1u32..9000){
        let a=Arena::new(Segment::new(BusAddr(u64::from(base)),8192)).unwrap();
        let mut cursor=a.cursor();
        let align=1u32<<shift;
        let off=(align-base%align)%align;
        let s=cursor.take(len,align);
        prop_assert_eq!(s.is_ok(),off+len<=8192);
        if let Ok(s)=s{
            prop_assert_eq!(s.addr.0,u64::from(base+off));
            prop_assert_eq!(cursor.used(),off+len);
        }else{prop_assert_eq!(cursor.used(),0);}
    }

    #[test]
    fn paired_releases_are_order_independent(keep in any::<u8>(),release_first in any::<u8>()){
        let h=NopHal::new();
        let mut q=queue::<8>(0);
        for i in 0..8{
            let t=q.client().reserve(Span::new(128*i,128),Tag::new(i,0)).unwrap();
            q.publish(&h,t).unwrap();
            q.complete(&h,t,Span::prefix(100),Tag::default(),keep&(1<<i)!=0).unwrap();
        }
        for i in 0..8{
            let t=q.state().at(i).unwrap().ticket;
            if release_first&(1<<i)!=0{q.client().release(t).unwrap();}
        }
        prop_assert_eq!(q.state().retained(),u64::from(keep));
        prop_assert_eq!(q.update_references(0),Ok(u64::from(keep)));
        prop_assert_eq!(q.state().occupied(),u64::from(!release_first));
    }

    #[test]
    fn rate_scaling(frames in 1u32..1_000_000,secs in 1u32..1_000_000,scale in 1u32..=1<<16){
        let r=Rate::new(frames,secs).unwrap();
        let top=u128::from(frames)*u128::from(scale);
        let rounded=(top*2+u128::from(secs))/(2*u128::from(secs));
        prop_assert_eq!(r.scaled(scale).ok(),u32::try_from(rounded).ok().filter(|&v|v!=0));
    }
}

#[test]
fn show_existing_renews_only_a_released_cpu_lease() {
    let mut q = queue::<1>(0x5000);
    let h = NopHal::new();
    let t = q
        .client()
        .reserve(Span::prefix(256), Tag::default())
        .unwrap();
    assert_eq!(
        q.present_reference(t, Tag::default()),
        Err(Error::Ownership)
    );
    q.publish(&h, t).unwrap();
    assert_eq!(
        q.present_reference(t, Tag::default()),
        Err(Error::Ownership)
    );
    q.complete(&h, t, Span::new(64, 96), Tag::new(1, 10), true)
        .unwrap();
    assert_eq!(q.present_reference(t, Tag::new(2, 20)), Ok((t, false)));
    q.client().release(t).unwrap();
    let (next, new) = q.present_reference(t, Tag::new(3, 30)).unwrap();
    assert!(new);
    assert_eq!(next.index(), t.index());
    assert!(next.generation() > t.generation());
    assert_eq!(q.client().release(t), Err(Error::Stale));
    let f = q.state().frame(next).unwrap();
    assert_eq!(f.tag, Tag::new(3, 30));
    assert_eq!(f.payload, Span::new(64, 96));
    q.unpin(next).unwrap();
    assert_eq!(
        q.present_reference(next, Tag::default()),
        Err(Error::Ownership)
    );
    q.client().release(next).unwrap();
    assert_eq!(q.state().occupied(), 0);
}

#[test]
fn exclusive_device_view_follows_ticket_extent() {
    use hw::DmaBuffer;
    let h = NopHal::new();
    let mut q = queue::<3>(0x1000);
    let frame = q
        .client()
        .reserve(Span::new(256, 128), Tag::default())
        .unwrap();
    assert_eq!(q.device_view(frame).err(), Some(Error::Ownership));
    q.publish(&h, frame).unwrap();
    {
        let view = q.device_view(frame).unwrap();
        assert_eq!(view.offset(), 256);
        assert_eq!(view.bus_addr(), BusAddr(0x1100));
        assert_eq!(view.len(), 128);
        view.sync_for_device(0, view.len());
    }
    q.complete(&h, frame, Span::prefix(128), Tag::default(), true)
        .unwrap();
    assert_eq!(q.device_view(frame).err(), Some(Error::Ownership));
    q.client().release(frame).unwrap();
    assert_eq!(q.device_view(frame).err(), Some(Error::Ownership));
    q.unpin(frame).unwrap();
    assert_eq!(q.device_view(frame).err(), Some(Error::Stale));
}

#[test]
fn a_released_reference_is_queued_again_under_a_new_ticket() {
    let mut q = queue::<1>(0x5000);
    let h = NopHal::new();
    let t = q
        .client()
        .reserve(Span::prefix(256), Tag::new(4, 5))
        .unwrap();
    assert_eq!(q.resubmit(&h, t), Err(Error::Ownership));
    q.publish(&h, t).unwrap();
    q.complete(&h, t, Span::prefix(9), Tag::new(4, 6), true)
        .unwrap();
    // The client still reads it.
    assert_eq!(q.resubmit(&h, t), Err(Error::Ownership));
    q.client().release(t).unwrap();
    let next = q.resubmit(&h, t).unwrap();
    assert_eq!(next.index(), t.index());
    assert_eq!(q.state().frame(t), Err(Error::Stale));
    let f = q.state().frame(next).unwrap();
    assert_eq!(
        (f.ownership, f.payload),
        (Ownership::Device, Span::default())
    );
    assert_eq!(q.unpin(next), Err(Error::Ownership));
    q.complete(&h, next, Span::prefix(1), Tag::default(), false)
        .unwrap();
    q.client().release(next).unwrap();
    assert_eq!(q.state().occupied(), 0);
}
