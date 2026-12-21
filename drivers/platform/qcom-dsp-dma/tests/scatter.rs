//! Scatter-gather imports and partial map recovery.
use hw::{BusAddr, DmaBuffer, Kind, Segment, time::ms};
use iommu::Prot;
use qcom_dsp_dma::{Controller, Error, Fault, Invalid, Request, Slot, State, Window};
use qcom_dsp_dma_model::{Channel, Model, Space};
use sim::{DMA_BASE, FlatRegs, Sim};

fn window() -> Window {
    Window::fastrpc(0x1000, 0x10000, 0x55).unwrap()
}
fn request(physical: &[Segment]) -> Request<'_> {
    Request {
        iova: 0x2000,
        permissions: Prot::RW,
        physical,
    }
}

struct Pair<D>(D, D);
impl<D: DmaBuffer> Pair<D> {
    fn extents(&self) -> [Segment; 2] {
        [
            Segment::new(self.0.bus_addr(), 4096),
            Segment::new(self.1.bus_addr(), 4096),
        ]
    }
}
fn split(off: usize, len: usize) -> (usize, usize) {
    assert!(off + len <= 8192);
    (
        4096usize.saturating_sub(off).min(len),
        off.saturating_sub(4096),
    )
}
impl<D: DmaBuffer> DmaBuffer for Pair<D> {
    fn len(&self) -> usize {
        8192
    }
    fn bus_addr(&self) -> BusAddr {
        BusAddr(0x8000)
    }
    fn read_bytes(&self, off: usize, dst: &mut [u8]) {
        let (n, offset) = split(off, dst.len());
        if n != 0 {
            self.0.read_bytes(off, &mut dst[..n]);
        }
        if n < dst.len() {
            self.1.read_bytes(offset, &mut dst[n..]);
        }
    }
    fn write_bytes(&mut self, off: usize, src: &[u8]) {
        let (n, offset) = split(off, src.len());
        if n != 0 {
            self.0.write_bytes(off, &src[..n]);
        }
        if n < src.len() {
            self.1.write_bytes(offset, &src[n..]);
        }
    }
    fn sync_for_cpu(&self, off: usize, len: usize) {
        let (n, offset) = split(off, len);
        if n != 0 {
            self.0.sync_for_cpu(off, n);
        }
        if n < len {
            self.1.sync_for_cpu(offset, len - n);
        }
    }
    fn sync_for_device(&self, off: usize, len: usize) {
        let (n, offset) = split(off, len);
        if n != 0 {
            self.0.sync_for_device(off, n);
        }
        if n < len {
            self.1.sync_for_device(offset, len - n);
        }
    }
}
#[test]
fn disjoint_pages_are_contiguous_to_the_dsp() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let first = h.alloc(4096, 4096);
    let gap = h.alloc(4096, 4096);
    let mut pair = Pair(first, h.alloc(4096, 4096));
    let segments = pair.extents();
    pair.write_bytes(4092, b"pairdata");
    let mut slots = [Slot::EMPTY];
    let mut d = Space::default();
    let mut channel = Channel::default();
    let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
    c.start(&h).unwrap();
    let peer = Model::new(window());
    let ticket = c.reserve(request(&segments), pair).ok().unwrap();
    h.run(c.map(&h, ticket)).unwrap();
    let addr = c.port(ticket).unwrap().tagged().unwrap().bus_addr_at(4092);
    let mut bytes = [0; 8];
    assert!(h.with_bus(|bus| peer.read(c.domain(), bus, addr, &mut bytes)));
    assert_eq!(&bytes, b"pairdata");
    assert!(h.with_bus(|bus| peer.write(c.domain(), bus, addr, b"response")));
    h.run(c.unmap(&h, ticket)).unwrap();
    let pair = c.take(ticket).unwrap();
    pair.read_bytes(4092, &mut bytes);
    assert_eq!(&bytes, b"response");
    assert_eq!(gap.read_u32_le(0), 0);
    let order: Vec<_> = c
        .domain()
        .done
        .iter()
        .map(|f| (f.iova, f.release))
        .collect();
    assert_eq!(
        order,
        [(8192, false), (12288, false), (12288, true), (8192, true)]
    );
}
#[test]
fn unbalanced_or_overlapping_physical_pages_are_rejected() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let extent = |base| Segment::new(BusAddr(base), 4096);
    for (parts, why) in [
        ([extent(1), extent(8192)], Invalid::Pages),
        ([extent(4096), extent(4096)], Invalid::Alias),
        ([extent(4096), extent(u64::MAX - 4095)], Invalid::Pages),
        (
            [extent(4096), Segment::new(BusAddr(8192), 8192)],
            Invalid::Pages,
        ),
        (
            [extent(4096), Segment::new(BusAddr(8192), 0)],
            Invalid::Pages,
        ),
    ] {
        let mut slots = [Slot::EMPTY];
        let mut d = Space::default();
        let mut channel = Channel::default();
        let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
        c.start(&h).unwrap();
        assert_eq!(
            c.reserve(request(&parts), h.alloc(8192, 4096))
                .err()
                .unwrap()
                .0,
            Error::Invalid(why)
        );
        assert!(
            c.reserve(request(&parts[..1]), h.alloc(8192, 4096))
                .is_err()
        );
        assert_eq!(c.reservations(), 0);
        assert_eq!(c.domain().maps.len(), 0);
    }
}
#[test]
fn physical_alias_between_tickets() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let parts = [Segment::new(BusAddr(0x4000), 8192)];
    let other = [Segment::new(BusAddr(0x5000), 4096)];
    let mut slots = [const { Slot::EMPTY }; 2];
    let mut d = Space::default();
    let mut channel = Channel::default();
    let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
    c.start(&h).unwrap();
    let t = c
        .reserve(request(&parts), h.alloc(8192, 4096))
        .ok()
        .unwrap();
    let req = Request {
        iova: 0x6000,
        ..request(&other)
    };
    assert_eq!(
        c.reserve(req, h.alloc(4096, 4096)).err().unwrap().0,
        Error::Invalid(Invalid::Alias)
    );
    c.take(t).unwrap();
}
#[test]
fn rejected_prefix_can_resume_or_roll_back() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let parts = [
        Segment::new(BusAddr(0x4000), 4096),
        Segment::new(BusAddr(0x7000), 4096),
    ];
    for resume in [false, true] {
        let mut slots = [Slot::EMPTY];
        let mut d = Space::default();
        d.fail = Some(1);
        let mut channel = Channel::default();
        let mut c = Controller::new(&mut slots, &mut d, &mut channel, window()).unwrap();
        c.start(&h).unwrap();
        let ticket = c
            .reserve(request(&parts), h.alloc(8192, 4096))
            .ok()
            .unwrap();
        assert_eq!(
            h.run(c.map(&h, ticket)),
            Err(Error::Device(Fault::Map(Kind::Device)))
        );
        assert_eq!(c.domain().maps.len(), 1);
        assert_eq!(c.state(), State::Mapping);
        assert!(!c.needs_invalidation());
        assert!(c.take(ticket).is_err());
        if resume {
            h.run(c.map(&h, ticket)).unwrap();
            assert_eq!(c.domain().maps.len(), 2);
        }
        h.run(c.unmap(&h, ticket)).unwrap();
        assert_eq!(c.domain().maps.len(), 0);
        assert_eq!(c.domain().done.len(), if resume { 4 } else { 2 });
        c.take(ticket).unwrap();
    }
}
#[test]
fn second_flush_cancelled_in_each_direction() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let parts = [
        Segment::new(BusAddr(0x4000), 4096),
        Segment::new(BusAddr(0x7000), 4096),
    ];
    let mut slots = [Slot::EMPTY];
    let mut d = Space::default();
    let mut ch = Channel {
        delay: ms(8),
        ..Channel::default()
    };
    let mut c = Controller::new(&mut slots, &mut d, &mut ch, window()).unwrap();
    c.start(&h).unwrap();
    let t = c
        .reserve(request(&parts), h.alloc(8192, 4096))
        .ok()
        .unwrap();
    assert!(h.run_within(ms(12), c.map(&h, t)).is_none());
    assert_eq!(c.domain().done.len(), 1);
    assert_eq!(c.domain().pending().unwrap().iova, 12288);
    h.run(c.map(&h, t)).unwrap();
    assert!(h.run_within(ms(12), c.unmap(&h, t)).is_none());
    assert_eq!(c.domain().done.len(), 3);
    assert_eq!(c.domain().pending().unwrap().iova, 8192);
    h.run(c.unmap(&h, t)).unwrap();
    assert_eq!(c.domain().done.len(), 4);
    c.take(t).unwrap();
}
