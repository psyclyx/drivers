//! Host-only bounds and authorization invariants.
use crate::{
    Access, Attributes, Identity, Lease, Mapping, Method, Pages, Protocol, Record, Region, Session,
    Slot, Space, Span,
    argument::Location,
    completion::{check_alias, release_list},
    request::name_len,
};
use fastrpc::{Layout, Page, Scalars, service};
use hw::{BusAddr, DmaBuffer, dma::HostDma};

#[kani::proof]
fn only_permitted_methods() {
    let handle: u32 = kani::any();
    let mut method = Method::new(handle, kani::any(), &[], &[]);
    method.attributes = kani::any();
    let valid = handle != service::PROCESS
        && handle != service::UTILITIES
        && method.attributes < 8
        && method.method < 32;
    assert_eq!(method.scalars().is_ok(), valid);
}
#[kani::proof]
fn validate_session() {
    let flags: u32 = kani::any();
    let cfg = Identity {
        client: kani::any(),
        secondary: kani::any(),
        space: Space::Direct,
        access: Access::dynamic(Attributes(flags)),
    };
    let session = Session::new(cfg);
    assert_eq!(
        session.validate(Protocol::Downstream).is_ok(),
        cfg.client > 0 && flags <= 127
    );
    assert_eq!(
        session.validate(Protocol::Mainline).is_ok(),
        cfg.client > 0 && flags <= 127 && !cfg.secondary
    );
}
#[kani::proof]
#[kani::unwind(6)]
fn process_names() {
    let bytes: [u8; 4] = kani::any();
    let nul = kani::any();
    let result = name_len(&bytes, nul);
    assert_eq!(
        result.is_ok(),
        bytes[0] != 0 && bytes[1] != 0 && bytes[2] != 0 && (!nul || bytes[3] == 0)
    );
}
#[kani::proof]
fn inline_storage() {
    let layout = Layout::new(
        Protocol::Downstream,
        Scalars::new(0, 0, 0, 1, 0, 0).unwrap(),
    );
    let page = Page::new(4096, 4096).unwrap();
    let before: usize = kani::any();
    let mut cursor = before;
    let size: usize = kani::any();
    if let Ok(record) = Record::inline(layout, 0, page, 4096, &mut cursor, size) {
        if size == 0 {
            assert!(matches!(record.location, Location::Empty));
            assert_eq!(before, cursor);
        } else {
            let Location::Inline(start) = record.location else {
                panic!()
            };
            assert!(start >= before && start.is_multiple_of(128));
            assert!(start + size == cursor && cursor <= 4096);
        }
        assert_eq!(size, record.size());
    }
}
#[kani::proof]
fn handle_window() {
    let layout = Layout::new(
        Protocol::Downstream,
        Scalars::new(0, 0, 0, 0, 0, 1).unwrap(),
    );
    let mut region = Region::new(0, HostDma::new([0; 4096], BusAddr(4096)), Some(9));
    region.retained = kani::any();
    let span = Span {
        region: 0,
        offset: kani::any(),
        bytes: kani::any(),
    };
    let result = Record::shared(layout, 0, &region, span, Space::Direct, true);
    let fits = span.offset < 4096 && span.bytes > 0 && span.bytes <= 4096 - span.offset;
    assert_eq!(result.is_ok(), fits && !region.retained);
}
#[kani::proof]
fn host_access() {
    let mut region = Region::new(0, HostDma::new([0; 32], BusAddr(4096)), None);
    region.retained = kani::any();
    if kani::any() {
        region.lease = Lease::Process;
    }
    let offset: usize = kani::any();
    let len: usize = kani::any();
    let safe =
        offset <= 32 && len <= 32 - offset && !region.retained && region.lease == Lease::Free;
    assert_eq!(region.window(offset, len).is_ok(), safe);
}
#[kani::proof]
#[kani::unwind(4)]
fn mapping_collision() {
    let mapping = Mapping::Compat(Pages::Shared);
    let mut first = Region::new(0, HostDma::new([0; 64], BusAddr(0)), None);
    first.lease = Lease::Mapped { mapping, alias: 64 };
    let regions = [
        first,
        Region::new(0, HostDma::new([0; 64], BusAddr(64)), None),
    ];
    let alias: u64 = kani::any();
    let result = check_alias(&regions, 1, mapping, alias);
    assert_eq!(result.is_ok(), alias >= 128 && alias <= u64::MAX - 64);
}
#[kani::proof]
#[kani::unwind(6)]
fn descriptor_release_is_session_local() {
    let layout = Layout::new(Protocol::Downstream, Scalars(0));
    let mut buf = HostDma::new([0; 128], BusAddr(0));
    let fd: u64 = kani::any();
    buf.write_u64_le(layout.releases(), fd);
    let duplicate: bool = kani::any();
    if duplicate {
        buf.write_u64_le(layout.releases() + 8, fd);
    }
    let owner: usize = kani::any();
    let mut memory = Region::new(owner, HostDma::new([0; 128], BusAddr(4096)), Some(19));
    memory.retained = kani::any();
    let released = memory.retained && owner == 0 && fd == 19 && !duplicate;
    let result = release_list(&Slot::new(0, buf, &mut []), &[memory], layout);
    assert_eq!(result.is_ok(), fd == 0 || released);
}

#[kani::proof]
fn delegated_heaps_cannot_be_borrowed_as_dma() {
    if let Ok(physical) = Page::new(kani::any(), kani::any()) {
        let mut r = Region::<HostDma<[u8; 8]>>::remote_heap(0, physical);
        let space = Space::Bank(kani::any());
        assert_eq!(r.extent(space), Ok(physical));
        assert!(r.page(space).is_err());
        assert!(r.window(kani::any(), kani::any()).is_err());
        assert!(r.dma_mut().is_err());
        r.lease = Lease::Persistent;
        r.reset();
        assert!(r.dma().is_err());
        assert_eq!(r.physical_heap(), Some(physical));
        assert!(r.into_buffer().is_err());
    }
}
