//! Power-sequencer and MCU metadata field checks.
use crate::wire::{self, Level};
use gcip::image::Region;
use hw::ByteSource;

#[kani::proof]
fn psm_target() {
    let status: u32 = kani::any();
    if let Some(level) = Level::decode(status) {
        assert!(status & wire::VALID != 0);
        assert!(level as u32 == status & 15);
        assert!(level.command() == 1 | ((status & 15) << 2));
    }
}
#[kani::proof]
#[kani::unwind(22)]
fn boot_region_is_addressable() {
    let recovery: bool = kani::any();
    if let Ok(r) = Region::new(kani::any(), kani::any())
        && let Ok(data) = wire::boot(recovery, Some(r))
    {
        assert!(r.end() <= 1 << 32);
        assert!(data.u32_at(0) == u32::from(recovery));
        assert!(u64::from(data.u32_at(4)) == r.start());
        assert!(data.u32_at(8) == r.bytes());
        assert!(data.u64_at(12) == 0);
    }
}

fn any_region() -> Option<Region> {
    Region::new(kani::any(), kani::any()).ok()
}

#[kani::proof]
fn isolation_between_slice_and_system() {
    if let (Some(cores), Some(system), Some(context)) = (any_region(), any_region(), any_region()) {
        let context = kani::any::<bool>().then_some(context);
        if let Ok(layout) = wire::Shared::checked(cores, context, system) {
            assert!(!cores.overlaps(system));
            let mut used = cores.bytes();
            if let Some(r) = context {
                assert!(!r.overlaps(cores) && !r.overlaps(system));
                used += r.bytes();
            }
            let slice: u8 = kani::any();
            if usize::from(slice) < crate::SLICES {
                assert!(u32::from(slice) * wire::SLICE + used <= layout.offset());
            }
            assert!(layout.offset() + system.bytes() == wire::SHARED);
            assert!(system.bytes() / 2 >= 4096 && (system.bytes() / 2) % 4096 == 0);
        }
    }
}

#[kani::proof]
fn logger_in_writable_half() {
    if let (Some(cores), Some(system)) = (any_region(), any_region())
        && let Ok(layout) = wire::Shared::checked(cores, None, system)
    {
        let core: usize = kani::any();
        let location = layout.logger(core);
        assert!(location.is_ok() == (core < crate::CORES));
        if let Ok(offset) = location {
            assert!(offset >= layout.offset() as usize + (system.bytes() / 2) as usize);
            assert!(offset + 8 <= wire::SHARED as usize);
        }
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn valid_logger_address_and_permissions() {
    use gcip_runtime::{Access, Grant};
    let writable: bool = kani::any();
    let access = if writable {
        Access::ReadWrite
    } else {
        Access::Read
    };
    if let Ok(g) = Grant::new(kani::any(), kani::any(), kani::any(), access) {
        let result = wire::Shared::descriptor(&[None, Some(g), None], None);
        assert!(result.is_ok() == (writable && g.device() + u64::from(g.bytes()) <= 1 << 32));
        if let Ok(bytes) = result {
            assert!(bytes.u32_at(16) == 1);
            assert!(u64::from(bytes.u32_at(20)) == g.device());
            assert!(bytes.u32_at(24) == g.bytes());
            assert!(bytes.u32_at(28) == 0);
        }
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn pool_nonoverlap() {
    if let (Some(data), Some(shared), Some(first), Some(second)) =
        (any_region(), any_region(), any_region(), any_region())
        && crate::memory::check_pool(data, shared, &[Some(first), None, Some(second)]).is_ok()
    {
        assert!(!first.overlaps(second));
        assert!(data.contains(first) && data.contains(second));
        assert!(!shared.overlaps(first) && !shared.overlaps(second));
    }
}

#[kani::proof]
fn segment_placement() {
    if let Ok(window) = Region::new(kani::any(), kani::any()) {
        let address = kani::any();
        let bytes: u32 = kani::any();
        let prefix: u64 = kani::any();
        match wire::section::placement(window, address, bytes, prefix) {
            Ok(Some(offset)) => {
                assert!(prefix <= u64::from(bytes));
                assert!(window.start() + offset as u64 == address);
                assert!(offset as u64 + u64::from(bytes) <= u64::from(window.bytes()));
            }
            Ok(None) => {
                assert!(prefix == 0);
                assert!(window.end() <= address || address + u64::from(bytes) <= window.start());
            }
            Err(_) => {}
        }
    }
}
