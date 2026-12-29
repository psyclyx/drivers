//! Kani bounded proofs for the codecs of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p mpi2`. `request_descriptor_round_trip` and
//! `reply_descriptor_rules` moved here from `halos-mpt3sas` with the
//! descriptor codecs.

use crate::desc::{ReplyDescriptor, RequestDescriptor, RequestWord};
use crate::ioc_init::IocInit;
use crate::sge::{IeeeSge, MpiSge, ieee_element, mpi, mpi_chain, mpi_simple};

/// Every request descriptor decodes to itself.
#[kani::proof]
fn request_descriptor_round_trip() {
    let msix: u8 = kani::any();
    let smid: u16 = kani::any();
    let h: u16 = kani::any();
    let d = match kani::any::<u8>() % 4 {
        0 => RequestDescriptor::ScsiIo {
            msix,
            smid,
            dev_handle: h,
        },
        1 => RequestDescriptor::FastPath {
            msix,
            smid,
            dev_handle: h,
        },
        2 => RequestDescriptor::HighPriority { msix, smid },
        _ => RequestDescriptor::Default { msix, smid },
    };
    assert!(RequestDescriptor::decode(d.encode()) == Some(d));
}

/// A raw request word round-trips through every 64-bit value but its
/// `LMID`, and its low dword is the atomic descriptor.
#[kani::proof]
fn request_word_round_trip() {
    let w: u64 = kani::any();
    let r = RequestWord::decode(w);
    assert_eq!(r.encode(), w & !0x0000_ffff_0000_0000);
    assert!(RequestWord::decode(r.encode()) == r);
    assert_eq!(r.low(), w as u32);
}

/// A reply descriptor with either dword all ones is unused; an address
/// reply round trips otherwise; whatever is posted names its queue and
/// request at bytes 1..4.
#[kani::proof]
fn reply_descriptor_rules() {
    let w: u64 = kani::any();
    if (w as u32) == u32::MAX || (w >> 32) as u32 == u32::MAX {
        assert!(ReplyDescriptor::decode(w) == ReplyDescriptor::Unused);
    }
    if let Some((msix, smid)) = ReplyDescriptor::decode(w).posted() {
        assert_eq!(msix, (w >> 8) as u8);
        assert_eq!(smid, (w >> 16) as u16);
    }
    let msix: u8 = kani::any();
    let smid: u16 = kani::any();
    let frame: u32 = kani::any();
    kani::assume(frame != u32::MAX);
    let d = ReplyDescriptor::Address { msix, smid, frame };
    assert!(ReplyDescriptor::decode(d.encode()) == d);
}

/// MPI and IEEE elements read back what was written.
#[kani::proof]
fn sge_round_trip() {
    let flags: u8 = kani::any();
    let len: u32 = kani::any();
    let addr: u64 = kani::any();
    let next: u8 = kani::any();
    let e = mpi_simple(flags, len, addr);
    let p = MpiSge::parse(&e[..], 0);
    assert_eq!(p.flags, flags | mpi::ADDRESS_64);
    assert_eq!(p.length, len & mpi::LENGTH_MASK);
    assert_eq!(p.addr, addr);
    let c = MpiSge::parse(&mpi_chain(next, len as u16, addr)[..], 0);
    assert!(c.is_chain());
    assert_eq!(c.chain_length(), len as u16);
    assert_eq!(c.next_chain_offset(), next);
    let i = IeeeSge::parse(&ieee_element(flags, next, len, addr)[..], 0);
    assert!(
        i == IeeeSge {
            addr,
            len,
            next,
            flags
        }
    );
}

/// An IOC Init encodes to a host request and reads back.
#[kani::proof]
fn ioc_init_round_trip() {
    let i = IocInit {
        msg_flags: kani::any(),
        msg_version: kani::any(),
        header_version: kani::any(),
        configuration_flags: kani::any(),
        host_page_size: kani::any(),
        host_msix_vectors: kani::any(),
        system_request_frame_size: kani::any(),
        reply_descriptor_post_queue_depth: kani::any(),
        reply_free_queue_depth: kani::any(),
        sense_buffer_address_high: kani::any(),
        system_reply_address_high: kani::any(),
        system_request_frame_base_address: kani::any(),
        reply_descriptor_post_queue_address: kani::any(),
        reply_free_queue_address: kani::any(),
        time_stamp: kani::any(),
    };
    assert!(IocInit::parse_host(&i.to_bytes()[..]) == Some(i));
}
