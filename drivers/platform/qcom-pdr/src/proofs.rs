//! Cache publication and receipt queue arithmetic.
use crate::{Domain, Name, locator::Page, notifier::ring};
use qmi::servreg::locator::Entry;
#[kani::proof]
fn modulo_slot() {
    let head: usize = kani::any();
    let offset: usize = kani::any();
    let n: usize = kani::any();
    let index = ring(head, offset, n);
    assert_eq!(index.is_some(), head < n && offset < n);
    if let Some(i) = index {
        assert!(i < n);
        if i >= head {
            assert_eq!(offset, i - head);
        } else {
            assert_eq!(offset, n - head + i);
        }
    }
}
#[kani::proof]
fn no_queue_collision() {
    let head: usize = kani::any();
    let n: usize = kani::any();
    let a: usize = kani::any();
    let b: usize = kani::any();
    if let (Some(first), Some(second)) = (ring(head, a, n), ring(head, b, n)) {
        assert_eq!(a == b, first == second);
    }
}
#[kani::proof]
fn page_progress() {
    let offset: u16 = kani::any();
    let total: u16 = kani::any();
    let count: usize = kani::any();
    let capacity: usize = kani::any();
    let previous = Page {
        offset,
        total: Some(total),
        revision: None,
    };
    if let Ok(next) = previous.next(total, None, count, capacity) {
        assert!(count <= 32 && usize::from(total) <= capacity);
        assert_eq!(usize::from(next.offset), usize::from(offset) + count);
        assert!(next.offset <= total);
        assert!(total == 0 || next.offset > offset);
    }
}
#[kani::proof]
fn immutable_database_revision() {
    let old: u16 = kani::any();
    let count: u16 = kani::any();
    let rev: u16 = kani::any();
    let previous = Page {
        offset: kani::any(),
        total: Some(count),
        revision: Some(old),
    };
    let total: u16 = kani::any();
    if previous
        .next(total, Some(rev), kani::any(), kani::any())
        .is_ok()
    {
        assert_eq!(old, rev);
        assert_eq!(count, total);
    }
    assert!(previous.next(total, None, 1, 200).is_err());
}
#[kani::proof]
#[kani::unwind(6)]
fn counted_path() {
    let bytes: [u8; 4] = kani::any();
    let result = Name::new(&bytes);
    assert_eq!(result.is_ok(), !bytes.contains(&0));
    if let Ok(path) = result {
        assert_eq!(path.bytes(), &bytes);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn retain_entry() {
    let entry = Entry {
        name: b"peer",
        instance: kani::any(),
        data: Some(kani::any()),
    };
    let domain = Domain::new(entry).unwrap();
    assert_eq!(entry, domain.entry());
}
