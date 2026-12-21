use crate::{Fields, Value, Vote};
#[kani::proof]
#[kani::unwind(4)]
fn fields() {
    let first = Vote::word(kani::any(), kani::any());
    let second = Vote::wide(kani::any(), kani::any());
    let mut f = Fields::<1>::new();
    assert!(f.insert(first));
    let equal = first.key == second.key;
    assert_eq!(f.insert(second), equal);
    assert_eq!(
        f.get(first.key),
        Some(if equal { second.value } else { first.value })
    );
    assert_eq!(f.len(), 1);
    assert!(f.insert(Vote::release(first.key)));
    assert_eq!(f.get(first.key), Some(Value::Release));
}
