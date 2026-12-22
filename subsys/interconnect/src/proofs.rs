//! No silent bandwidth loss across clients or units.
use crate::{Bandwidth, OperatingPoints, Vote};
#[kani::proof]
fn bandwidth() {
    let a: u64 = kani::any();
    let b: u64 = kani::any();
    let left = Bandwidth {
        average: a,
        peak: a,
    };
    let right = Bandwidth {
        average: b,
        peak: b,
    };
    let result = left.checked_combine(right);
    assert_eq!(result.is_some(), a <= u64::MAX - b);
    if let Some(sum) = result {
        assert_eq!(sum.average, a + b);
        assert_eq!(sum.peak, a.max(b))
    }
}

/// MiB are converted to whole kB, rounded down.
#[kani::proof]
fn units() {
    let mib: u32 = kani::any();
    let exact = u64::from(mib) << 20;
    let bytes = crate::kilobytes(mib) * 1000;
    assert!(bytes <= exact && exact - bytes < 1000);
}

/// Without a table both halves of a vote are converted by themselves. The
/// conversion is proved above, so here it only has to keep its input.
#[kani::proof]
#[kani::stub(crate::kilobytes, unconverted)]
fn vote_units() {
    let vote = Vote {
        average: kani::any(),
        peak: kani::any(),
    };
    let bw = vote.bandwidth(OperatingPoints::DIRECT);
    assert_eq!(bw.average, u64::from(vote.average) * 1000);
    assert_eq!(bw.peak, u64::from(vote.peak) * 1000);
}

fn unconverted(mib: u32) -> u64 {
    u64::from(mib)
}
#[kani::proof]
#[kani::unwind(6)]
fn selection() {
    let x: u32 = kani::any();
    let a: [u32; 3] = kani::any();
    if let Some(t) = OperatingPoints::new(&a) {
        assert!(a[0] < a[1] && a[1] < a[2]);
        assert_eq!(
            t.select(x),
            if x <= a[0] {
                a[0]
            } else if x <= a[1] {
                a[1]
            } else {
                a[2]
            }
        );
    }
}

#[kani::proof]
fn concurrent_traffic() {
    use crate::Traffic;
    let request = || Traffic {
        read: kani::any(),
        write: kani::any(),
        peak: kani::any(),
        rt: kani::any(),
    };
    let a = request();
    let b = request();
    let result = a.checked_add(b);
    assert_eq!(
        result.is_some(),
        a.read <= u64::MAX - b.read
            && a.write <= u64::MAX - b.write
            && a.peak <= u64::MAX - b.peak
            && a.rt <= u64::MAX - b.rt
    );
    if let Some(total) = result {
        assert_eq!(total.read, a.read + b.read);
        assert_eq!(total.write, a.write + b.write);
        assert_eq!(total.peak, a.peak + b.peak);
        assert_eq!(total.rt, a.rt + b.rt);
    }
}

#[kani::proof]
#[kani::unwind(7)]
fn complete_path_vectors_are_selected_together() {
    let [a, b, c]: [u32; 3] = kani::any();
    let key: u32 = kani::any();
    let row = |n| [Bandwidth::kbps(n, 0), Bandwidth::kbps(0, n)];
    let rows = [(a, row(1)), (b, row(2)), (c, row(3))];
    let table = crate::Table::new(&rows);
    assert_eq!(table.is_some(), a < b && b < c);
    if let Some(t) = table {
        let vote = if key <= a {
            row(1)
        } else if key <= b {
            row(2)
        } else {
            row(3)
        };
        assert_eq!(t.ceiling(key), vote);
        assert_eq!(
            t.exact(key),
            (key == a || key == b || key == c).then_some(vote)
        );
    }
}
