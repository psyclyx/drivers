//! The IPA memory description of later firmware.
use qmi::{
    Message,
    ipa::{Counters, Extended, Init, Span},
};
#[test]
fn additions_follow_the_original_fields() {
    let init = Init {
        platform: Some(3),
        drops_size: Some(32),
        ..Init::default()
    };
    let full = Extended {
        init,
        counters: Some(Counters {
            start: 0x1e50,
            size: 3056,
            first: 64,
            last: 254,
        }),
        shared: Some(Span {
            start: 0,
            size: 0x1_9000,
        }),
        periodic: Some(Span {
            start: 0x8123_4000,
            size: 2048,
        }),
    };
    let mut old = [0; 64];
    let mut new = [0; 64];
    let n = init.write(&mut old, 9).unwrap();
    let m = full.write(&mut new, 9).unwrap();
    assert_eq!(m, n + 13 + 11 + 11);
    assert_eq!(new[7..n], old[7..n]);
    assert_eq!(
        new[n..n + 13],
        [0x23, 10, 0, 0x50, 0x1e, 0, 0, 0xf0, 0x0b, 0, 0, 64, 254]
    );
    assert_eq!(new[n + 13..n + 24], [0x24, 8, 0, 0, 0, 0, 0, 0, 0x90, 1, 0]);
    let msg = Message::parse(&new[..m]).unwrap();
    assert_eq!(Extended::parse(msg), Ok(full));
    let msg = Message::parse(&old[..n]).unwrap();
    assert_eq!(
        Extended::parse(msg),
        Ok(Extended {
            init,
            ..Extended::default()
        })
    );
    // Without additions both types write the same request.
    let same = Extended {
        init,
        ..Extended::default()
    };
    assert_eq!(same.write(&mut new, 9), Ok(n));
    assert_eq!(new[..n], old[..n]);
    assert!(full.write(&mut [0; 40], 9).is_err());
}
