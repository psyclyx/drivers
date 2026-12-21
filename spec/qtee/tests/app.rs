//! QSEE OS feature revisions, result roles and kernel data geometry.
use qtee::{
    Buffer, Error,
    app::{
        APP_ID, Details, Features, Format, LISTENER_ID, Layout, Listener, Response, Width, feature,
        name, padded,
    },
};
#[test]
fn application_name_terminator() {
    for valid in [&b"server"[..], &[b'A'; 63]] {
        assert_eq!(name(valid), Ok(valid.len() as u32));
    }
    for bad in [&b""[..], b"embedded\0nul", b"name\0", &[b'A'; 64]] {
        assert_eq!(name(bad), Err(Error::Name));
    }
}
#[test]
fn feature_boundaries() {
    for (os, allowlist, width, tables) in [
        (0u32, 0u32, Width::Bits32, false),
        (0x00ff_ffff, 0x0040_0000, Width::Bits32, true),
        (0x0100_0000, 0x003f_ffff, Width::Bits64, false),
        (0x0140_1002, 0x0040_0001, Width::Bits64, true),
    ] {
        let v = Features {
            os: feature(os.into()).unwrap(),
            allowlist: feature(allowlist.into()).unwrap(),
        };
        assert_eq!((v.width(), v.tables()), (width, tables));
    }
    for bad in [0x8000_0000, 0x1_0000_0001, 0xffff_ffff, u64::MAX] {
        assert!(feature(bad).is_err());
    }
}
#[test]
fn legacy_pointer_and_length_limits() {
    for w in [Width::Bits32, Width::Bits64] {
        assert!(!w.contains(0, 1));
        assert!(!w.contains(1, 0));
        assert!(!w.contains(u64::MAX - 63, 64));
        assert!(w.contains(0x1000, 4096));
        assert!(w.contains(0xffff_ff00, 255));
    }
    assert!(!Width::Bits32.contains(0xffff_ff00, 256));
    assert!(Width::Bits64.contains(0xffff_ff00, 256));
}
#[test]
fn aligned_kernel_layout() {
    for (format, s, r) in [(Format::Padded, 128, 64), (Format::Exact, 65, 20)] {
        let plan = Layout::plan(format, 65, 20).unwrap();
        assert_eq!(plan.request(), Buffer { offset: 0, size: s });
        assert_eq!(
            plan.response(),
            Buffer {
                offset: 128,
                size: r
            }
        );
        assert_eq!(plan.used(), 192);
    }
    for (request, response) in [
        (3, 1),
        (4, 0),
        (4, u32::MAX),
        (u32::MAX, 1),
        (64, 0xffff_ff80 + 1),
    ] {
        assert_eq!(
            Layout::plan(Format::Exact, request, response),
            Err(Error::Length)
        );
    }
    assert_eq!(padded(0xffff_ffc0), Ok(0xffff_ffc0));
}
#[test]
fn lookup_and_authenticated_ids() {
    for (tag, data, lookup, auth) in [
        (APP_ID, 42, true, true),
        (LISTENER_ID, 42, false, false),
        (APP_ID, 0, false, false),
        (0, 42, false, true),
    ] {
        let details = Details { kind: tag, data };
        assert_eq!(
            Response::parse([0, u64::from(tag), u64::from(data)]),
            Ok(Response::Success(details))
        );
        assert_eq!(details.application(false).is_ok(), lookup);
        assert_eq!(details.application(true).is_ok(), auth);
    }
}
#[test]
fn register_parsing() {
    for code in [1, 2] {
        assert_eq!(
            Response::parse([code, 31, 6]),
            Ok(Response::Listener(Listener {
                blocked: code == 2,
                context: 31,
                id: 6
            }))
        );
    }
    assert_eq!(Response::parse([3, 0, 0]), Ok(Response::Callback));
    for code in [u64::MAX, 0xffff_ffff] {
        assert_eq!(
            Response::parse([code, 1, 2]),
            Ok(Response::Failure {
                code: -1,
                details: Details { kind: 1, data: 2 }
            })
        );
    }
    assert_eq!(
        Response::parse([(-19i64).cast_unsigned(), 0, 0]),
        Ok(Response::Failure {
            code: -19,
            details: Details { kind: 0, data: 0 }
        })
    );
    for words in [[4, 0, 0], [0, 1 << 32, 0], [0, 0, 1 << 32], [1 << 32, 0, 0]] {
        assert_eq!(Response::parse(words), Err(Error::Result));
    }
}
proptest::proptest! {
    #[test]
    fn padding_matches_wide_sum(n in 4u32.., m in 1u32..){
        let expected=u64::from(n).next_multiple_of(64)+u64::from(m).next_multiple_of(64);
        let plan=Layout::plan(Format::Padded,n,m);
        proptest::prop_assert_eq!(plan.map(Layout::used),u32::try_from(expected).map_err(|_|Error::Length));
    }
}
