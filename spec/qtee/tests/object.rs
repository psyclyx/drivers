//! Object identity, map-region payloads, reply registers and async lists.
use qtee::{
    ASYNC_VERSION, Error, Mapping, Object, Operation, Releases, Response, Role, Status, Version,
    encode_release,
};
#[test]
fn object_namespaces() {
    assert_eq!(Object::NULL.role(), Role::Null);
    assert_eq!(Object::ROOT.role(), Role::Root);
    assert_eq!(Object(0x7fff_ffff).role(), Role::Remote);
    assert_eq!(Object::host(0, 0), Ok(Object::KERNEL));
    assert_eq!(Object::host(u16::MAX, 0x7fff), Ok(Object(u32::MAX)));
    assert_eq!(Object::host(1, 0x8000), Err(Error::Object));
    assert_eq!(Object::host(Object::CALLBACK, 4), Ok(Object(0x8004_0010)));
}
#[test]
fn classify_service_returns() {
    for code in [(-99i64).cast_unsigned(), 0xffff_ff9d] {
        assert_eq!(
            Response::parse([0, code, 0]),
            Ok(Response::Complete(Status::BUSY))
        );
    }
    for word in [1, 2] {
        assert_eq!(
            Response::parse([word, 35, 99]),
            Ok(Response::Listener {
                blocked: word == 2,
                context: 35,
                listener: 99
            })
        );
    }
    assert_eq!(Response::parse([3, 0, 0]), Ok(Response::Callback));
    assert_eq!(
        Response::parse([u64::MAX, 1, 0]),
        Ok(Response::Failed(Status::ERROR))
    );
    assert!(Response::parse([1 << 32, 0, 0]).is_err());
    assert!(Response::parse([0, 1 << 32, 0]).is_err());
    assert!(Response::parse([4, 0, 0]).is_err());
    let v = Version((67 << 22) | (13 << 12) | 0xf6);
    assert_eq!((v.major(), v.minor(), v.patch()), (67, 13, 246));
}
#[test]
fn packed_memory_map() {
    let m = Mapping {
        base: 0x0002_0004_0000,
        size: 4096,
        permissions: 6,
    };
    let bytes = m.encode().unwrap();
    assert_eq!(bytes.len(), 20);
    assert_eq!(Mapping::read(&bytes), Ok(m));
    assert_eq!(Mapping::read(&bytes[..19]), Err(Error::Length));
    for bad in [
        Mapping { base: 0, ..m },
        Mapping { size: 0, ..m },
        Mapping {
            base: u64::MAX - 1,
            ..m
        },
        Mapping {
            permissions: 8,
            ..m
        },
    ] {
        assert_eq!(bad.encode(), Err(Error::Mapping));
    }
}
#[test]
fn release_sequences_follow_the_padded_payload() {
    let ids = [Object::host(16, 1).unwrap(), Object::host(2, 2).unwrap()];
    let mut bytes = [0; 80];
    let n = encode_release(&mut bytes[24..], ASYNC_VERSION, &ids).unwrap();
    assert_eq!(n, 24);
    assert_eq!(
        encode_release(&mut bytes[48..], 0x1_0000, &ids[..1]),
        Ok(16)
    );
    let mut it = Releases::new(&bytes, 24).unwrap();
    let first = it.next().unwrap().unwrap();
    assert_eq!(first.version(), ASYNC_VERSION);
    assert_eq!(first.objects().collect::<Result<Vec<_>, _>>().unwrap(), ids);
    let second = it.next().unwrap().unwrap();
    assert_eq!(
        second.objects().collect::<Result<Vec<_>, _>>().unwrap(),
        &ids[..1]
    );
    assert!(it.next().is_none());
}
#[test]
fn malformed_release_stops_without_advancing_into_unowned_memory() {
    let ids = [Object::host(2, 1).unwrap()];
    let mut bytes = [0; 16];
    assert!(Releases::new(&bytes, 7).is_err());
    assert!(Releases::new(&bytes, 24).is_err());
    assert_eq!(
        encode_release(&mut bytes, 0x2_0000, &ids),
        Err(Error::Version)
    );
    assert_eq!(
        encode_release(&mut bytes, ASYNC_VERSION, &[Object::ROOT]),
        Err(Error::Object)
    );
    encode_release(&mut bytes, ASYNC_VERSION, &ids).unwrap();
    for (i, val, want) in [
        (0, 0x2_0000u32, Error::Version),
        (4, u32::from(Operation::RETAIN.0), Error::Operation),
        (8, u32::MAX, Error::Length),
    ] {
        let mut bad = bytes;
        bad[i..i + 4].copy_from_slice(&val.to_le_bytes());
        let mut iter = Releases::new(&bad, 0).unwrap();
        assert_eq!(iter.next().unwrap().err(), Some(want));
        assert!(iter.next().is_none());
    }
    bytes[12..].fill(0);
    let release = Releases::new(&bytes, 0).unwrap().next().unwrap().unwrap();
    assert_eq!(release.objects().next(), Some(Err(Error::Object)));
}
