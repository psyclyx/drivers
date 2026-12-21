//! AVCS discovery, DMA registration and module parameters.
mod common;
use common::{encode, words};
use q6::{
    Command, Error, Get, Id, Layout, Parameter, Parameters, Raw, Reply, Service, Set, Target,
    Values,
    asm::Stream,
    avcs::{Build, Firmware, Query, Topologies, ready},
    memory::{External, Handle, Map, Pool, Region, Unmap, opcodes},
};
#[test]
fn discover_service_apis() {
    let (cmd, buf) = encode(&Query::Version);
    assert_eq!(buf.len(), 0);
    assert_eq!(cmd.service, Service::Core);
    assert_eq!(cmd.opcode, 0x1292c);
    assert_eq!(cmd.reply, Reply::Service(0x1292d));
    let state = encode(&Query::State).0;
    assert_eq!(state.opcode, 0x1290c);
    assert_eq!(ready(&[0; 4]), Ok(false));
    assert_eq!(ready(&[0, 0, 0, 1]), Ok(true));
    let bytes = words(&[4, 1, 8, 2, 3, 4, 2, 0, 7, 1, 1, 99, 8, 3]);
    let fw = Firmware::parse(&bytes).unwrap();
    assert_eq!(
        fw.build,
        Build {
            major: 4,
            minor: 1,
            branch: 8,
            subbranch: 2
        }
    );
    assert_eq!(fw.services().len(), 3);
    assert_eq!(fw.api(Service::Asm).unwrap().version, 1);
    assert_eq!(fw.api(Service::Adm), None);
    for n in 0..bytes.len() {
        assert_eq!(Firmware::parse(&bytes[..n]), Err(Error::Length));
    }
    assert_eq!(Firmware::parse(&[255; 332]), Err(Error::Length));
}
#[test]
fn map_64bit_regions_and_release_handle() {
    let regions = [
        Region {
            address: 0x1234_0000_a000,
            bytes: 8192,
        },
        Region {
            address: 0x1234_0000_c000,
            bytes: 4096,
        },
    ];
    let expected = words(&[0x0002_0003, 1, 0xa000, 0x1234, 8192, 0xc000, 0x1234, 4096]);
    for (service, base) in [
        (Service::Core, 0x12924),
        (Service::Afe, 0x100ea),
        (Service::Asm, 0x10d92),
        (Service::Adm, 0x10322),
        (Service::Lsm, 0x12a7f),
    ] {
        assert_eq!(opcodes(service), [base, base + 1, base + 2]);
        let (cmd, b) = encode(&Map {
            service,
            pool: Pool::Shared,
            virtual_address: true,
            regions: &regions,
        });
        assert_eq!(cmd.service, service);
        assert_eq!(cmd.opcode, base);
        assert_eq!(cmd.reply, Reply::Service(base + 1));
        assert_eq!(b, expected);
        let handle = Handle::parse(service, &[5, 4, 3, 2]).unwrap();
        let (cmd, b) = encode(&Unmap { handle });
        assert_eq!(cmd.opcode, base + 2);
        assert_eq!(cmd.reply, Reply::Basic);
        assert_eq!(b, [5, 4, 3, 2]);
        assert_eq!(Handle::parse(service, &[0; 4]), Err(Error::Handle));
    }
}
#[test]
fn range_limit_and_discontinuity() {
    let p = Region {
        address: 0x1000,
        bytes: 4096,
    };
    let last = Region {
        address: u64::MAX - 4095,
        bytes: 4096,
    };
    assert_eq!(last.check(), Err(Error::Address));
    assert!(!last.contains(last));
    assert_eq!(last.subrange(0, 1), None);
    assert_eq!(p.subrange(0, 0), None);
    assert_eq!(p.subrange(4095, 2), None);
    assert_eq!(
        p.subrange(4095, 1),
        Some(Region {
            address: 0x1fff,
            bytes: 1
        })
    );
    assert!(p.overlaps(p));
    assert!(!p.overlaps(Region {
        address: 0x2000,
        bytes: 128
    }));
    assert!(p.overlaps(Region {
        address: 0x1fff,
        bytes: 128
    }));
    assert!(!p.overlaps(Region {
        address: 0x1000,
        bytes: 0
    }));
    assert!(p.contains(Region {
        address: 0x1fff,
        bytes: 1
    }));
    assert!(!p.contains(Region {
        address: 0x1fff,
        bytes: 2
    }));
    assert!(!p.contains(Region {
        address: 0x1001,
        bytes: 0
    }));
    let map = Map {
        service: Service::Afe,
        pool: Pool::Shared,
        virtual_address: true,
        regions: &[p, p],
    };
    let mut b = [0; 48];
    assert_eq!(map.encode(&mut b), Err(Error::Address));
    assert_eq!(
        Map {
            regions: &[],
            ..map
        }
        .encode(&mut b),
        Err(Error::Length)
    );
    assert_eq!(
        Region {
            address: p.address + 1,
            ..p
        }
        .check(),
        Err(Error::Alignment)
    );
    assert_eq!(Region { bytes: 4092, ..p }.check(), Err(Error::Alignment));
}
fn external(s: Service) -> External {
    External {
        handle: Handle::new(s, 0x100).unwrap(),
        data: Region {
            address: 0x4_0000_2000,
            bytes: 64,
        },
    }
}
#[test]
fn topology_and_out_of_band_records() {
    for (svc, op) in [
        (Service::Core, 0x12923),
        (Service::Adm, 0x10335),
        (Service::Asm, 0x10dbe),
        (Service::Afe, 0x100f8),
    ] {
        let (cmd, b) = encode(&Topologies::Add(external(svc)));
        assert_eq!(cmd.service, svc);
        assert_eq!(cmd.opcode, op);
        assert_eq!(b, words(&[0x2000, 4, 0x100, 64]));
    }
    assert_eq!(encode(&Topologies::RemoveAll).1, words(&[0, 0, 0, 0, 2]));
    assert_eq!(
        encode(&Topologies::Remove(external(Service::Core))).1,
        words(&[0x2000, 4, 0x100, 64, 1])
    );
    let set = Set {
        target: Target::Afe,
        layout: Layout::Legacy,
        values: Values::External(external(Service::Afe)),
    };
    let (cmd, b) = encode(&set);
    assert_eq!(cmd.opcode, 0x100f3);
    assert_eq!(b, words(&[64, 0x2000, 4, 0x100]));
    let invalid = Set {
        target: Target::Stream(Stream::new(1, 2).unwrap()),
        ..set
    };
    assert_eq!(invalid.encode(&mut [0; 24]), Err(Error::Handle));
}
#[test]
fn parameter_layouts_and_observable_reply_bounds() {
    let id = Id::new(0x11021, 0x10204);
    let value = 42u32.to_le_bytes();
    let p = Parameter { id, data: &value };
    for (target, op, src, dest) in [
        (Target::Port(0x1034), [0x100ef, 0x100fa], 0, 0),
        (
            Target::Device {
                port: 0x1034,
                copp: 2,
            },
            [0x10328, 0x1035d],
            0x1034,
            2,
        ),
        (
            Target::Stream(Stream::new(4, 2).unwrap()),
            [0x10da1, 0x1320d],
            0x402,
            0x402,
        ),
    ] {
        for (i, layout) in [Layout::Legacy, Layout::Instances].into_iter().enumerate() {
            let set = Set {
                target,
                layout,
                values: Values::Inline(&[p, p]),
            };
            let (cmd, b) = encode(&set);
            assert_eq!(
                (cmd.opcode, cmd.source, cmd.destination),
                (op[i], src, dest)
            );
            let start = if matches!(target, Target::Port(_)) && layout == Layout::Instances {
                20
            } else {
                16
            };
            let records = &b[start..];
            assert_eq!(
                Parameters::new(layout, records).collect::<Vec<_>>(),
                [Ok(p), Ok(p)]
            );
            assert_eq!(
                encode(&Set {
                    values: Values::Packed(records),
                    ..set
                }),
                (cmd, b.clone())
            );
            let get = Get {
                target,
                layout,
                id,
                max_bytes: 4,
            };
            let (_, encoded) = encode(&get);
            assert!(encoded.len() >= 12 + layout.bytes());
            let mut response = vec![0; 4];
            response.extend_from_slice(&records[..layout.bytes() + value.len()]);
            assert_eq!(get.response(&response), Ok(Ok(value.as_slice())));
            assert_eq!(get.response(&words(&[3])), Ok(Err(3)));
            assert_eq!(
                Get {
                    max_bytes: 3,
                    ..get
                }
                .response(&response),
                Err(Error::Length)
            );
            response[4] ^= 1;
            assert_eq!(get.response(&response), Err(Error::Field));
        }
    }
}
#[test]
fn instance_id_and_reserved_bits() {
    let id = Id {
        module: 1,
        instance: 2,
        parameter: 3,
    };
    let p = Parameter {
        id,
        data: &[7, 8, 9],
    };
    let mut b = [0; 19];
    assert_eq!(p.encode(Layout::Legacy, &mut b), Err(Error::Version));
    assert_eq!(p.encode(Layout::Instances, &mut b), Ok(19));
    assert_eq!(Parameter::parse(Layout::Instances, &b), Ok((p, &[][..])));
    b[6] = 1;
    let mut iter = Parameters::new(Layout::Instances, &b);
    assert_eq!(iter.next(), Some(Err(Error::Field)));
    assert_eq!(iter.next(), None);
    assert_eq!(iter.next(), None);
    assert_eq!(
        Parameter::parse(Layout::Legacy, &[0xff; 12]),
        Err(Error::Field)
    );
    let get = Get {
        target: Target::Port(1),
        layout: Layout::Legacy,
        id: Id::new(1, 3),
        max_bytes: 65524,
    };
    assert_eq!(get.encode(&mut [0; 64]), Err(Error::Length));
}
#[test]
fn raw_extension_keeps_exact_bytes_and_ports() {
    let raw = Raw {
        service: Service::Lsm,
        source: 5,
        destination: 9,
        opcode: 6,
        reply: Reply::Event(7),
        payload: &[1, 2, 3],
    };
    let (cmd, b) = encode(&raw);
    assert_eq!(b, [1, 2, 3]);
    assert_eq!(
        (cmd.source, cmd.destination, cmd.opcode, cmd.reply),
        (5, 9, 6, Reply::Event(7))
    );
}
