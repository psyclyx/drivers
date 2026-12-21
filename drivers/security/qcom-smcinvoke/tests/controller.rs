//! Environment authority, data validation and reference management.
mod common;
use common::{CFG, DONE, UID, open};
use hw::{Bound, BusAddr, NopHal, dma::HostDma, time::ms};
use qcom_smcinvoke::{
    Call, Config, Controller, Error, Event, FEATURE, Fault, Invalid, Method, Received, Server,
    Service, Slot, State,
};
use qcom_smcinvoke_model::{Model, Reference, Step};
use qtee::{Counts, FEATURE_QTEE_ID, FEATURE_VERSION, Object, Operation, Status};
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
#[test]
fn kernel_environment_and_version() {
    let s = world();
    let mut table = [Slot::EMPTY; 2];
    let mut c = Controller::new(s.alloc(8192, 4096), &mut table, Config::kernel(4)).unwrap();
    let mut f = Model::new(&s);
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.config(), Config::kernel(4));
    assert!(s.run(c.open(&mut f, &s, FEATURE_VERSION)).is_err());
    assert_eq!(s.run(c.start(&mut f, &s)), Ok(DONE));
    assert_eq!(f.firmware.commands[0].objects, [Object::NULL]);
    assert_eq!(c.object(0), Ok(None));
    assert_eq!(
        s.run(c.open(&mut f, &s, UID)),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(f.calls.len(), 1);
    assert_eq!(s.run(c.open(&mut f, &s, FEATURE_VERSION)), Ok(DONE));
    let service = c.object(0).unwrap().unwrap();
    assert_eq!(
        s.run(c.feature(&mut f, &s, service, FEATURE_QTEE_ID)),
        Ok(DONE)
    );
    let version = c.version().unwrap();
    assert_eq!(
        (version.major(), version.minor(), version.patch()),
        (3, 2, 7)
    );
    assert_eq!(c.output_size(0), Ok(4));
    assert!(c.output(0, &mut [0; 3]).is_err());
    assert_eq!(s.run(c.retain(&mut f, &s, service)), Ok(DONE));
    assert_eq!(c.bindings().next().unwrap().2.object, 2);
    assert_eq!(s.run(c.release(&mut f, &s, service)), Ok(DONE));
    assert!(s.run(c.stop(&mut f, &s)).is_err());
    assert_eq!(s.run(c.release(&mut f, &s, service)), Ok(DONE));
    assert!(s.run(c.retain(&mut f, &s, service)).is_err());
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
    assert!(f.firmware.idle());
    assert_eq!(c.state(), State::Stopped);
    let d = c.into_buffers();
    s.with_bus(|bus| {
        assert!(
            bus.region(hw::DmaBuffer::bus_addr(&d))
                .iter()
                .all(|b| *b == 0)
        );
    });
}
#[test]
fn multiple_outputs_and_legacy_request_pages() {
    let s = world();
    let mut table = [Slot::EMPTY; 3];
    let mut c = Controller::new(
        s.alloc(12288, 4096),
        &mut table,
        Config {
            legacy: true,
            split: 8192,
            ..CFG
        },
    )
    .unwrap();
    let mut f = Model::new(&s);
    assert_eq!(s.run(c.start(&mut f, &s)), Ok(DONE));
    assert_eq!(s.run(c.open(&mut f, &s, UID)), Ok(DONE));
    let h = c.object(0).unwrap().unwrap();
    f.firmware.script.push_back(Step::Finish {
        status: Status::OK,
        values: vec![vec![9], vec![0x34; 12]],
        objects: vec![],
        releases: vec![],
    });
    let msg = [0xe7; 4080];
    let args = Call {
        input: &[&msg],
        output: &[32, 12],
        objects: &[],
    };
    assert_eq!(
        s.run(c.invoke(&mut f, &s, h, Operation(13), args)),
        Ok(DONE)
    );
    let request = &f.calls[2];
    assert_eq!(request.command, scm::service::INVOKE_LEGACY);
    assert_eq!(request.words()[1], 8192);
    assert_eq!(f.firmware.commands[2].values[0], msg);
    let mut dst = [0; 12];
    assert_eq!(c.output(1, &mut dst), Ok(12));
    assert_eq!(dst, [0x34; 12]);
    assert_eq!(c.output(0, &mut dst), Ok(1));
    assert_eq!((dst[0], dst[1]), (9, 0x34));
}
#[test]
fn handles_are_capabilities_with_reuse_protection() {
    let s = world();
    let mut table = [Slot::EMPTY; 2];
    let (mut c, mut f, h) = open(&s, &mut table);
    f.firmware.script.push_back(Step::Finish {
        status: Status::OK,
        values: vec![],
        objects: vec![Reference::New(FEATURE_VERSION)],
        releases: vec![],
    });
    assert_eq!(
        s.run(c.invoke(&mut f, &s, h, Operation(10), Call::default())),
        Ok(DONE)
    );
    let child = c.object(0).unwrap().unwrap();
    assert!(s.run(c.feature(&mut f, &s, h, 1)).is_err());
    assert_eq!(s.run(c.feature(&mut f, &s, child, 1)), Ok(DONE));
    assert_eq!(
        s.run(c.open(&mut f, &s, UID)),
        Err(Error::Invalid(Invalid::Table))
    );
    assert_eq!(s.run(c.release(&mut f, &s, child)), Ok(DONE));
    assert_eq!(s.run(c.open(&mut f, &s, FEATURE_VERSION)), Ok(DONE));
    let replacement = c.object(0).unwrap().unwrap();
    assert_ne!(child, replacement);
    assert!(s.run(c.feature(&mut f, &s, child, 1)).is_err());
    assert!(
        s.run(c.invoke(&mut f, &s, replacement, Operation(10), Call::default()))
            .is_err()
    );
    for handle in [replacement, h] {
        assert_eq!(s.run(c.release(&mut f, &s, handle)), Ok(DONE));
    }
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
    assert!(f.firmware.idle());
}
#[test]
fn policy_and_length_preflight_happen_before_dispatch() {
    let s = world();
    let mut table = [Slot::EMPTY; 3];
    let (mut c, mut f, h) = open(&s, &mut table);
    for op in [
        Operation::RELEASE,
        Operation::RETAIN,
        Operation(14),
        Operation(7),
    ] {
        assert!(s.run(c.invoke(&mut f, &s, h, op, Call::default())).is_err());
    }
    for output in [4096, u32::MAX] {
        let args = Call {
            input: &[b"abc"],
            output: &[output],
            objects: &[],
        };
        assert!(s.run(c.invoke(&mut f, &s, h, Operation(7), args)).is_err());
    }
    assert!(c.bind(15).is_err());
    assert_eq!(f.calls.len(), 2);
    assert_eq!(c.event(), Some(DONE));
    assert_eq!(c.object(0), Ok(Some(h)));
}
#[test]
fn operation_failure_never_becomes_a_busy_retry() {
    let s = world();
    let mut table = [Slot::EMPTY; 2];
    let (mut c, mut f, h) = open(&s, &mut table);
    f.firmware.script.push_back(Step::result(Status::BUSY));
    let request = s.run(c.release(&mut f, &s, h));
    assert_eq!(request, Ok(Event::Complete(Status::BUSY)));
    assert_eq!(f.calls.len(), 3);
    assert_eq!(c.bindings().next().unwrap().2.object, 1);
    assert!(c.output_size(0).is_err());
    assert_eq!(s.run(c.release(&mut f, &s, h)), Ok(DONE));
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
}
#[test]
fn malformed_response_never_expands_output_or_changes_a_handle() {
    for (word, value) in [(0, 1), (3, 0), (5, 0xff0), (6, 5)] {
        let s = world();
        let mut table = [Slot::EMPTY; 2];
        let (mut c, mut f, h) = open(&s, &mut table);
        f.firmware.corrupt = Some((word, value));
        f.firmware.script.push_back(Step::Finish {
            status: Status::OK,
            values: vec![vec![7]],
            objects: vec![],
            releases: vec![],
        });
        let args = Call {
            input: &[b"abc"],
            output: &[4],
            objects: &[],
        };
        assert!(matches!(
            s.run(c.invoke(&mut f, &s, h, Operation(7), args)),
            Err(Error::Device(Fault::Message(_)))
        ));
        assert_eq!(c.state(), State::Failed);
        assert!(c.output(0, &mut [0; 12]).is_err());
        assert!(s.run(c.drive(&mut f, &s)).is_err());
        c.after_reset(&s);
        assert_eq!(c.bindings().count(), 0);
    }
}
#[test]
fn policy_and_partition_validation() {
    let fail =
        |cfg| Controller::new(HostDma::new(vec![0; 8192], BusAddr(0x1000)), &mut [], cfg).is_err();
    for split in [0, 1, 8191, 8192, usize::MAX] {
        assert!(fail(Config { split, ..CFG }));
    }
    let mut bad = CFG;
    bad.timeouts.busy = Bound::new(ms(1), ms(0));
    assert!(fail(bad));
    assert!(fail(Config {
        services: &[FEATURE, FEATURE],
        ..CFG
    }));
    assert!(fail(Config {
        servers: &[Server {
            id: 15,
            methods: &[]
        }],
        ..CFG
    }));
    let invalid = Method {
        operation: Operation::REGISTER,
        counts: Counts::packed(0x1000),
        received: &[Received::Remote(777)],
    };
    for method in [
        invalid,
        Method {
            operation: Operation::RELEASE,
            received: &[],
            ..invalid
        },
        Method {
            received: &[],
            ..invalid
        },
    ] {
        let services = [Service {
            uid: UID,
            methods: &[method],
        }];
        assert!(
            Controller::new(
                HostDma::new(vec![0; 8192], BusAddr(4096)),
                &mut [],
                Config {
                    services: &services,
                    servers: &[],
                    ..CFG
                }
            )
            .is_err()
        );
    }
}
#[test]
fn futures_are_send() {
    let s = world();
    let mut slots = [Slot::EMPTY; 1];
    let (_client, _model, handle) = open(&s, &mut slots);
    let mut slots = [Slot::EMPTY; 1];
    let mut c = Controller::new(
        HostDma::new(vec![0; 8192], BusAddr(0x1000)),
        &mut slots,
        CFG,
    )
    .unwrap();
    let mut f = scm_model::Model::default();
    {
        let f = c.start(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.open(&mut f, &NopHal, UID);
        hw::testing::assert_send(&f);
        println!("open {}", size_of_val(&f));
    }
    {
        let f = c.invoke(&mut f, &NopHal, handle, Operation(12), Call::default());
        hw::testing::assert_send(&f);
        println!("invoke {}", size_of_val(&f));
    }
    {
        let f = c.answer(&mut f, &NopHal, &[], &[]);
        hw::testing::assert_send(&f);
        println!("answer {}", size_of_val(&f));
    }
    {
        let f = c.drive(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("drive {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut f, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

proptest::proptest! {
    #[test]
    fn synthetic_buffer_lengths_match_produced_bytes(bytes in proptest::collection::vec(proptest::num::u8::ANY, 0..192), extra in 0..4096u32){
        let s=world();
        let mut slots=[Slot::EMPTY;1];
        let (mut c,mut f,h)=open(&s,&mut slots);
        f.firmware.script.push_back(Step::Finish{status:Status::OK,values:vec![bytes.clone()],objects:vec![],releases:vec![]});
        let args=Call{input:&[b"hello"],output:&[(bytes.len() as u32) + extra],..Call::default()};
        let res=s.run(c.invoke(&mut f,&s,h,Operation(7),args));
        if res.is_ok() {
            proptest::prop_assert_eq!(res,Ok(DONE));
            proptest::prop_assert_eq!(c.output_size(0),Ok(bytes.len()));
            let mut result = [0;192];
            proptest::prop_assert_eq!(c.output(0,&mut result),Ok(bytes.len()));
            proptest::prop_assert_eq!(&result[..bytes.len()], &bytes[..]);
            proptest::prop_assert!(c.version().is_err());
        } else {
            proptest::prop_assert_eq!(f.calls.len(),2);
            proptest::prop_assert!(bytes.len()+extra as usize>4000);
        }
    }
}
