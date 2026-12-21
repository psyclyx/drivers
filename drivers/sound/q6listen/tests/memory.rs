//! DMA ownership, packed calibration, topology and model registration.
mod common;
use common::{
    LAB, OPEN, PARAM, Pool, REMOVE, S, SECOND, SOUND, T, TABLES, cfg, host, model, ops, sink,
};
use hw::{BusAddr, DmaBuffer, dma::HostDma};
use q6::{
    Id, Layout,
    lsm::{Layout as Header, Open, Property, Record, opcode as op},
};
use q6listen::{Block, Command, Controller, Error, Fault, Invalid, Model, Role, State, Window};
use q6listen_model::{Fault as Inject, Port};
fn bytes(address: u64, n: usize) -> HostDma<Vec<u8>> {
    HostDma::new(vec![0; n], BusAddr(address))
}
#[test]
fn malformed_or_aliased_allocations_rejected_before_traffic() {
    for (a, n) in [(0, 0), (4097, 4096), (0, 3000), (u64::MAX - 4095, 4096)] {
        assert!(Window::new(bytes(a, n), Role::Sound).is_err());
    }
    let mut scratch = [0; 128];
    let mut windows = [
        Window::new(bytes(4096, 8192), Role::Tables).unwrap(),
        Window::new(bytes(8192, 4096), Role::LookAhead).unwrap(),
    ];
    assert!(Controller::new(cfg(), &mut windows, &mut [], &mut scratch).is_err());
    for quantum in [0, 16, 96, 8192] {
        let mut config = cfg();
        config.quantum = quantum;
        assert!(Controller::control_only(config, &mut scratch).is_err());
    }
    assert!(Controller::control_only(cfg(), &mut scratch[..27]).is_err());
    let mut c = Controller::new(cfg(), &mut windows[..1], &mut [], &mut scratch).unwrap();
    let s = host();
    c.start(&s).unwrap();
    *c.local(0).unwrap() = bytes(0, 4096);
    assert_eq!(
        c.bind(&mut Port(&s), sink).validate(S, Command::Map(0)),
        Err(Error::Invalid(Invalid::Memory))
    );
    assert_eq!(ops(&s).len(), 0);
}
#[test]
fn custom_topologies_and_calibration_have_different_routes() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.start(&s, cfg());
    let mut params = [0; 32];
    let record = Record {
        id: PARAM,
        property: Property::Endpoint(44, 9),
    };
    let n = record.encode(Header::V3, &mut params).unwrap();
    let table = c.local(TABLES).unwrap();
    table.write_bytes(0, &[11; 21]);
    table.write_bytes(64, &params[..n]);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client.execute(&s, S, Command::Map(TABLES)).await.unwrap();
        let topologies = Command::Topologies(Block::prefix(TABLES, 21));
        assert!(client.validate(T, topologies).is_err());
        client.execute(&s, S, topologies).await.unwrap();
        client.execute(&s, S, OPEN).await.unwrap();
        let block = Block {
            index: TABLES,
            offset: 64,
            bytes: n as u32,
        };
        client
            .execute(&s, S, Command::External(block))
            .await
            .unwrap();
        assert!(
            client
                .validate(
                    S,
                    Command::External(Block {
                        offset: u32::MAX,
                        ..block
                    })
                )
                .is_err()
        );
        assert!(
            client
                .validate(S, Command::External(Block { offset: 1, ..block }))
                .is_err()
        );
        s.with_device(|m, _| {
            assert_eq!(m.topologies, [11; 21]);
            assert_eq!(m.session(S).parameter(PARAM).unwrap(), &params[16..n]);
            let sent = &m.link.requests;
            assert_eq!(
                (sent[0].header.source.port, sent[0].header.destination.port),
                (0, 2)
            );
            assert_eq!(
                (sent[1].header.source.port, sent[1].header.destination.port),
                (0x202, 0)
            );
            assert_eq!(sent[3].header.destination.port, 0x202);
        });
        client.shutdown(&s, S).await.unwrap();
    });
    assert!(c.local(TABLES).is_ok());
}
#[test]
fn multiple_models_per_stage_and_ordered_deregistration() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.open(&s);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client
            .load(&s, S, SOUND, model(0, 42), &[9; 131])
            .await
            .unwrap();
        let before = ops(&s);
        assert_eq!(
            client.load(&s, S, SECOND, model(0, 42), &[1]).await,
            Err(Error::Invalid(Invalid::Model))
        );
        assert!(client.load(&s, S, SECOND, model(2, 1), &[1]).await.is_err());
        assert!(client.load(&s, S, SECOND, model(1, 1), &[]).await.is_err());
        assert!(
            client
                .load(&s, S, SECOND, model(1, 1), &[1; 8192])
                .await
                .is_err()
        );
        assert_eq!(ops(&s), before);
        client
            .load(&s, S, SECOND, model(1, 0), &[10; 126])
            .await
            .unwrap();
        assert_eq!(client.controller().stream(S).models, 2);
        assert!(client.validate(S, Command::Unmap(SOUND)).is_err());
        assert!(client.validate(S, Command::Close).is_err());
        client.unload(&s, S, SECOND).await.unwrap();
        s.with_device(|m, _| assert_eq!(m.session(S).parameter(REMOVE).unwrap().len(), 0));
        client.unload(&s, S, SOUND).await.unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.session(S).parameter(REMOVE).unwrap(), 42u32.to_le_bytes());
        });
        client.shutdown(&s, S).await.unwrap();
    });
    c.stop(&s).unwrap();
    assert!(s.with_device(|m, _| m.session(S).clean()));
}
#[test]
fn multi_model_limit_excludes_the_ordinary_model() {
    let s = host();
    let mut windows = core::array::from_fn::<_, 10, _>(|_| {
        Window::new(s.alloc(4096, 4096), Role::Sound).unwrap()
    });
    let mut scratch = [0; 128];
    let mut c = Controller::new(cfg(), &mut windows, &mut [], &mut scratch).unwrap();
    c.start(&s).unwrap();
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client.execute(&s, S, OPEN).await.unwrap();
        for i in 0..9 {
            client
                .load(&s, S, i, model(0, i as u32), &[1, 2, 3, 4])
                .await
                .unwrap();
        }
        assert_eq!(client.controller().stream(S).models, 9);
        assert!(client.load(&s, S, 9, model(0, 10), &[1]).await.is_err());
        client.unload(&s, S, 1).await.unwrap();
        client.load(&s, S, 9, model(0, 10), &[1]).await.unwrap();
        client.shutdown(&s, S).await.unwrap();
    });
}
#[test]
fn legacy_graph_registers_more_than_64k_bytes() {
    let s = host();
    let mut windows = [Window::new(s.alloc(17 * 4096, 4096), Role::Sound).unwrap()];
    let mut scratch = [0; 128];
    let mut config = cfg();
    config.layout = Layout::Legacy;
    let mut c = Controller::new(config, &mut windows, &mut [], &mut scratch).unwrap();
    c.start(&s).unwrap();
    let data = vec![0xb5; 65_539];
    let register = Id::new(2, 3);
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        client
            .execute(&s, S, Command::Open(Open::Topology(3)))
            .await
            .unwrap();
        assert!(client.load(&s, S, 0, model(0, 0), &data).await.is_err());
        let image = Model::Graph {
            stage: 0,
            register,
            deregister: Id::new(2, 4),
            id: 0,
        };
        client.load(&s, S, 0, image, &data).await.unwrap();
        assert_eq!(ops(&s), [op::OPEN_V2, op::MAP, op::SET_V2]);
        s.with_device(|m, _| assert_eq!(m.session(S).parameter(register), Some(data.as_slice())));
        client.shutdown(&s, S).await.unwrap();
    });
}
#[test]
fn uncertain_map_pins_window_until_reset() {
    for fault in [Inject::Gone, Inject::Zero, Inject::Short] {
        let s = host();
        let mut pool = Pool::new(&s);
        let mut c = pool.start(&s, cfg());
        s.with_device(|m, _| m.link.inject(op::MAP, fault));
        assert!(
            s.run(
                c.bind(&mut Port(&s), sink)
                    .execute(&s, S, Command::Map(LAB))
            )
            .is_err()
        );
        assert_eq!(c.state(), State::Failed);
        assert!(c.local(LAB).is_err());
        assert!(c.window(LAB).unwrap().assigned());
        s.with_device(|m, _| *m = q6listen_model::Model::default());
        c.after_reset(&s);
        assert!(c.local(LAB).is_ok());
    }
}
#[test]
fn duplicate_handle_is_a_terminal_fault() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.start(&s, cfg());
    s.run(
        c.bind(&mut Port(&s), sink)
            .execute(&s, S, Command::Map(LAB)),
    )
    .unwrap();
    let handle = c.window(LAB).unwrap().handle().unwrap();
    s.with_device(|m, _| m.next_handle(handle.get()));
    assert_eq!(
        s.run(
            c.bind(&mut Port(&s), sink)
                .execute(&s, T, Command::Map(TABLES))
        ),
        Err(Error::Device(Fault::Identity))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(c.local(LAB).is_err() && c.local(TABLES).is_err());
    s.with_device(|m, _| *m = q6listen_model::Model::default());
    c.after_reset(&s);
    assert!(c.local(LAB).is_ok() && c.local(TABLES).is_ok());
}
#[test]
fn explicit_rejections_preserve_retryable_ownership() {
    let s = host();
    let mut pool = Pool::new(&s);
    let mut c = pool.open(&s);
    s.with_device(|m, _| m.link.inject(op::MAP, Inject::Reject(8)));
    assert_eq!(
        s.run(
            c.bind(&mut Port(&s), sink)
                .execute(&s, S, Command::Map(TABLES))
        ),
        Err(Error::Device(Fault::Status(8)))
    );
    assert!(!c.window(TABLES).unwrap().assigned());
    s.run(async {
        let mut port = Port(&s);
        let mut client = c.bind(&mut port, sink);
        s.with_device(|m, _| m.link.inject(op::SET_V3, Inject::Reject(3)));
        assert!(client.load(&s, S, SOUND, model(1, 7), &[7]).await.is_err());
        let window = client.controller().window(SOUND).unwrap();
        assert!(window.assigned() && window.registered().is_none());
        client
            .execute(&s, S, Command::Register(SOUND))
            .await
            .unwrap();
        s.with_device(|m, _| m.link.inject(op::SET_V3, Inject::Reject(5)));
        assert!(client.shutdown(&s, S).await.is_err());
        assert_eq!(
            client.controller().window(SOUND).unwrap().registered(),
            Some(model(1, 7))
        );
        s.with_device(|m, _| m.link.inject(op::UNMAP, Inject::Reject(5)));
        assert!(client.shutdown(&s, S).await.is_err());
        assert_eq!(client.controller().stream(S).models, 0);
        assert!(client.controller().window(SOUND).unwrap().assigned());
        client.shutdown(&s, S).await.unwrap();
    });
    assert!(c.local(SOUND).is_ok());
}
