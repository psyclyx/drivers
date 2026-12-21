//! Publish, dispatch and retire a pre-registered call.
#![allow(missing_docs)]
use core::hint::black_box;
use criterion::{Criterion, criterion_group, criterion_main};
use fastrpc::Reply;
use hw::{BusAddr, NopHal, dma::HostDma};
use ipc_model::Queue;
use qcom_fastrpc::{
    Access, Attributes, Buffers, Config, Controller, Domain, Identity, Input, Method, Operation,
    Output, Record, Session, Slot, Space,
};
fn bench(c: &mut Criterion) {
    let h = NopHal;
    let id = Identity {
        client: 7,
        secondary: false,
        space: Space::Direct,
        access: Access {
            attach: true,
            ..Access::dynamic(Attributes(0))
        },
    };
    let mut records = [Record::EMPTY; 4];
    let mut slots = [Slot::new(
        0,
        HostDma::new([0; 4096], BusAddr(4096)),
        &mut records,
    )];
    let mut sessions = [Session::new(id)];
    let mut client = Controller::new(
        Buffers {
            slots: &mut slots,
            sessions: &mut sessions,
            regions: &mut [],
        },
        Config::LINUX,
    )
    .unwrap();
    client.start(&h).unwrap();
    let mut port = Queue::new(1, 64);
    let mut cycle = |op| {
        let t = client.begin(0, 5, op).unwrap();
        assert!(client.try_send(&mut port, &h, t).unwrap());
        port.outgoing.pop_front().unwrap();
        let mut reply = [0; fastrpc::LEGACY];
        Reply::normal(t.context(), 0).write(&mut reply).unwrap();
        port.incoming.push_back(reply.to_vec());
        client.poll(&mut port, &h).unwrap();
        client.retire(t).unwrap()
    };
    let inputs = [Input::Copy(&[0x23; 512])];
    let outputs = [Output::Copy(256)];
    cycle(Operation::Attach(Domain::Root));
    let op = Operation::Invoke(Method::new(35, 1, &inputs, &outputs));
    c.bench_function("fast_rpc_512_256", |b| {
        b.iter(|| black_box(cycle(black_box(op))));
    });
    cycle(Operation::Release);
    client.stop(&h).unwrap();
}
criterion_group!(benches, bench);
criterion_main!(benches);
