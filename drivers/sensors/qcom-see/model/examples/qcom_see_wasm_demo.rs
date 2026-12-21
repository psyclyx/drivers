//! Discover a synthetic sensor, subscribe, read one vector and drain.
use binary32::Binary32;
use qcom_see::{
    Buffers, Command, Config, Controller, Data, Notice, Rate, Request, Slot, Suid,
    directory::{Directory, Entry as Selection, Until},
    event::Schema,
    request::Lookup,
    wire,
};
use qcom_see_model::{Model, ModelConfig, Sensor};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut peer = Model::new(ModelConfig {
        early: true,
        ..ModelConfig::default()
    });
    peer.register(Sensor::new(Suid { low: 9, high: 11 }, "accel"))
        .unwrap();
    let mut request = [0; wire::REQUEST_BYTES];
    let mut packet = [0; wire::JUMBO_BYTES];
    let mut slots = [Slot::EMPTY];
    let mut client = Controller::new(
        Buffers {
            request: &mut request,
            packet: &mut packet,
            subscriptions: &mut slots,
        },
        Config::LINUX,
    )
    .unwrap();
    let mut ids = [Suid::DIRECTORY];
    let mut selections = [Selection::new(
        Lookup {
            data_type: "accel",
            updates: false,
            default_only: true,
        },
        &mut ids,
    )];
    let mut directory = Directory::new(&mut selections).unwrap();
    sim.run(client.start(&mut peer, &sim, &mut |_| {})).unwrap();
    sim.run(directory.register(&mut client, &mut peer, &sim, &mut |_| {}))
        .unwrap();
    sim.run(directory.wait(
        &mut client,
        &mut peer,
        &sim,
        Until::Discovered,
        Config::LINUX.timeouts.response,
        &mut |_| {},
    ))
    .unwrap();
    let suid = directory.get(&client, "accel").unwrap().ids[0];
    let rate = Rate::millihertz(100_000).unwrap();
    let mut vector = None;
    let mut dispatch = |notice: Notice<'_>| {
        if let Notice::Event(e) = notice
            && let Data::Sample(sample) = e.decode(Schema::Standard).unwrap()
        {
            vector = Some(sample.data.scaled::<3>(1000).unwrap());
        }
    };
    sim.run(client.execute(
        &mut peer,
        &sim,
        Request::new(suid, Command::Stream(rate)),
        &mut dispatch,
    ))
    .unwrap();
    let values = [1000, -1250, 9500].map(|n| Binary32::from_scaled(n, 1000).unwrap());
    assert!(peer.sample(suid, 100, &values).unwrap());
    sim.run(client.flush(&mut peer, &sim, suid, &mut dispatch))
        .unwrap();
    sim.run(client.shutdown(&mut peer, &sim, &mut dispatch))
        .unwrap();
    assert_eq!(vector, Some([1000, -1250, 9500]));
    println!("Acceleration in mm/s² {:?}", vector.unwrap());
    shared_reports(&sim, suid, rate);
}

fn shared_reports(sim: &Sim<FlatRegs>, suid: Suid, rate: Rate) {
    use hw::dma::HostDma;
    use qcom_see::direct::{
        Buffer, Change, Channel, Command as Call, Read, Slot as Entry, Stream, Token,
    };
    use qcom_see_model::direct;
    let mut dma = HostDma::new([0; 1024], DMA_BASE);
    let mut slots = [Entry::EMPTY];
    let mut service = direct::Model::default();
    let mut c = Channel::new(&mut dma, sim, Buffer::structured(3, 1024), &mut slots).unwrap();
    let request = Request::new(suid, Command::Stream(rate));
    let stream = Stream::new(
        request,
        Some(Token {
            handle: 41,
            kind: 1,
        }),
    );
    let issue = |c: &mut Channel<'_>, service: &mut direct::Model, command: Call<'_>| {
        let mut data = [0; 128];
        let invocation = c.prepare(sim, command, &mut data).unwrap();
        c.submit(sim, invocation.ticket).unwrap();
        let reply = service.call(invocation.method, invocation.payload).unwrap();
        c.complete(sim, invocation.ticket, reply).unwrap();
    };
    issue(&mut c, &mut service, Call::Create);
    issue(&mut c, &mut service, Call::Configure(Change::Set(stream)));
    let value = Binary32::from_scaled(9_500, 1000).unwrap();
    let mut data = [0; 12];
    data[8..].copy_from_slice(&value.to_bits().to_le_bytes());
    service
        .sample(dma.bytes_mut(), stream.id(), 4000, &data)
        .unwrap();
    let Read::Event { lost, report } = c.read(&dma, sim).unwrap() else {
        panic!()
    };
    assert_eq!(lost, 0);
    assert_eq!(report.float(2), Some(value));
    println!(
        "Direct sample {} at {} ns",
        report.counter, report.timestamp_ns
    );
    issue(
        &mut c,
        &mut service,
        Call::Configure(Change::Remove(stream.id())),
    );
    issue(&mut c, &mut service, Call::Delete);
    assert!(c.can_unmap());
}
