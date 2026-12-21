//! Direct reports through the FastRPC, GLINK, SMEM and IPCC drivers.
//! The test service methods and their argument order are synthetic.
//! Wire payloads and the shared report layout use the public ABIs.
use hw::{BusAddr, ByteSource, DmaBuffer, Kind};
use ipc::Packet;
use qcom_fastrpc::{
    Access, Buffers, Config, Controller, Domain, Identity, Input, Mapping, Method, Mode, Operation,
    Output, Record, Region, Session, Slot as RpcSlot, Space,
    pdr::{Service::AdspSensors, ServiceState},
};
use qcom_fastrpc_model::{Model as Dsp, Request as Call};
use qcom_glink_model::fixture::{self, Host, kind};
use qcom_see::{
    Command as Sensor, Rate, Request, Suid,
    direct::{
        Buffer, Change, Channel, Command, Method as Service, RECORD, Read, Reply, Slot, Stream,
        Token,
    },
};
use qcom_see_model::direct::Model as Hub;
use sim::Ctx;
const HANDLE: u32 = 39;
const FD: i32 = 7;
const TOKEN: Token = Token {
    handle: 51,
    kind: 4,
};
fn command() -> Stream<'static> {
    Stream::new(
        Request::new(
            Suid { low: 33, high: 44 },
            Sensor::Stream(Rate::millihertz(100_000).unwrap()),
        ),
        Some(TOKEN),
    )
}

#[derive(Clone, Copy)]
struct Profile {
    space: Space,
    reports: u32,
    bytes: u32,
}

const SIMPLE: Profile = Profile {
    space: Space::Direct,
    reports: 1,
    bytes: 2048,
};

fn invoke(
    hub: &mut Hub,
    addr: BusAddr,
    cfg: Profile,
    call: &Call,
    cx: &mut Ctx,
) -> Result<(), i32> {
    assert_eq!(call.message.handle, HANDLE);
    let channel = call.inputs[0].as_slice().u32_at(0);
    let method = match call.method() {
        11 => Service::Create,
        12 => Service::Configure(channel),
        13 => Service::Delete(channel),
        _ => panic!(),
    };
    let response = hub.call(method, &call.inputs[1]).unwrap();
    let result = match response {
        Reply::Created(id) => {
            let descriptor = hub.channel.unwrap();
            assert_eq!((descriptor.fd, descriptor.bytes), (FD, cfg.bytes));
            id
        }
        Reply::Accepted => {
            if let Some(sensor) = hub.streams.first() {
                assert_eq!(sensor.token, Some(TOKEN));
                assert_eq!(hub.offset, -8);
                let stream = sensor.id;
                let mut dma = vec![0; cfg.bytes as usize];
                let sample = 0x4000_0000u32.to_le_bytes();
                for event in 0..cfg.reports {
                    let offset = hub.slot * RECORD;
                    hub.sample(&mut dma, stream, 728 + i64::from(event), &sample)
                        .unwrap();
                    // The record's nonzero sequence is the ownership word.
                    let dst = addr.offset(offset as u64);
                    let report = &dma[offset..offset + RECORD];
                    cx.write(dst, &report[..12]);
                    cx.write(dst.offset(16), &report[16..]);
                    cx.write(dst.offset(12), &report[12..16]);
                }
            }
            0
        }
        Reply::Rejected(code) => return Err(code.cast_signed()),
    };
    call.output(cx, &result.to_le_bytes())
}
fn peer(s: &Host, cfg: Profile) {
    let mut dsp = Dsp::new(qcom_fastrpc_model::ModelConfig {
        space: cfg.space,
        ..Default::default()
    });
    let mut target = None;
    let mut hub = Hub::default();
    s.with_device(|glink, _| {
        glink.peer.respond_with_bus(move |cx, _, bytes| {
            let mapped = !dsp.maps.is_empty();
            let sent = dsp
                .send_with(cx, bytes, |req, bus| {
                    assert!(mapped);
                    invoke(&mut hub, target.unwrap(), cfg, req, bus)
                })
                .unwrap();
            assert!(sent);
            let req = dsp.history.last().unwrap();
            // Resolve only the address and bank actually received in the
            // successful process mapping. Never pass a physical address
            // from the host fixture to the sensor producer.
            if req.message.handle == fastrpc::service::PROCESS {
                if req.method() == 10 && !dsp.maps.is_empty() {
                    let fields = req.inputs[0].as_slice();
                    assert_eq!(fields.u32_at(4), FD.cast_unsigned());
                    assert_eq!(fields.u32_at(8), 0);
                    assert_eq!(fields.u32_at(12), Mode::Descriptor as u32);
                    let page = fastrpc::Page::parse(&req.inputs[1]).unwrap();
                    assert!(page.size() >= u64::from(cfg.bytes));
                    let iova = cfg.space.untag(page).unwrap();
                    assert!(target.replace(BusAddr(iova)).is_none());
                } else if req.method() == 11 && dsp.maps.is_empty() {
                    assert!(hub.channel.is_none());
                    assert!(target.take().is_some());
                }
            }
            if dsp.processes.is_empty() {
                assert!(target.is_none());
                assert!(hub.channel.is_none());
            }
            dsp.queue.pop_front()
        });
    });
}

async fn binding(
    s: &Host,
    port: &mut (impl Packet + ?Sized),
    rpc: &mut Controller<'_, '_, impl DmaBuffer>,
    channel: &mut Channel<'_>,
    op: Command<'_>,
) -> Result<(), Kind> {
    let mut bytes = [0; 128];
    let call = channel.prepare(s, op, &mut bytes).map_err(kind)?;
    let (method, id) = match call.method {
        Service::Create => (11, 0),
        Service::Configure(id) => (12, id),
        Service::Delete(id) => (13, id),
    };
    let arg = id.to_le_bytes();
    let inputs = [Input::Copy(&arg), Input::Copy(call.payload)];
    let method = Method::new(HANDLE, method, &inputs, &[Output::Copy(4)]);
    let job = rpc.begin(0, 1, Operation::Invoke(method)).map_err(kind)?;
    channel.submit(s, call.ticket).map_err(kind)?;
    let done = rpc.wait(port, s, job).await.map_err(kind)?;
    let reply = if done.status == 0 {
        let mut result = [0; 4];
        assert_eq!(rpc.output(job, 0, &mut result).unwrap(), 4);
        if call.method == Service::Create {
            Reply::Created(u32::from_le_bytes(result))
        } else {
            Reply::Accepted
        }
    } else {
        Reply::Rejected(done.status.cast_unsigned())
    };
    rpc.retire(job).map_err(kind)?;
    channel.complete(s, call.ticket, reply).map_err(kind)
}

async fn cycle(
    s: &Host,
    port: &mut (impl Packet + ?Sized),
    rpc: &mut Controller<'_, '_, impl DmaBuffer>,
    channel: &mut Channel<'_>,
    cfg: Profile,
    reset: bool,
) -> Result<(), Kind> {
    let mapping = Mapping::Memory {
        fd: FD,
        offset: 0,
        mode: Mode::Descriptor,
    };
    for op in [
        Operation::Attach(Domain::Sensors),
        Operation::Map {
            mapping,
            region: 0,
            alias: 0,
        },
    ] {
        let ticket = rpc.begin(0, 1, op).map_err(kind)?;
        rpc.wait(port, s, ticket)
            .await
            .map_err(kind)?
            .result()
            .map_err(kind)?;
        rpc.retire(ticket).map_err(kind)?;
    }
    let stream = command();
    for op in [
        Command::Create,
        Command::Configure(Change::Offset(-8)),
        Command::Configure(Change::Set(stream)),
    ] {
        binding(s, port, rpc, channel, op).await?;
    }
    assert!(!channel.can_unmap());
    let dma = rpc.descriptor(0, 0, FD).map_err(kind)?;
    for event in 0..cfg.reports {
        let Read::Event { lost, report } = channel.read(dma, s).map_err(kind)? else {
            panic!()
        };
        assert_eq!((lost, report.counter, report.token), (0, event + 1, TOKEN));
        assert_eq!(report.timestamp_ns, 728 + i64::from(event));
        assert_eq!(report.float(0).unwrap().scaled(1000), Some(2000));
    }
    assert_eq!(channel.read(dma, s), Ok(Read::Empty));

    if reset {
        rpc.report(AdspSensors, ServiceState::EarlyDown)
            .map_err(kind)?;
        assert!(rpc.descriptor(0, 0, FD).is_err());
        channel.lost(s);
        rpc.report(AdspSensors, ServiceState::Down).map_err(kind)?;
        assert_eq!(rpc.status(AdspSensors).map_err(kind)?.regions, 1);
        assert!(!channel.can_unmap());
        // A fresh service peer models confirmed quiescence and
        // retirement of every handle held by the old process.
        peer(s, cfg);
        rpc.report(AdspSensors, ServiceState::Up).map_err(kind)?;
        assert!(rpc.idle_descriptor(0, 0, FD).is_err());
        rpc.after_service_reset(s, AdspSensors, |_, _| panic!())
            .map_err(kind)?;
        channel.after_reset(s);
        return Ok(());
    }
    for op in [
        Command::Configure(Change::Remove(stream.id())),
        Command::Delete,
    ] {
        binding(s, port, rpc, channel, op).await?;
    }
    assert!(channel.can_unmap());
    for op in [Operation::Unmap(0), Operation::Release] {
        let ticket = rpc.begin(0, 1, op).map_err(kind)?;
        rpc.wait(port, s, ticket)
            .await
            .map_err(kind)?
            .result()
            .map_err(kind)?;
        rpc.retire(ticket).map_err(kind)?;
    }
    Ok(())
}
async fn session<D: DmaBuffer>(
    s: &Host,
    port: &mut (impl Packet + ?Sized),
    recover: bool,
    cfg: Profile,
    [data, metadata]: [D; 2],
) -> Result<(), Kind> {
    peer(s, cfg);
    let mut records = [Record::EMPTY; 8];
    let mut jobs = [RpcSlot::new(0, metadata, &mut records)];
    let mut regions = [Region::new(0, data, Some(FD))];
    let mut sessions = [Session::new(Identity {
        client: 7,
        secondary: false,
        space: cfg.space,
        access: Access {
            attach: true,
            static_process: false,
            dynamic: None,
            heap: false,
        },
    })
    .watch(AdspSensors)];
    let mut rpc = Controller::new(
        Buffers {
            sessions: &mut sessions,
            regions: &mut regions,
            slots: &mut jobs,
        },
        Config::LINUX,
    )
    .map_err(kind)?;
    rpc.start(s).map_err(kind)?;

    rpc.report(AdspSensors, ServiceState::Up).map_err(kind)?;
    for reset in [true, false] {
        if reset && !recover {
            continue;
        }
        let mut slots = [Slot::EMPTY; 2];
        let mut channel = Channel::new(
            &mut rpc.idle_descriptor(0, 0, FD).map_err(kind)?,
            s,
            Buffer::structured(FD, cfg.bytes),
            &mut slots,
        )
        .map_err(kind)?;
        if let Err(e) = cycle(s, port, &mut rpc, &mut channel, cfg, reset).await {
            channel.lost(s);
            assert!(!channel.can_unmap());
            rpc.after_reset(s);
            channel.after_reset(s);
            assert!(channel.can_unmap());
            assert!(rpc.into_buffers().is_ok());
            return Err(e);
        }
        assert!(channel.can_unmap());
    }
    rpc.stop(s).map_err(kind)?;
    assert!(rpc.into_buffers().is_ok());
    Ok(())
}
fn sweep(recover: bool) -> u64 {
    fixture::sweep(&async |s, plan| {
        fixture::exercise(s, plan, fastrpc::CHANNEL, async |link| {
            session(
                s,
                link,
                recover,
                SIMPLE,
                [s.alloc(4096, 4096), s.alloc(4096, 4096)],
            )
            .await
        })
        .await
    })
}
#[test]
fn shared_reports_and_removal() {
    let total = sweep(false);
    assert!(total > 45);
    println!("direct GLINK {total} accesses");
}
#[test]
fn protection_domain_reset_and_removal() {
    let total = sweep(true);
    assert!(total > 78);
    println!("PDR direct GLINK {total} accesses");
}

#[test]
fn translated_reports_after_process_reset() {
    use iommu::Prot;
    use qcom_dsp_dma_model::v500::{self, Transfer};
    use qcom_glink_model::{Model, ModelConfig};
    use sim::{DMA_BASE, DmaAccess, Sim};
    let s = Sim::new(
        Model::new(ModelConfig {
            echo: false,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let plan = probe::Removal::after(u64::MAX);
    let traffic = v500::fastrpc(&s, [Prot::RW; 2], |bank, loans| {
        let cfg = Profile {
            space: Space::Bank(bank),
            reports: 40,
            bytes: v500::SIZE,
        };
        let edge = fixture::exercise(&s, &plan, fastrpc::CHANNEL, async |link| {
            session(&s, link, true, cfg, loans).await
        });
        s.run_within(hw::time::ms(5000), edge)
            .expect("bounded edge")
            .unwrap();
    });
    for access in [DmaAccess::Read, DmaAccess::Write] {
        assert!(traffic.iter().any(|t| t.slot == 1 && t.access == access));
    }
    let reports: Vec<_> = traffic.into_iter().filter(|t| t.slot == 0).collect();
    // The 40th report crosses a page. Both pages must receive their
    // payload before the counter changes. Repeat after process recovery.
    assert_eq!(reports.len(), 2 * 121);
    let write = |offset, bytes| Transfer {
        slot: 0,
        access: DmaAccess::Write,
        offset,
        bytes,
    };
    for boot in reports.as_chunks::<121>().0 {
        assert_eq!(
            boot[117..],
            [
                write(4056, 12),
                write(4072, 24),
                write(4096, 64),
                write(4068, 4)
            ]
        );
    }
}
