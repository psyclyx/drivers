//! Packet loss plus the common register removal, fence and DMA audits
//! for the production SCM and QRTR over GLINK, SMEM and IPCC adapters.
mod common;
use common::{BOUND, CFG, OPEN, allocate, fixture, io, volumes};
use hw::BusAddr;
use qcom_qrtr_model::fixture::{self as router, kind};
use qcom_rmtfs::{Buffer, Config, Controller, Error, Progress, SERVICE, Sharing};
use qcom_rmtfs_model::{Disk, Model, packet};
use qcom_scm_model::fixture as secure;
use qmi::{
    Message,
    rmtfs::{Direction, Entry, MAX_REQUEST, Request, Response, SECTOR},
};
use qtee_shmbridge::{Config as Profile, Controller as Bridge, Slot};
use scm::memory::{HLOS, MSS_MSA, READ, Region};
use scm_model::Assignment;

fn direct(k: usize) -> (usize, Result<(), Error>) {
    fixture!(r);
    r.socket.vanish_at(k);
    r.start().unwrap();
    let result = (|| {
        let entries = [r.entry(2, 0, 1)];
        for request in [
            OPEN,
            allocate(512),
            io(0, Direction::Write, &entries, false),
            Request::Close(0),
        ] {
            r.submit(request);
            if r.service()? == Progress::More {
                assert!(matches!(r.service()?, Progress::Replied(_)));
            }
            r.socket.outgoing.pop_front().unwrap();
        }
        Ok(())
    })();
    if result.is_err() {
        r.c.disconnect(r.s).unwrap();
    }
    r.stop().unwrap();
    r.clean();
    (r.socket.accesses, result)
}
#[test]
fn datagram_removal() {
    let (count, r) = direct(usize::MAX);
    r.unwrap();
    assert_eq!(count, 8);
    for k in 1..=count {
        assert_eq!(direct(k).1, Err(Error::Gone), "k={k}");
    }
}
#[test]
fn scm_grant_and_return() {
    let total = secure::sweep(&async |s, plan| {
        secure::exercise(s, plan, async |fw| {
            let mut registry = qtee_shmbridge_model::Model::default();
            let mut pool = [Slot::EMPTY; 2];
            let mut bridge = Bridge::new(s.alloc(8192, 4096), &mut pool, &mut [], Profile::LINUX)
                .map_err(kind)?;
            let dma = s.alloc(3 * 4096, 4096);
            let region = qcom_rmtfs::Window::new(hw::DmaBuffer::bus_addr(&dma).0, 3 * 4096, true)
                .unwrap()
                .region();
            s.with_device(|m, _| {
                let mut active = false;
                m.respond_with(move |cx, r| {
                    if r.command != scm::service::ASSIGN {
                        return registry.reply(r);
                    }
                    for &[base, size] in r.words()[..6].as_chunks::<2>().0 {
                        assert!(registry.permits(Region { base, size }, READ));
                    }
                    let a = Assignment::read(cx, r);
                    assert_eq!(a.region, region);
                    assert_eq!(
                        a.owners,
                        if active {
                            (1 << HLOS) | (1 << MSS_MSA)
                        } else {
                            1 << HLOS
                        }
                    );
                    assert_eq!(a.grants.len(), if active { 1 } else { 2 });
                    active = !active;
                    Some(scm::Reply::default())
                });
            });
            bridge.start(fw, s).await.map_err(kind)?;
            let lease = bridge.allocate(s, 192).map_err(kind)?;
            {
                let memory =
                    Buffer::new(dma, bridge.view(lease).map_err(kind)?, true, Sharing::Modem)
                        .unwrap();
                let mut slots = volumes();
                let mut cache = vec![0; MAX_REQUEST];
                let mut c = Controller::new(memory, &mut slots, &mut cache, CFG).unwrap();
                c.start(fw, s).await.map_err(kind)?;
                c.stop(fw, s).await.map_err(kind)?;
            }
            bridge.free(s, lease).map_err(kind)?;
            bridge.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    println!("SCM {total} accesses");
    assert!(total > 4);
}
#[test]
fn qrtr_storage_server() {
    let total = router::sweep(&async |s, plan| {
        router::server(s, plan, SERVICE, async |socket| {
            let mut slots = volumes();
            let mut cache = vec![0; MAX_REQUEST];
            let mut rx = vec![0; MAX_REQUEST];
            let mut data = [0; SECTOR];
            let memory = Buffer::new(
                s.alloc(3 * 4096, 4096),
                s.alloc(192, 64),
                true,
                Sharing::Modem,
            )
            .unwrap();
            let region = memory.window().region();
            let mut m = Model::new(s, region, Sharing::Modem);
            let mut disk = Disk::new(&[16, 2]);
            disk.volumes[0][1].fill(0x44);
            let mut c = Controller::new(
                memory,
                &mut slots,
                &mut cache,
                Config::new(router::PEER, BOUND),
            )
            .unwrap();
            c.start(&mut m, s).await.map_err(kind)?;
            let entries = [Entry {
                sector: 1,
                count: 1,
                address: region.base as u32,
            }];
            for (tx, request, expected) in [
                (1, OPEN, Response::Opened(0)),
                (2, allocate(512), Response::Buffer(region.base)),
                (3, io(0, Direction::Read, &entries, false), Response::Done),
                (4, io(0, Direction::Write, &entries, true), Response::Done),
                (5, Request::Close(0), Response::Done),
            ] {
                if tx == 4 {
                    s.with_bus(|b| {
                        let mut sector = [0; SECTOR];
                        b.read(BusAddr(region.base), &mut sector);
                        assert_eq!(sector, [0x44; SECTOR]);
                        b.write(BusAddr(region.base), &[0x31; SECTOR]);
                    });
                }
                router::post(s, &packet(request, tx));
                c.wait_request(socket, s, &mut rx, BOUND)
                    .await
                    .map_err(kind)?;
                let mut result = c
                    .service(socket, &mut disk, s, &mut rx, &mut data)
                    .await
                    .map_err(kind)?;
                if result == Progress::More {
                    result = c
                        .service(socket, &mut disk, s, &mut rx, &mut data)
                        .await
                        .map_err(kind)?;
                }
                let Progress::Replied(d) = result else {
                    panic!()
                };
                assert_eq!(d.response, expected);
                if !plan.is_gone() {
                    let bytes = router::latest(s);
                    let reply = Message::parse(&bytes).unwrap();
                    assert!(reply.header.matches(d.request));
                    assert_eq!(Response::parse(reply).unwrap(), expected);
                }
            }
            assert_eq!(disk.volumes[0][1], [0x31; SECTOR]);
            c.stop(&mut m, s).await.map_err(kind)
        })
        .await
    });
    println!("QRTR {total} accesses");
    assert!(total > 50);
}

#[test]
fn reboot_between_write_and_completion_releases_only_after_sync() {
    use qcom_rmtfs::{Operation, Storage};
    let total = router::sweep(&async |s, plan| {
        let mut slots = volumes();
        let mut cache = vec![0; MAX_REQUEST];
        let mut rx = vec![0; MAX_REQUEST];
        let mut data = [0; SECTOR];
        let memory = Buffer::new(
            s.alloc(3 * 4096, 4096),
            s.alloc(192, 64),
            true,
            Sharing::Modem,
        )
        .unwrap();
        let region = memory.window().region();
        let mut m = Model::new(s, region, Sharing::Modem);
        let mut disk = Disk::new(&[16, 2]);
        let mut c = Controller::new(
            memory,
            &mut slots,
            &mut cache,
            Config::new(router::PEER, BOUND),
        )
        .unwrap();
        c.start(&mut m, s).await.map_err(kind)?;
        let mut outstanding = None;
        router::server_restart(s, plan, SERVICE, async |fresh, socket| {
            if fresh {
                let (job, result) = outstanding.unwrap();
                assert_eq!(
                    c.service(socket, &mut disk, s, &mut rx, &mut data).await,
                    Err(Error::Gone)
                );
                assert_eq!(c.pending(), Some(job));
                assert!(c.disconnect(s).is_err());
                assert_eq!(c.complete(s, job, &data, result), Ok(false));
                assert!(c.disconnect(s).is_err());
                let sync = c.begin(s, &mut data).unwrap();
                assert_eq!(sync.operation, Operation::Sync);
                let result = disk.perform(s, sync, &mut data).await;
                assert_eq!(c.complete(s, sync, &data, result), Ok(true));
                assert_eq!(disk.history.len(), 2);
                assert_eq!(disk.volumes[0][0], [0x5a; SECTOR]);
                assert_eq!(disk.volumes[0][1], [0; SECTOR]);
                c.disconnect(s).unwrap();
                assert!(!c.slot(0).unwrap().opened());
                c.rebind(router::PEER).unwrap();
            }
            router::post(s, &packet(OPEN, 11));
            c.wait_request(socket, s, &mut rx, BOUND)
                .await
                .map_err(kind)?;
            let d = c.flush(socket, s).await.map_err(kind)?;
            assert!(!d.replayed);
            assert_eq!(d.response, Response::Opened(0));
            if fresh {
                c.disconnect(s).unwrap();
                return c.stop(&mut m, s).await.map_err(kind);
            }
            s.with_bus(|b| b.write(BusAddr(region.base), &[0x5a; SECTOR * 2]));
            let entries = [Entry {
                sector: 0,
                count: 2,
                address: region.base as u32,
            }];
            router::post(s, &packet(io(0, Direction::Write, &entries, false), 12));
            c.wait_request(socket, s, &mut rx, BOUND)
                .await
                .map_err(kind)?;
            let job = c.begin(s, &mut data).unwrap();
            let result = disk.perform(s, job, &mut data).await;
            outstanding = Some((job, result));
            Ok(())
        })
        .await
    });
    println!("RMTFS reboot {total} accesses");
    assert!(total > 70);
}

#[test]
fn idle_withdrawal_requires_payload_scrub_before_rebind() {
    use probe::Record;
    use qcom_rmtfs::Invalid;

    fixture!(r);
    r.start().unwrap();
    // The grant is live even before the first caller ID has been issued.
    r.seed(3584, 0x41);
    r.s.clear_trace();
    r.c.lost(r.s);
    assert_eq!(
        r.c.rebind(common::PEER),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(r.service(), Err(Error::Gone));
    assert!(
        !r.s.records()
            .iter()
            .any(|r| matches!(r.record, Record::Dma(_)))
    );
    assert_eq!(r.payload(3584), [0x41; SECTOR]);
    r.c.disconnect(r.s).unwrap();
    r.clean();
    r.c.rebind(common::PEER).unwrap();
    assert_eq!(r.run(OPEN), Response::Opened(0));
    assert_eq!(r.run(Request::Close(0)), Response::Done);
    r.stop().unwrap();
}

#[test]
fn sector_dma_precedes_reply_and_is_not_reissued_on_backpressure() {
    use hw::Fence;
    use probe::{DmaOp, Record};

    fixture!(r);
    r.start().unwrap();
    assert_eq!(r.run(OPEN), Response::Opened(0));
    assert_eq!(r.run(allocate(4096)), Response::Buffer(u64::from(r.base)));
    let s = r.s;
    let base = r.allocation;
    let trace = || {
        s.records()
            .into_iter()
            .filter_map(|r| match r.record {
                Record::Dma(d) => {
                    assert_eq!(d.base, base);
                    Some(Ok((d.op, d.offset, d.len)))
                }
                Record::Fence(f) => Some(Err(f)),
                _ => None,
            })
            .collect::<Vec<_>>()
    };

    for (direction, offset, op) in [
        (Direction::Write, 3584, DmaOp::Read),
        (Direction::Read, 0, DmaOp::Write),
    ] {
        if direction == Direction::Write {
            r.seed(offset, 0x6e);
        }
        let index = 4096 + offset as usize;
        s.clear_trace();
        r.submit(io(0, direction, &[r.entry(7, offset, 1)], false));
        r.socket.busy = 100;
        if direction == Direction::Write {
            assert_eq!(r.service().unwrap(), Progress::More);
        }
        assert!(matches!(r.service(), Err(Error::Timeout { .. })));
        assert!(r.socket.outgoing.is_empty());
        assert_eq!(r.payload(offset), [0x6e; SECTOR]);
        assert_eq!(r.disk.volumes[0][7], [0x6e; SECTOR]);
        assert_eq!(
            trace(),
            [
                Ok((DmaOp::SyncForCpu, index, SECTOR)),
                Err(Fence::DmaRead),
                Ok((op, index, SECTOR)),
                Ok((DmaOp::SyncForDevice, index, SECTOR)),
                Err(Fence::DmaWrite),
            ]
        );
        s.clear_trace();
        r.socket.busy = 0;
        let Progress::Replied(d) = r.service().unwrap() else {
            panic!()
        };
        assert_eq!(r.receive(d), Response::Done);
        assert_eq!(trace(), []);
    }

    s.clear_trace();
    r.c.disconnect(s).unwrap();
    r.clean();
    let mut wipe = vec![Ok((DmaOp::SyncForCpu, 4096, 4096)), Err(Fence::DmaRead)];
    wipe.extend(
        (4096..8192)
            .step_by(SECTOR)
            .map(|i| Ok((DmaOp::Write, i, SECTOR))),
    );
    wipe.extend([Ok((DmaOp::SyncForDevice, 4096, 4096)), Err(Fence::DmaWrite)]);
    assert_eq!(trace(), wipe);
    r.stop().unwrap();
    r.clean();
}
