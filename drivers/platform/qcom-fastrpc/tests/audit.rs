//! End-to-end RPC and DMA over direct and GLINK endpoints.
mod common;
use common::{config, identity, span};
use hw::{Fence, Kind, time::ms};
use ipc::{BusError, Packet};
use probe::{DmaOp, Record as Trace, audit, query};
use qcom_fastrpc::{
    Buffers, Controller, Domain, Error, Input, Mapping, Method, Operation, Output, Pages, Record,
    Region, Result, Session, Slot, Space, State,
};
use qcom_fastrpc_model::{Model, Port};
use qcom_glink_model::{
    Message, Peer,
    fixture::{self, Host, kind},
};
use sim::{DMA_BASE, Device, Sim};

async fn session<D: Device>(s: &Sim<D>, port: &mut (impl Packet + ?Sized)) -> Result<()> {
    let mut records = [Record::EMPTY; 6];
    let mut slots = [Slot::new(0, s.alloc(4096, 4096), &mut records)];
    let mut regions = [Region::new(0, s.alloc(4096, 4096), Some(6))];
    let mut sessions = [Session::new(identity(Space::Direct))];
    let mut c = Controller::new(
        Buffers {
            sessions: &mut sessions,
            regions: &mut regions,
            slots: &mut slots,
        },
        config(),
    )?;
    c.start(s)?;
    let result = async {
        let inputs = [Input::Copy(b"ipc")];
        let outputs = [Output::Shared(span(0, 8, 3))];
        let method = Method::new(41, 4, &inputs, &outputs);
        for operation in [
            Operation::Attach(Domain::Root),
            Operation::Map {
                region: 0,
                mapping: Mapping::Compat(Pages::Shared),
                alias: 0,
            },
            Operation::Invoke(method),
            Operation::Unmap(0),
            Operation::Release,
        ] {
            let t = c.begin(0, 1, operation)?;
            c.wait(port, s, t).await?.result()?;
            if matches!(operation, Operation::Invoke(_)) {
                let mut dst = [0; 3];
                c.output(t, 0, &mut dst)?;
                assert_eq!(&dst, b"ipc");
            }
            c.retire(t)?;
        }
        c.stop(s)?;
        Ok(())
    }
    .await;
    if result.is_err() {
        assert_eq!(c.state(), State::Failed);
        c.after_reset(s);
    }
    let pool = c.into_buffers().ok().unwrap();
    assert!(!pool.regions[0].claimed());
    result
}
#[test]
fn direct_removal_and_dma() {
    let direct = |vanish| {
        let s = Sim::new(Model::default(), DMA_BASE);
        s.with_device(|m, _| m.vanish_at(vanish));
        let result = s
            .run_within(ms(5), session(&s, &mut Port(&s)))
            .expect("hung");
        (s, result)
    };
    let (s, result) = direct(usize::MAX);
    result.unwrap();
    let total = s.with_device(|m, _| m.accesses);
    assert_eq!(total, 10);
    for access in 1..=total {
        assert_eq!(direct(access).1, Err(Error::Gone), "access {access}");
    }
    let t = s.records();
    assert_eq!(audit::sync(&t, &[]).count(), 0);
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    assert_eq!(
        query::fences(&t)
            .filter(|(_, f)| *f == Fence::DmaWrite)
            .count(),
        5
    );
    let dma = |op| move |r: &Trace| r.dma().is_some_and(|d| d.op == op);
    assert!(query::in_order(
        &t,
        &[
            &dma(DmaOp::Write),
            &dma(DmaOp::SyncForDevice),
            &|r| matches!(r, Trace::Fence(Fence::DmaWrite)),
            &dma(DmaOp::SyncForCpu),
            &|r| matches!(r, Trace::Fence(Fence::DmaRead)),
            &dma(DmaOp::Read),
        ]
    ));
}

struct PeerService<'a, P: ?Sized> {
    dsp: Model,
    s: &'a Host,
    link: &'a mut P,
}
impl<P: Packet + ?Sized> Packet for PeerService<'_, P> {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        self.link.generation()
    }
    fn try_send(&mut self, data: &[u8]) -> core::result::Result<bool, Kind> {
        self.link.try_send(data).map_err(|e| e.bus_kind())
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> core::result::Result<Option<usize>, Kind> {
        self.s.with_device(|link, cx| {
            if let Some((_, packet)) = link.peer.received.get(self.dsp.history.len()) {
                assert_eq!(self.dsp.send(cx, packet), Ok(true));
                let reply = self.dsp.queue.pop_front().unwrap();
                link.post(cx, &Message::data(Peer::remote_id(1), 1, true, &reply, 0));
            }
        });
        self.link.try_recv(dst).map_err(|e| e.bus_kind())
    }
}
#[test]
fn glink_smem_ipcc() {
    let n = fixture::sweep(&async |s, plan| {
        fixture::exercise(s, plan, fastrpc::CHANNEL, async |link| {
            let mut remote = PeerService {
                dsp: Model::default(),
                s,
                link,
            };
            session(s, &mut remote).await.map_err(kind)?;
            assert_eq!(remote.dsp.history.len(), 5);
            assert!(remote.dsp.maps.is_empty() && remote.dsp.processes.is_empty());
            Ok(())
        })
        .await
    });
    println!("GLINK {n} accesses");
    assert!(n > 40);
}

#[test]
fn glink_reboot_leaves_pending_invocation_and_shared_memory_pinned() {
    let n = fixture::sweep(&async |s, plan| {
        let mut records = [Record::EMPTY; 6];
        let mut slots = [Slot::new(0, s.alloc(4096, 4096), &mut records)];
        let mut regions = [Region::new(0, s.alloc(4096, 4096), Some(6))];
        let mut sessions = [Session::new(identity(Space::Direct))];
        let mut c = Controller::new(
            Buffers {
                sessions: &mut sessions,
                regions: &mut regions,
                slots: &mut slots,
            },
            config(),
        )
        .unwrap();
        let mut first = None;
        fixture::restart(s, plan, fastrpc::CHANNEL, async |fresh, link| {
            if fresh {
                let t = first.unwrap();
                assert_eq!(c.wait(link, s, t).await, Err(Error::Gone));
                assert_eq!(c.state(), State::Failed);
                assert_eq!(c.slot(0).unwrap().unwrap().0, t);
                assert!(c.region(0).unwrap().1);
                assert!(c.read(s, 0, 8, &mut [0; 3]).is_err());
                assert!(c.retire(t).is_err());
                assert!(s.with_device(|link, _| link.peer.received.is_empty()));
                c.after_reset(s);
                assert!(c.slot(0).unwrap().is_none());
                assert!(!c.region(0).unwrap().1);
            }
            s.with_device(|link, _| {
                let mut dsp = Model::default();
                link.peer.respond_with_bus(move |cx, _, raw| {
                    assert_eq!(dsp.send(cx, raw), Ok(true));
                    dsp.queue.pop_front()
                });
            });
            c.start(s).unwrap();
            if let Some(old) = first {
                assert!(c.phase(old).is_err());
            }
            let inputs = [Input::Copy(b"ipc")];
            let outputs = [Output::Shared(span(0, 8, 3))];
            let method = Method::new(41, 4, &inputs, &outputs);
            for operation in [
                Operation::Attach(Domain::Root),
                Operation::Map {
                    region: 0,
                    mapping: Mapping::Compat(Pages::Shared),
                    alias: 0,
                },
                Operation::Invoke(method),
                Operation::Unmap(0),
                Operation::Release,
            ] {
                let ticket = c.begin(0, 1, operation).map_err(kind)?;
                if matches!(operation, Operation::Invoke(_)) {
                    if !fresh {
                        if !c.try_send(link, s, ticket).map_err(kind)? {
                            return Err(Kind::Gone);
                        }
                        first = Some(ticket);
                        return Ok(());
                    }
                    assert_ne!(Some(ticket), first);
                }
                c.wait(link, s, ticket)
                    .await
                    .map_err(kind)?
                    .result()
                    .map_err(kind)?;
                if matches!(operation, Operation::Invoke(_)) {
                    let mut bytes = [0; 3];
                    c.output(ticket, 0, &mut bytes).unwrap();
                    assert_eq!(&bytes, b"ipc");
                }
                c.retire(ticket).unwrap();
            }
            c.stop(s).map_err(kind)
        })
        .await
    });
    println!("GLINK reboot {n} accesses");
    assert!(n > 80);
}
