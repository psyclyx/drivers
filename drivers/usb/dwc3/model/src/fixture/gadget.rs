//! Ep0 and a bulk endpoint pair over the embedded device window.
use super::{Access, Events, Page, Peripheral};
use crate::HostResult;
use dwc3::{Completion, Delegated, Endpoint, Handled, Reply, Request, Status};
use hw::{DmaBuffer, Segment, time::us};
use sim::{Device, Sim};
use usb::wire::ch9::{EndpointDescriptor, SetupPacket, Speed};

struct Link<'a, D> {
    s: &'a Sim<D>,
    access: Access<D>,
    g: &'a mut Peripheral<D>,
    events: &'a mut Events<D>,
    eps: [Endpoint<Page<D>, 4>; 2],
    done: Vec<Completion>,
}
impl<D: Device> Link<'_, D> {
    async fn service(&mut self) {
        self.s.tick();
        for record in self.events.batch(self.s).unwrap() {
            match self.g.handle(self.s, record).await.unwrap() {
                Handled::Setup(setup) => {
                    assert_eq!(setup.kind, Delegated::SetConfiguration(1));
                    for endpoint in &mut self.eps {
                        self.g.enable(self.s, endpoint).await.unwrap();
                    }
                    self.g.reply(self.s, Reply::Status).await.unwrap();
                }
                Handled::Endpoint(e) => {
                    for ep in &mut self.eps {
                        let update = ep.on_event(&e, &mut |c| self.done.push(c));
                        assert!(!update.clear_stall_due);
                    }
                }
                _ => {}
            }
        }
    }

    async fn result(&mut self) -> HostResult {
        for _ in 0..50 {
            self.s.sleep(us(100)).await;
            self.service().await;
            if let Some(r) = self.s.with_device(|m, _| (self.access)(m).take_result()) {
                self.service().await;
                return r;
            }
        }
        panic!("USB host received no response");
    }
}

pub(super) async fn traffic<D: Device>(
    s: &Sim<D>,
    access: Access<D>,
    g: &mut Peripheral<D>,
    events: &mut Events<D>,
    pages: &mut Vec<Page<D>>,
    speed: Speed,
    tag: u8,
) {
    let eps = [1, 0x81].map(|address| {
        let desc = EndpointDescriptor::bulk(speed, address).unwrap();
        Endpoint::new(pages.pop().unwrap(), desc, 1).unwrap()
    });
    let mut link = Link {
        s,
        access,
        g,
        events,
        eps,
        done: Vec::new(),
    };
    let now = s.now();
    s.with_device(|m, _| access(m).attach(speed, now));
    for _ in 0..30 {
        s.sleep(us(200)).await;
        link.service().await;
        if link.g.speed().is_some() {
            break;
        }
    }
    assert_eq!(link.g.speed(), Some(speed));
    for setup in [
        SetupPacket::set_address(4),
        SetupPacket::set_configuration(1),
    ] {
        s.with_device(|m, _| access(m).control(setup, &[]));
        assert_eq!(link.result().await, HostResult::Control(Some(Vec::new())));
    }
    let body = [tag; 1551];
    let buffer = pages.pop().unwrap();
    buffer.sync_for_device(0, 2048);
    for i in 0..2 {
        let n = if i == 0 { 2048 } else { body.len() };
        let seg = [Segment::new(buffer.bus_addr(), n as u32)];
        let cookie = i as u32 + 10;
        let ep = &mut link.eps[i];
        ep.queue(s, &Request::new(&seg, cookie)).unwrap();
        link.g.kick(s, ep).unwrap();
        if i == 0 {
            s.with_device(|m, _| access(m).bulk_out(2, &body, false));
            assert_eq!(
                link.result().await,
                HostResult::BulkOut {
                    ep: 2,
                    sent: body.len()
                }
            );
            let mut dst = [0; 1551];
            buffer.sync_for_cpu(0, 2048);
            buffer.read_bytes(0, &mut dst);
            assert_eq!(dst, body);
            buffer.sync_for_device(0, body.len());
        } else {
            s.with_device(|m, _| access(m).bulk_in(3));
            assert_eq!(
                link.result().await,
                HostResult::BulkIn {
                    ep: 3,
                    data: body.to_vec()
                }
            );
        }
        let c = link.done.pop().unwrap();
        assert_eq!(
            (c.status, c.cookie, c.actual),
            (Status::Ok, cookie, body.len() as u32)
        );
    }
    assert_eq!(link.done, []);
    for endpoint in &mut link.eps {
        link.g
            .disable(s, endpoint, &mut |_| panic!("unreclaimed request"))
            .await
            .unwrap();
    }
    s.with_device(|m, cx| access(m).detach(cx));
    link.service().await;
}
