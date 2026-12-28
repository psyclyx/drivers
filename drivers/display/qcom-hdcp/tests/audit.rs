//! With the real AUX channel and the real object transport.
mod common;
use common::*;
use hw::{Diag, Kind, Mmio, Sleep, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_dp::{Config as Source, Lanes, Pin, Rate, regs};
use qcom_dp_model::{Board, Held, Monitor, bind, link, resources};
use qcom_hdcp::{Application, Config, Controller, Method, Reply, Scratch};
use qcom_hdcp_model::{Call as Record, Sink, Trusted};
use qcom_smcinvoke::{Call, Config as Client, Event, Handle, Method as Signature, Service, Slot};
use qcom_smcinvoke_model::{Model as Monitored, Step};
use qtee::{Counts, Operation, Status};
use sim::{DMA_BASE, Sim, SimDma};

type B = Sim<Board>;
fn board(repeater: bool) -> B {
    let mut m = Monitor::new(link(Rate::Hbr3, Lanes::Four));
    Sink::seed(repeater, |a, b| m.write(a, b));
    // This monitor does not react, so every message is always there.
    m.write(dp::hdcp::modern::RX_STATUS, &[6 | u8::from(repeater)]);
    Sim::new(Board::new(m), DMA_BASE)
}
async fn protect(s: &B, m: impl Mmio + Clone, app: &mut Trusted) -> core::result::Result<(), Kind> {
    let mut dp = bind(m, Source::canoe(Pin::C, false)).map_err(|e| e.kind())?;
    let mut op = resources(s);
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(app, &mut scratch, Config::LINUX).unwrap();
    let r = async {
        dp.start(s, &mut op).await.map_err(|e| e.kind())?;
        c.start(s).await.map_err(|e| e.kind())?;
        let session = c.authenticate(s, &mut dp).await.map_err(|e| e.kind())?;
        assert_eq!(session.topology.unwrap().count(), 2);
        c.check(s, &mut dp).await.map_err(|e| e.kind())?;
        c.stop(s).await.map_err(|e| e.kind())?;
        dp.stop(s, &mut op).await.map_err(|e| e.kind())
    }
    .await;
    if r == Err(Kind::Gone) {
        c.stop(s).await.unwrap();
        dp.release_removed(s, &mut op).await.unwrap();
    }
    assert!(c.released());
    assert!(dp.released());
    r
}
#[test]
fn aux_registers() {
    let s = board(true);
    let mut app = trusted(true);
    s.run(protect(&s, s.mmio(), &mut app)).unwrap();
    assert!(app.released() && app.errors.is_empty(), "{:?}", app.errors);
    s.with_device(|b, _| {
        assert_eq!(b.errors, [] as [&str; 0]);
        assert_eq!(b.monitor.get(0x693f4), 1);
    });
    let records = s.records();
    assert_eq!(audit::fences(&records, regs::DP).count(), 0);
    assert_eq!(audit::sync(&records, regs::DP).count(), 0);
}
#[test]
fn removal_at_every_access() {
    let run = |k| {
        let s = board(true);
        let plan = Removal::after(k);
        let m = Faulty::new(s.mmio(), &plan);
        let mut app = trusted(true);
        let r = s
            .run_within(ms(20_000), protect(&s, &m, &mut app))
            .expect("bounded");
        if plan.lost_reads() > 0 {
            assert_eq!(r, Err(Kind::Gone), "k={k}");
        } else {
            r.unwrap();
        }
        assert!(app.released(), "k={k}");
        s.with_device(|b, _| assert_eq!(b.held, Held::NONE));
        plan.accesses()
    };
    let n = run(u64::MAX);
    println!("{n} accesses");
    for k in 0..=n {
        run(k);
    }
}

const UID: u32 = 42;
const fn signature(method: Method, counts: u16) -> Signature<'static> {
    Signature {
        operation: Operation(method as u16),
        counts: Counts::packed(counts),
        received: &[],
    }
}
/// Outputs in the high digit, inputs in the low one, as in hdcp2p2.h.
const SERVICE: Service<'_> = Service {
    uid: UID,
    methods: &[
        signature(Method::VerifyKey, 0),
        signature(Method::TransmitterInit, 0x11),
        signature(Method::TransmitterDeinit, 1),
        signature(Method::Received, 0x22),
        signature(Method::SetHardwareKey, 1),
        signature(Method::QueryStreamType, 0x21),
        signature(Method::Init, 0x11),
        signature(Method::Deinit, 0),
        signature(Method::Version, 0x10),
        signature(Method::SessionInit, 0x11),
        signature(Method::SessionDeinit, 1),
        signature(Method::StartAuth, 0x21),
    ],
};
/// The application behind the object transport.
struct Remote<'a, 'b> {
    hal: &'a S,
    client: &'a mut qcom_smcinvoke::Controller<'b, SimDma<sim::FlatRegs>>,
    monitor: &'a mut Monitored<'b, sim::FlatRegs>,
    object: Handle,
}
impl Application for Remote<'_, '_> {
    type Error = Kind;
    async fn invoke<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        method: Method,
        input: &[&[u8]],
        output: &mut [&mut [u8]],
    ) -> core::result::Result<Reply, Kind> {
        let room: Vec<_> = output.iter().map(|b| b.len() as u32).collect();
        let call = Call {
            input,
            output: &room,
            objects: &[],
        };
        let op = Operation(method as u16);
        let r = self
            .client
            .invoke(self.monitor, self.hal, self.object, op, call)
            .await;
        let Event::Complete(status) = r.map_err(|e| e.kind())? else {
            return Err(Kind::Device);
        };
        let mut reply = Reply {
            status: status.0,
            written: [0; 2],
        };
        if status.success() {
            for (i, b) in output.iter_mut().enumerate() {
                let r = self.client.output(i, b);
                reply.written[i] = r.map_err(|e| e.kind())?;
            }
        }
        Ok(reply)
    }
}
#[test]
fn object_transport() {
    // Record the application once, then replay it behind the transport.
    let s = world();
    let mut app = trusted(true);
    once(&s, &mut app, &mut wire(true)).unwrap();
    let services = [SERVICE];
    let mut table = [Slot::EMPTY; 2];
    let cfg = Client {
        services: &services,
        ..Client::kernel(1)
    };
    let mut client = qcom_smcinvoke::Controller::new(s.alloc(8192, 4096), &mut table, cfg).unwrap();
    let mut monitor = Monitored::new(&s);
    s.run(client.start(&mut monitor, &s)).unwrap();
    s.run(client.open(&mut monitor, &s, UID)).unwrap();
    let object = client.object(0).unwrap().unwrap();
    let first = monitor.firmware.commands.len();
    for Record { status, output, .. } in &app.trace {
        monitor.firmware.script.push_back(Step::Finish {
            status: Status(*status),
            values: output.clone(),
            objects: vec![],
            releases: vec![],
        });
    }
    let mut scratch = Scratch::EMPTY;
    let mut a = wire(true);
    {
        let remote = Remote {
            hal: &s,
            client: &mut client,
            monitor: &mut monitor,
            object,
        };
        let mut c = Controller::new(remote, &mut scratch, Config::LINUX).unwrap();
        s.run(async {
            c.start(&s).await.unwrap();
            c.authenticate(&s, &mut a).await.unwrap();
            c.stop(&s).await.unwrap();
        });
        assert!(c.released());
    }
    let sent = &monitor.firmware.commands[first..];
    assert_eq!(sent.len(), app.trace.len());
    for (sent, call) in sent.iter().zip(&app.trace) {
        assert_eq!(u32::from(sent.header.operation.0), call.method);
        assert_eq!(sent.values, call.input);
    }
    s.run(client.release(&mut monitor, &s, object)).unwrap();
    s.run(client.stop(&mut monitor, &s)).unwrap();
    assert!(monitor.firmware.idle());
}
