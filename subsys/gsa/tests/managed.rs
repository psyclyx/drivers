//! GSA reservations across both control paths.
use gsa::{
    Command, Error, Fault, HEADER, Image, Invalid, Loader, Managed, Manager, Ownership, Phase,
    Reply, Request, Result, Status,
};
use hw::{Diag, Hal, Kind, Sleep, exec::step};
use sim::{DMA_BASE, FlatRegs, Sim};
const BAD: Error = Error::Invalid(Invalid::State);
const HEADER_PAGE: [u8; HEADER] = [0; HEADER];

#[derive(Default)]
struct Mailbox {
    pending: Option<Image>,
    hold: bool,
    calls: usize,
}
impl Loader for Mailbox {
    type Error = Kind;
    async fn load<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        image: Image,
        _: &[u8; HEADER],
        _: u64,
    ) -> core::result::Result<(), Kind> {
        self.calls += 1;
        if self.hold {
            self.pending = Some(image);
            core::future::pending::<()>().await;
        }
        Ok(())
    }
    fn loading(&self, image: Image) -> bool {
        self.pending == Some(image)
    }
    fn finish_load<H: Hal + ?Sized>(
        &mut self,
        _: &H,
        image: Image,
    ) -> impl core::future::Future<Output = core::result::Result<(), Kind>> {
        assert_eq!(self.pending.take(), Some(image));
        core::future::ready(Ok(()))
    }
}
struct Channel {
    image: Image,
    status: Status,
    ops: Vec<Request>,
    pending: Option<Request>,
    hold: bool,
    failed: bool,
}
impl Channel {
    fn new(image: Image) -> Self {
        Self {
            image,
            status: Status::Inactive,
            ops: Vec::new(),
            pending: None,
            hold: false,
            failed: false,
        }
    }
    fn perform(&mut self, req: Request) -> Reply {
        self.status = match req {
            Request::State(Command::Get) => self.status,
            Request::State(Command::Start | Command::Resume) => Status::Running,
            Request::State(Command::Shutdown) => Status::Loaded,
            Request::State(Command::Suspend) => Status::Suspended,
            Request::Unload => {
                self.status = Status::Inactive;
                return Reply::Unloaded;
            }
            Request::State(_) => unreachable!(),
        };
        Reply::State(self.status)
    }
}
impl Manager for Channel {
    fn image(&self) -> Image {
        self.image
    }
    fn phase(&self) -> Phase {
        if self.failed {
            Phase::Failed
        } else if self.pending.is_some() {
            Phase::Waiting
        } else {
            Phase::Ready
        }
    }
    fn pending(&self) -> Option<Request> {
        self.pending
    }
    async fn exchange<H: Sleep + Diag + ?Sized>(&mut self, _: &H, req: Request) -> Result<Reply> {
        self.ops.push(req);
        if self.hold {
            self.pending = Some(req);
            core::future::pending::<()>().await;
        }
        Ok(self.perform(req))
    }
    fn finish<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
    ) -> impl core::future::Future<Output = Result<Reply>> {
        let req = self.pending.take().unwrap();
        core::future::ready(Ok(self.perform(req)))
    }
}
fn cancel(operation: impl core::future::Future) {
    let mut future = core::pin::pin!(operation);
    assert!(step(future.as_mut()).is_pending());
}

#[test]
fn processors_withdraw_only_after_confirmed_shutdown() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for image in [Image::Dsp, Image::Tpu] {
        let mut owner = Managed::new(image);
        let mut channel = Channel::new(image);
        let mut mailbox = Mailbox::default();
        assert!(owner.free());
        assert_eq!(
            h.run(owner.load(&h, &mut mailbox, &HEADER_PAGE, 0)),
            Err(BAD)
        );
        h.run(owner.reserve(&h, &mut channel)).unwrap();
        for i in 0..4 {
            let result = h.run(owner.load(&h, &mut mailbox, &HEADER_PAGE, i << 12));
            if image == Image::Dsp || i == 0 {
                result.unwrap();
            } else {
                assert_eq!(result, Err(BAD));
            }
        }
        assert_eq!(h.run(owner.start(&h, &mut channel)), Err(BAD));
        channel.status = Status::Loaded;
        h.run(owner.verify(&h, &mut channel)).unwrap();
        h.run(owner.start(&h, &mut channel)).unwrap();
        assert_eq!(h.run(owner.release(&h, &mut channel)), Err(BAD));
        h.run(owner.suspend(&h, &mut channel)).unwrap();
        assert_eq!(owner.ownership(), Ownership::Suspended);
        h.run(owner.resume(&h, &mut channel)).unwrap();
        h.run(owner.shutdown(&h, &mut channel)).unwrap();
        h.run(owner.release(&h, &mut channel)).unwrap();
        assert!(owner.free());
        assert_eq!(channel.status, Status::Inactive);
    }
}
#[test]
fn busy_and_interrupted_queries_never_adopt_foreign_ownership() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut owner = Managed::new(Image::Tpu);
    let mut channel = Channel::new(Image::Dsp);
    let mut mailbox = Mailbox::default();
    assert_eq!(h.run(owner.reserve(&h, &mut channel)), Err(BAD));
    channel.image = Image::Tpu;
    channel.status = Status::Running;
    assert_eq!(
        h.run(owner.reserve(&h, &mut channel)),
        Err(Error::Device(Fault::Reply))
    );
    assert!(owner.free());
    channel.hold = true;
    cancel(owner.reserve(&h, &mut channel));
    assert!(owner.pending());
    h.run(owner.reconcile(&h, &mut mailbox, &mut channel))
        .unwrap();
    h.run(owner.release(&h, &mut channel)).unwrap();
    assert!(owner.free());
    assert_eq!(channel.ops, [Request::State(Command::Get); 2]);
}
#[test]
fn interrupted_multi_image_load_reclaims_partial_set() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut owner = Managed::new(Image::Dsp);
    let mut channel = Channel::new(Image::Dsp);
    let mut mailbox = Mailbox::default();
    h.run(owner.reserve(&h, &mut channel)).unwrap();
    mailbox.hold = true;
    cancel(owner.load(&h, &mut mailbox, &HEADER_PAGE, 0x1000));
    channel.status = Status::Loading;
    assert_eq!(h.run(owner.release(&h, &mut channel)), Err(BAD));
    channel.hold = true;
    cancel(owner.reconcile(&h, &mut mailbox, &mut channel));
    assert!(mailbox.pending.is_none());
    assert!(owner.pending());
    h.run(owner.reconcile(&h, &mut mailbox, &mut channel))
        .unwrap();
    assert_eq!(owner.ownership(), Ownership::Staged);
    cancel(owner.release(&h, &mut channel));
    h.run(owner.reconcile(&h, &mut mailbox, &mut channel))
        .unwrap();
    assert!(owner.free());
    assert_eq!(mailbox.calls, 1);
    assert_eq!(
        channel.ops,
        [
            Request::State(Command::Get),
            Request::State(Command::Get),
            Request::Unload
        ]
    );
}
#[test]
fn broken_connection_requires_rebind_and_fresh_state_query() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut owner = Managed::new(Image::Tpu);
    let mut channel = Channel::new(Image::Tpu);
    let mut mailbox = Mailbox::default();
    h.run(owner.reserve(&h, &mut channel)).unwrap();
    h.run(owner.load(&h, &mut mailbox, &HEADER_PAGE, 0x2000))
        .unwrap();
    channel.status = Status::Loaded;
    h.run(owner.verify(&h, &mut channel)).unwrap();
    channel.hold = true;
    cancel(owner.start(&h, &mut channel));
    channel.failed = true;
    assert_eq!(
        h.run(owner.reconcile(&h, &mut mailbox, &mut channel)),
        Err(BAD)
    );
    let mut fresh = Channel::new(Image::Tpu);
    fresh.status = Status::Running;
    h.run(owner.reconcile(&h, &mut mailbox, &mut fresh))
        .unwrap();
    assert_eq!(owner.ownership(), Ownership::Running);
    assert_eq!(fresh.ops, [Request::State(Command::Get)]);
    fresh.hold = true;
    cancel(owner.shutdown(&h, &mut fresh));
    h.run(owner.reconcile(&h, &mut mailbox, &mut fresh))
        .unwrap();
    assert_eq!(owner.ownership(), Ownership::Loaded);
    assert_eq!(fresh.ops.len(), 2);
}
