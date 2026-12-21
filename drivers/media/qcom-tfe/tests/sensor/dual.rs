//! Replay the same CCI sensor's CSI-2 burst through two linked decoders,
//! one paired TFE queue and OPE on a common DMA bus. As on this IP the
//! TFE and CSID register windows overlap, with CSID in the first page.
//! The CDM model emits real base-relative register writes. Synthetic
//! subwindow placement and routes are local to this transport fixture.
#[path = "secure.rs"]
mod secure;
#[path = "translation.rs"]
mod translation;
use super::timing;
use csi2::{Bayer, Raw};
use hw::{
    BusAddr, Instant, Window,
    dma::{Remap, View},
    time::{ms, us},
};
use probe::{audit, metrics::Counters};
use qcom_cdm as cdm;
use qcom_cdm_model::{CdmModel, ModelConfig as CdmConfig};
use qcom_csid::{self as csid, dual::Split};
use qcom_csid_model::{self as rx, dual::Model as Decoders};
use qcom_ope::{self as ope, Pack, Plane, Read, Stripe, Unpack, Write};
use qcom_ope_model::{ModelConfig as OpeConfig, OpeModel};
use qcom_tfe::{
    Camif, Config, Format, Frame, Pattern, Port, Stream,
    dual::{self, Side},
};
use qcom_tfe_model::{SIZE, dual::Model as Writers};
use sim::{Ctx, Device, Sim, SimDma, SimMmio, Width};
pub(super) use translation::Mappings;

const OPE: usize = 2 * SIZE;
struct Fabric {
    rx: Decoders,
    tfe: Writers,
    ope: OpeModel,
}

fn receiver(off: usize) -> Option<usize> {
    (off % SIZE < rx::SIZE).then_some(off / SIZE * rx::SIZE + off % SIZE)
}

impl Device for Fabric {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off >= OPE {
            self.ope.mmio_read(cx, off - OPE, w)
        } else if let Some(i) = receiver(off) {
            self.rx.mmio_read(cx, i, w)
        } else {
            self.tfe.mmio_read(cx, off, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off >= OPE {
            self.ope.mmio_write(cx, off - OPE, w, v);
        } else if let Some(i) = receiver(off) {
            self.rx.mmio_write(cx, i, w, v);
        } else {
            self.tfe.mmio_write(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.rx
            .tick(cx)
            .into_iter()
            .chain(self.tfe.tick(cx))
            .chain(self.ope.tick(cx))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.rx.irq_asserted() || self.tfe.irq_asserted() || self.ope.irq_asserted()
    }
}

type W = Window<SimMmio<Fabric>>;
type D = Remap<SimDma<Fabric>>;
type Lists = Remap<SimDma<CdmModel>>;

struct Dispatch {
    bus: Sim<CdmModel>,
    cdm: cdm::Controller<SimMmio<CdmModel>, Lists>,
}
impl Dispatch {
    fn start(bus: Sim<CdmModel>, lists: Lists, cfg: cdm::Config) -> Self {
        bus.with_device(|m, _| m.map(&lists));
        let mut cdm = cdm::Controller::new(bus.mmio(), lists, cfg).unwrap();
        bus.run(cdm.start(&bus)).unwrap();
        Self { bus, cdm }
    }

    fn submit(&mut self, words: &[u32]) -> cdm::Result<cdm::Ticket> {
        self.cdm.submit(&self.bus, cdm::Fifo::F0, words)
    }

    fn wait(&mut self, ticket: cdm::Ticket) {
        self.bus.run(self.cdm.wait(&self.bus, ticket)).unwrap();
    }

    fn apply(&self, s: &Sim<Fabric>) {
        let writes = self.bus.with_device(|m, _| m.take_writes());
        assert_ne!(writes.len(), 0);
        s.with_device(|m, cx| {
            for write in writes {
                m.mmio_write(cx, write.addr as usize, Width::W32, u64::from(write.value));
            }
        });
    }

    fn stop(&mut self) {
        self.bus.run(self.cdm.stop(&self.bus)).unwrap();
        let trace = self.bus.records();
        assert_eq!(audit::fences(&trace, cdm::regs::CDM).count(), 0);
        assert_eq!(audit::sync(&trace, cdm::regs::CDM).count(), 0);
    }
}

pub(super) struct Pair<'a> {
    s: Sim<Fabric>,
    rx: csid::dual::Controller<W>,
    tfe: dual::Controller<W, W, D>,
    capture: Dispatch,
    process: Dispatch,
    target: D,
    routes: translation::Translation<'a>,
}

fn world(base: BusAddr) -> Sim<Fabric> {
    Sim::new(
        Fabric {
            rx: Decoders::new(qcom_csid_model::dual::ModelConfig::default()),
            tfe: Writers::new(qcom_tfe_model::dual::ModelConfig::default()),
            ope: OpeModel::new(OpeConfig::default()),
        },
        base,
    )
}

fn queue_config() -> cdm::Config {
    let mut commands = cdm::Config::new(cdm::Arbitration::RoundRobin, 512);
    commands.depths = [4; 4];
    commands
}

fn config() -> dual::Config {
    let [l, r] = [0, 8].map(|x| {
        let mut stream = Stream::new(Port::Full, Format::Mipi(Raw::Bits10), 8, 4, 32);
        stream.stripe = x;
        let mut cfg = Config::new(2).output(stream).unwrap();
        cfg.camif = Some(Camif::new(Pattern::Bayer(Bayer::Grbg), 4, 0));
        cfg
    });
    dual::Config::new([0, 1], l, r).unwrap()
}

impl<'a> Pair<'a> {
    pub(super) fn start(mappings: &'a mut Mappings) -> Self {
        let s = world(BusAddr(0x2_0000_0000));
        let cfg = config();
        let bytes = cfg.layout().unwrap().bytes();
        let [a, b] = [0x3_0000_0000, 0x4_0000_0000]
            .map(|base| Sim::new(CdmModel::new(CdmConfig::default()), BusAddr(base)));
        let commands = queue_config();
        let translation::Buffers {
            arena,
            target,
            lists: [first, second],
            routes,
        } = mappings.install(&s, bytes, [&a, &b], commands.bytes().unwrap());
        let capture = Dispatch::start(a, first, commands);
        let process = Dispatch::start(b, second, commands);
        s.with_device(|m, _| m.tfe.map(&arena));
        let windows = || [0, SIZE].map(|offset| Window::new(s.mmio(), offset));
        let [left, right] = windows();
        let mut tfe = dual::Controller::new(left, right, arena, &cfg).unwrap();
        s.run(tfe.start(&s)).unwrap();

        let shape = timing().layout(2, true).unwrap();
        let split = Split {
            crop: csid::Crop {
                left: 0,
                top: 0,
                width: 16,
                height: 4,
                early_eof: true,
            },
            left: 8,
            border: [0; 2],
        };
        let source = csid::Config::new(1, shape.lanes);
        let mut rx = csid::dual::Controller::new(windows(), &source, shape.id, split).unwrap();
        s.run(rx.configure(&s)).unwrap();

        Self {
            s,
            rx,
            tfe,
            capture,
            process,
            target,
            routes,
        }
    }
    pub(super) fn queue(&mut self, number: u16) -> Frame {
        let s = &self.s;
        self.routes.capture(s);
        let (frame, ticket) = self
            .tfe
            .submit_cdm(
                s,
                [0, SIZE as u32],
                [&[[0x2660, 9]], &[[0x2660, 7]]],
                &mut [0; 128],
                |words| self.capture.submit(words),
            )
            .unwrap()
            .unwrap();
        self.capture.wait(ticket);
        self.capture.apply(s);
        s.with_device(|m, _| {
            assert_eq!(m.tfe.error(), None);
            for (side, expected) in [(Side::Left, 9), (Side::Right, 7)] {
                let engine = m.tfe.engine(side);
                assert_eq!(engine.queued(0), 1);
                assert_eq!(engine.word(qcom_tfe::regs::IQ_CHANNEL_GAIN), expected);
            }
        });
        assert!(!self.tfe.pending(frame).unwrap().is_empty());
        if number == 1 {
            self.rx.resume(s).unwrap();
        }
        frame
    }
    pub(super) fn frame(&mut self, frame: Frame, number: u16, wire: &[u8]) {
        let s = &self.s;
        let shape = timing().layout(2, true).unwrap();
        let mark = s.records().len();
        let ticks = [u64::from(number) * 64, u64::from(number) * 64 + 60];
        let stripes = s.with_device(|m, _| m.rx.receive(1, shape.lanes, shape.id, wire, ticks));
        for event in self.rx.poll(s).unwrap() {
            assert_eq!(event.sof, csid::Paths::IPP);
            assert_eq!(event.eof, csid::Paths::IPP);
            assert_eq!(
                event.irq.rx.intersects(csid::Receiver::ECC_WARNING),
                number == 2
            );
        }
        for (side, stripe) in [Side::Left, Side::Right].into_iter().zip(stripes) {
            let stripe = stripe.unwrap().unwrap();
            assert_eq!((stripe.width, stripe.height), (8, 4));
            let pixels = stripe
                .bytes
                .as_chunks::<2>()
                .0
                .iter()
                .copied()
                .map(u16::from_le_bytes)
                .collect::<Vec<_>>();
            let outcome = s.with_device(|m, cx| m.tfe.pixels(cx, side, &pixels, &[]));
            assert_eq!(outcome.written, 1);
            self.tfe.poll(s).unwrap();
            assert_eq!(
                self.tfe.pending(frame).unwrap().is_empty(),
                side == Side::Right
            );
        }
        let source = self.tfe.view(s, frame, Port::Full, Side::Left).unwrap();
        // Both writers have retired. The same IOVA is read-only in
        // the OPE context. The loan cannot outlive the TFE frame.
        self.routes.process(s);
        let target = View::new(&mut self.target, 0, 256).unwrap();
        output(s, source, target, &mut self.process, number, mark);
        self.tfe.release(frame).unwrap();
    }
    pub(super) fn stop(mut self) {
        for c in self.rx.counters(&self.s).unwrap() {
            assert_eq!((c.packets, c.ecc, c.crc), (28, 1, 0));
        }
        self.s.run(self.rx.stop(&self.s)).unwrap();
        self.s.run(self.tfe.stop(&self.s)).unwrap();
        self.capture.stop();
        self.process.stop();
        self.routes
            .release(&self.s, [&self.capture.bus, &self.process.bus]);
        let trace = self.s.records();
        assert_eq!(audit::fences(&trace, qcom_tfe::regs::TFE).count(), 0);
        assert_eq!(audit::sync(&trace, qcom_tfe::regs::TFE).count(), 0);
    }
}

fn output(
    s: &Sim<Fabric>,
    input: impl hw::DmaBuffer,
    target: impl hw::DmaBuffer,
    dispatch: &mut Dispatch,
    number: u16,
    mark: usize,
) {
    s.with_device(|m, _| m.ope.map(&input, &target));
    let mut c =
        ope::Controller::new(Window::new(s.mmio(), OPE), input, target, ope_config()).unwrap();
    let job = convert(s, &mut c, dispatch, mark);
    for y in 0..4 {
        let mut row = [0; 32];
        c.read_output(s, job, y * 48, &mut row).unwrap();
        for (x, word) in row.as_chunks::<2>().0.iter().enumerate() {
            assert_eq!(u16::from_le_bytes(*word), (x + y * 3) as u16 + number - 1);
        }
    }
    c.release(job).unwrap();
    s.run(c.stop(s)).unwrap();
}

fn ope_config() -> ope::Config {
    ope::Config {
        cdm_base: Some(OPE as u32),
        ..ope::Config::default()
    }
}

fn convert<I: hw::dma::memory::Memory, O: hw::dma::memory::Memory>(
    s: &Sim<Fabric>,
    c: &mut ope::Controller<W, I, O>,
    dispatch: &mut Dispatch,
    mark: usize,
) -> ope::Job {
    s.run(c.start(s)).unwrap();
    let read = Read::new(Plane::new(0, 16, 4, 32), Unpack::Mipi10);
    let write = Write::new(Plane::new(0, 16, 4, 48), Pack::Plain10);
    let stripes = [Stripe::raw(Bayer::Grbg, read)
        .output(ope::Port::VideoY, write)
        .unwrap()];
    let work = ope::Frame::new(&stripes).group(1, 0);
    let (job, ticket) = c
        .submit_cdm(s, work, &mut [0; 192], |w| dispatch.submit(w))
        .unwrap()
        .unwrap();
    dispatch.bus.advance(us(50));
    dispatch.apply(s);
    s.advance(ms(1));
    c.poll(s).unwrap();
    assert!(!c.completed(job).unwrap());
    let event = s.with_device(|m, _| m.ope.take_composite());
    assert_eq!(event, 7);
    dispatch.bus.with_device(|m, _| m.composite(event));
    dispatch.wait(ticket);
    c.finish_cdm(s, job).unwrap();
    s.run(c.wait(s, job)).unwrap();
    let trace = s.records();
    let counts = Counters::<16>::of(&trace[mark..]);
    assert_eq!((counts.dma_reads, counts.dma_writes), (0, 0));

    assert_eq!(
        s.with_device(|m, _| m.ope.word(ope::regs::RD_SECURITY)),
        u32::from(c.layout().is_protected())
    );
    job
}
