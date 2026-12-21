//! Synthetic shared-bus fixture. All five register windows keep their
//! own IRQ state. Opaque ISP operations use deterministic test fixtures
//! for the pyramid, statistics and motion fields. Forwarded image bytes
//! serve as a transport oracle across the four handoffs.
use crate::common::{
    BANKS, FINISH, FIRST, IMAGE, Storage,
    memory::{BUS, PAGE, Paths, plan},
    processing::{ALIGN, CORE, FRONT},
};
use google_lwis::{
    Bank, Buffer, Config, Controller, Direction, Entry, Response,
    zuma::{
        capture::{Capture, Channel, Layout},
        processing::{Bayer, Completion, Front, MAX, Processor, Role, Scale, Slot, Stage},
    },
};
use google_lwis_model::{
    capture::{self, Core},
    processing::{self, Model, ModelConfig, Operand, SIZE},
};
use hw::{BusAddr, Instant, Window, dma::Remap};
use probe::{audit, metrics::Counters};
use sim::{Ctx, Device, Sim, SimDma, SimMmio, Width};

pub(super) struct Pipe {
    pub(super) capture: Core,
    blocks: [Model; 4],
}
type D = SimDma<Pipe>;

impl Device for Pipe {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if off < SIZE {
            self.capture.mmio_read(cx, off, w)
        } else {
            self.blocks[off / SIZE - 1].mmio_read(cx, off % SIZE, w)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if off < SIZE {
            self.capture.mmio_write(cx, off, w, v);
        } else {
            self.blocks[off / SIZE - 1].mmio_write(cx, off % SIZE, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let mut next = self.capture.tick(cx);
        for block in &mut self.blocks {
            next = next.into_iter().chain(block.tick(cx)).min();
        }
        next
    }
    fn irq_asserted(&self) -> bool {
        self.capture.irq_asserted() || self.blocks.iter().any(Device::irq_asserted)
    }
}

fn device(stage: Stage, inputs: &[usize], outputs: &[usize]) -> Model {
    let mut cfg = ModelConfig::new(stage);
    for (role, spans) in [(Role::Input, inputs), (Role::Output, outputs)] {
        for &len in spans {
            cfg.operands
                .push(Operand::direct(cfg.operands.len() as u8, role, len));
        }
    }
    Model::new(cfg).unwrap()
}

pub(super) fn world() -> Sim<Pipe> {
    let front = Front {
        command: None,
        ..FRONT
    };
    let stage = Stage::Bayer {
        front,
        outputs: Bayer::BAYER0_WDMA | Bayer::TNR_PYRAMID | Bayer::AWB_STATS,
    };
    let mut raw = device(stage, &[128], &[128, 32, 16]);
    raw.forward(0, 1).unwrap();
    raw.output(2, &[0x37; 32]).unwrap();
    raw.output(3, &[0xc3; 16]).unwrap();
    let mut align = device(ALIGN, &[32, 32], &[24]);
    align.output(2, &[0x49; 24]).unwrap();
    let mut merge = device(
        Stage::Merge {
            core: CORE,
            loader: false,
        },
        &[128, 128, 24],
        &[128],
    );
    merge.forward(0, 3).unwrap();
    let mut gse = device(
        Stage::Gse {
            core: CORE,
            outputs: Scale::WDMA0 | Scale::WDMA1,
            command: false,
        },
        &[128],
        &[128, 8],
    );
    gse.forward(0, 1).unwrap();
    gse.output(2, &[0x6e; 8]).unwrap();
    let pipe = Pipe {
        capture: Core::default(),
        blocks: [raw, align, merge, gse],
    };
    Sim::new(pipe, BusAddr(BUS))
}

pub(super) fn attach<'a>(
    s: &Sim<Pipe>,
    st: &'a mut Storage,
    buf: Buffer<Remap<D>>,
    native: bool,
    row_bytes: u16,
) -> Capture<'a, SimMmio<Pipe>, Remap<D>, 1> {
    let layout = Layout::new(0, 0, &[FIRST]).unwrap();
    assert!(layout.count() <= BANKS);
    let banks = layout.banks(&mut st.banks).unwrap();
    let cfg = Config::new(7, banks);
    let io = Controller::new([capture::block(s.mmio())], &mut st.enabled, cfg).unwrap();
    s.with_device(|p, _| p.capture.map_span(buf.span(0, PAGE as usize).unwrap()));
    let pointer = if native {
        layout.image_pointer(FIRST).unwrap()
    } else {
        capture::pointer(FIRST)
    };
    let mut c = Capture::new(
        io,
        layout,
        [Channel::new(FIRST, pointer, buf, IMAGE).unwrap()],
    )
    .unwrap();
    c.start(s).unwrap();
    if native {
        s.run(c.prepare_raw10(s, hw::time::ms(1))).unwrap();
    } else {
        s.run(c.configure(
            s,
            &capture::format(FIRST, row_bytes.into(), IMAGE.pitch, IMAGE.rows),
            &mut Response::empty(),
        ))
        .unwrap();
    }
    c
}

fn run<const P: usize>(
    s: &Sim<Pipe>,
    paths: &mut Paths<'_>,
    index: usize,
    memory: [D; P],
) -> [D; P] {
    let (stage, ops) = s.with_device(|p, _| {
        let cfg = p.blocks[index].config();
        (
            cfg.stage,
            <[Operand; P]>::try_from(cfg.operands.as_slice()).unwrap(),
        )
    });
    let dirs = ops.map(|op| {
        if op.role == Role::Input {
            Direction::ToDevice
        } else {
            Direction::FromDevice
        }
    });
    let mapping = plan(&memory, dirs);
    let lease = paths.install(s, &mapping);
    let mut banks = [Bank::EMPTY; MAX];
    let mut enabled = [0; MAX];
    let cfg = Config::new(8 + index as u16, stage.banks(&mut banks).unwrap());
    let window = Window::new(s.mmio(), (1 + index) * SIZE);
    let io = Controller::new([processing::block(window)], &mut enabled, cfg).unwrap();
    let mut i = 0;
    let slots = memory.map(|d| {
        let op = ops[i];
        let buf = paths.enrol(&lease, d, dirs[i], i);
        let span = buf.span(0, PAGE as usize).unwrap();
        assert_eq!(span.address().0, mapping[i].iova);
        s.with_device(|p, _| p.blocks[index].map_span(span));
        i += 1;
        Slot::new(op.role, op.binding, buf, 64, op.bytes).unwrap()
    });
    let mut c = Processor::new(io, stage, slots).unwrap();
    c.start(s).unwrap();
    let mut program = vec![Entry::Ignore; c.prefix()];
    program.push(processing::launch());
    c.submit(s, &mut program, &mut []).unwrap();
    let done = s.run(c.finish(s, FINISH)).unwrap();
    assert!(matches!(done, Completion::Frame(_)));
    s.with_device(|p, _| {
        let m = &p.blocks[index];
        assert_eq!(m.error(), None);
        for i in 0..P {
            assert_eq!(m.address(i), Some(c.slot(i).unwrap().span().address()));
        }
    });
    c.stop(s).unwrap();
    paths.release(s, lease, c.into_buffers(), |p, d| p.blocks[index].unmap(d))
}

pub(super) struct History {
    image: D,
    pyramid: D,
}

pub(super) fn history(s: &Sim<Pipe>) -> History {
    let previous = |bytes: &[u8]| {
        let mut b = Buffer::new(s.alloc(PAGE as usize, PAGE), Direction::ToDevice).unwrap();
        b.write(s, 64, bytes).unwrap();
        b.into_buffers()
    };
    History {
        image: previous(&[0xb4; 128]),
        pyramid: previous(&[0x16; 32]),
    }
}

pub(super) fn process(
    s: &Sim<Pipe>,
    paths: &mut Paths<'_>,
    mark: usize,
    capture: D,
    history: History,
) -> Buffer<D> {
    let extra = || s.alloc(PAGE as usize, PAGE);
    let [_, image, pyramid, awb] = run(s, paths, 0, [capture, extra(), extra(), extra()]);
    let [_, _, motion] = run(s, paths, 1, [pyramid, history.pyramid, extra()]);
    let [_, _, _, merged] = run(s, paths, 2, [image, history.image, motion, extra()]);
    let [_, result, small] = run(s, paths, 3, [merged, extra(), extra()]);
    s.with_device(|p, _| {
        assert_eq!(p.blocks[1].input(0).unwrap(), &[0x37; 32]);
        assert_eq!(p.blocks[1].input(1).unwrap(), &[0x16; 32]);
        assert_eq!(p.blocks[2].input(1).unwrap(), &[0xb4; 128]);
        assert_eq!(p.blocks[2].input(2).unwrap(), &[0x49; 24]);
        assert_eq!(p.blocks[0].input(0).unwrap(), p.blocks[3].input(0).unwrap());
    });
    let trace = s.records();
    let count = Counters::<16>::of(&trace[mark..]);
    assert_eq!((count.dma_reads, count.dma_writes), (0, 0));
    let map = google_lwis::regs::IOREG;
    assert_eq!(audit::fences(&trace, map).collect::<Vec<_>>(), []);
    assert_eq!(audit::sync(&trace, map).collect::<Vec<_>>(), []);
    for (d, expected) in [(awb, &[0xc3; 16][..]), (small, &[0x6e; 8][..])] {
        let mut bytes = vec![0; expected.len()];
        Buffer::new(d, Direction::FromDevice)
            .unwrap()
            .read(s, 64, &mut bytes)
            .unwrap();
        assert_eq!(bytes, expected);
    }
    Buffer::new(result, Direction::FromDevice).unwrap()
}
