//! Shared harness: a simulated USB bus (`halos-usb-model`) with one UVC
//! camera (`halos-uvc-model`), enumerated and configured by `halos-usb`,
//! and the loop that drives a capture over virtual time.

#![allow(dead_code, unreachable_pub)]

pub mod null_host;

use core::time::Duration;

use hw::DmaBuffer;
use sim::{Sim, SimDma};
use usb::config::Configuration;
use usb::enumerate::{self, Connect, Device};
use usb::host::HostController;
use usb::hub::Hub;
use usb_model::{ModelConfig as BusConfig, ModelHost, UsbModel, VirtualDevice};
use uvc::{
    Bus, Capture, Config, Controller, Event, FormatRequest, FourCc, FrameBuffer, FrameDone,
    ReassemblyParams, Started, Streaming, Timeouts,
};
use uvc_model::{ModelConfig, UvcCamera, camera};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = Configuration<16, 32, 2048>;
pub type TestBus<'a> = Bus<'a, ModelHost, S, D, 16, 32, 2048>;

/// The driver's configuration for tests: Linux's, with the cancel bound
/// shortened (the request bounds stay Linux's; the model answers at once).
pub fn fast() -> Timeouts {
    Timeouts {
        cancel: Duration::from_millis(100),
        ..Timeouts::LINUX
    }
}

pub struct World {
    pub sim: S,
    pub host: ModelHost,
    pub usb: usb::Config,
    /// Enumeration scratch.
    pub scratch: D,
    /// Class-request data stages.
    pub ctl: D,
    pub root: Hub,
    pub dev: Option<Device>,
    pub config: Option<Cfg>,
    pub alts: [u8; 32],
}

pub fn world() -> World {
    world_with(BusConfig::default())
}

pub fn world_with(mc: BusConfig) -> World {
    let (sim, host) = ModelHost::world(mc);
    let scratch = sim.alloc(4096, 64);
    let ctl = sim.alloc(64, 64);
    let root = Hub::root(&host);
    World {
        sim,
        host,
        usb: usb::Config::LINUX,
        scratch,
        ctl,
        root,
        dev: None,
        config: None,
        alts: [0; 32],
    }
}

impl World {
    pub fn attach(&self, port: u8, dev: VirtualDevice) {
        self.host.with(|m, _| m.attach(port, dev));
    }

    /// `hub_activate` on the root hub, then enumerate and configure the
    /// first device found.
    pub fn bring_up(&mut self) -> Result<(), usb::Error> {
        let sim = self.sim.clone();
        let changed =
            sim.run(
                self.root
                    .activate(&mut self.host, &sim, &self.usb, &mut self.scratch),
            )?;
        for port in 1..=self.root.ports() {
            let pending = changed & (1 << port) != 0;
            let ev = sim.run(self.root.port_event(
                &mut self.host,
                &sim,
                &self.usb,
                &mut self.scratch,
                port,
                pending,
            ))?;
            if !ev.connect_change {
                continue;
            }
            let r = sim.run(enumerate::port_connect(
                &mut self.root,
                &mut self.host,
                &sim,
                &self.usb,
                &mut self.scratch,
                port,
                ev.status,
                ev.change,
            ))?;
            let Connect::Device(mut dev) = r else {
                continue;
            };
            let config: Cfg = sim.run(enumerate::configure(
                &mut self.host,
                &sim,
                &self.usb,
                &mut dev,
                &mut self.scratch,
            ))?;
            self.dev = Some(dev);
            self.config = Some(config);
            return Ok(());
        }
        Ok(())
    }

    pub fn dev(&self) -> Device {
        self.dev.expect("no device")
    }

    pub fn cfg(&self) -> &Cfg {
        self.config.as_ref().expect("not configured")
    }

    /// The driver's configuration for the enumerated camera (its
    /// `uvc_ids[]` row) with the test timeouts.
    pub fn driver_config(&self) -> Config {
        let mut c = Config::for_function(&self.dev(), self.cfg(), 0).expect("Linux binds");
        c.timeouts = fast();
        c
    }

    /// Attach the video function.
    pub fn controller(&self) -> uvc::Result<Controller> {
        Controller::attach(self.cfg(), &self.dev(), self.driver_config(), 0)
    }

    /// Lend everything a control-path call needs.
    pub fn bus(&mut self) -> TestBus<'_> {
        Bus {
            host: &mut self.host,
            hal: &self.sim,
            usb: &self.usb,
            dev: self.dev.as_ref().expect("no device"),
            config: self.config.as_ref().expect("not configured"),
            alts: &mut self.alts,
            scratch: &mut self.ctl,
        }
    }

    pub fn run<F: Future>(&self, f: F) -> F::Output {
        self.sim.run(f)
    }

    pub fn alloc(&self, len: usize) -> D {
        self.sim.alloc(len, 64)
    }

    pub fn advance(&self, d: Duration) {
        self.sim.advance(d);
    }

    /// The camera on root port 1.
    pub fn camera<R>(&self, f: impl FnOnce(&mut UvcCamera) -> R) -> R {
        self.host.with(|m, _| {
            f(m.device_mut(1)
                .and_then(|d| d.class_mut::<UvcCamera>())
                .expect("no camera on port 1"))
        })
    }

    pub fn poll(&mut self) -> bool {
        let sim = self.sim.clone();
        self.host.poll(&sim).any()
    }
}

/// A world with `cfg`'s camera on root port 1, enumerated.
pub fn camera_world(cfg: ModelConfig) -> World {
    let mut w = world();
    w.attach(1, camera(cfg));
    w.bring_up().unwrap();
    w
}

/// Attach, parse the streaming interface, init the controls and the
/// stream (`uvc_probe` + `uvc_video_init`).
pub fn bring_up(w: &mut World) -> (Controller, Streaming) {
    let mut cam = w.controller().unwrap();
    let mut s: Streaming = cam.streaming(w.cfg(), 0).unwrap();
    let sim = w.sim.clone();
    sim.run(cam.init_controls(&mut w.bus())).unwrap();
    sim.run(cam.video_init(&mut w.bus(), &mut s)).unwrap();
    (cam, s)
}

/// Frames captured: (done, the frame's bytes).
pub type Frames = Vec<(FrameDone, Vec<u8>)>;

/// The application side of a capture: frame buffers in host memory
/// (`Vec`s indexed by id), a capture over a transfer buffer, and the loop
/// that copies payload into them.
pub struct App {
    pub cap: Capture<D, 4>,
    pub frames: Vec<Vec<u8>>,
    pub done: Frames,
    pub stopped: Option<usb::TransferError>,
}

impl App {
    /// A capture for `started` with `nbuf` frame buffers of the maximum
    /// frame size and Linux's slot count (at most `max_slots`).
    pub fn new(w: &World, cam: &Controller, started: &Started, nbuf: u32, max_slots: u32) -> Self {
        let slot = started.transport.slot_bytes();
        let slots = started.transport.linux_slots().min(max_slots);
        let buf = w.alloc((slot * slots) as usize);
        let params =
            ReassemblyParams::for_stream(started, cam.config().quirks(), cam.config().nodrop);
        let mut cap = Capture::new(started, w.dev().handle, buf, params).unwrap();
        let mut frames = Vec::new();
        for id in 0..nbuf {
            cap.queue(FrameBuffer {
                id,
                len: started.max_frame_size,
            })
            .unwrap();
            frames.push(vec![0u8; started.max_frame_size as usize]);
        }
        Self {
            cap,
            frames,
            done: Vec::new(),
            stopped: None,
        }
    }

    /// One round: post, let `step` of virtual time pass, take every
    /// completion and do its copies; finished frames are recorded and
    /// their buffers queued again.
    pub fn step(&mut self, w: &mut World, step: Duration) {
        let sim = w.sim.clone();
        let dev = w.dev().handle;
        let _ = self.cap.fill(&mut w.host, &sim);
        w.advance(step);
        loop {
            let polled = w.host.poll(&sim);
            while let Some(c) = w.host.take_completion(dev, self.cap.endpoint()) {
                let Some(done) = self.cap.complete(&sim, &c) else {
                    continue;
                };
                for ev in done.events.as_slice() {
                    match *ev {
                        Event::Copy {
                            buffer,
                            offset,
                            src,
                            len,
                        } => {
                            let dst = &mut self.frames[buffer as usize]
                                [offset as usize..(offset + len) as usize];
                            self.cap.buffer().read_bytes(src as usize, dst);
                        }
                        Event::Frame(f) => {
                            let bytes = self.frames[f.buffer as usize][..f.bytes as usize].to_vec();
                            self.done.push((f, bytes));
                            let len = self.frames[f.buffer as usize].len() as u32;
                            let _ = self.cap.queue(FrameBuffer { id: f.buffer, len });
                        }
                        Event::Requeued { .. } => {}
                    }
                }
                self.cap.release(done.slot);
                if let Some(e) = done.stopped {
                    self.stopped = Some(e);
                }
            }
            if polled != usb::Polled::Backpressure {
                break;
            }
        }
    }

    /// Step until `n` frames are done or `limit` steps passed.
    pub fn run_until(&mut self, w: &mut World, n: usize, step: Duration, limit: usize) {
        for _ in 0..limit {
            if self.done.len() >= n || self.stopped.is_some() {
                break;
            }
            self.step(w, step);
        }
    }
}

/// The microframe.
pub const UFRAME: Duration = Duration::from_micros(125);

/// The format request for YUYV at a size.
pub fn yuyv(width: u16, height: u16) -> FormatRequest {
    FormatRequest {
        fourcc: FourCc::YUYV,
        width,
        height,
    }
}
