//! Shared harness: the simulated bus (`halos-usb-model`) with root-port
//! enumeration (`world`/`world_with`/`bring_up`), and an NCM function
//! bound over it with buffers for every pipe (`Net`).

#![allow(dead_code, unreachable_pub)]

use core::time::Duration;

use hw::time::ms;
use hw::{DmaBuffer, Segment};
use sim::{Sim, SimDma};
use usb::Completion;
use usb::config::Configuration;
use usb::enumerate::{self, Connect, Device};
use usb::host::HostController;
use usb::hub::Hub;
use usb::wire::ch9::Speed;
use usb_model::ncm::{EP_IN, EP_NOTIFY, NcmFunction, NcmModelConfig};
use usb_model::{ModelConfig, ModelHost, UsbModel, VirtualDevice};
use usb_ncm::{
    After, Binding, Config, LinkEvent, LinkState, Ncm, Push, RxParser, Timeouts, TxAggregator,
};

pub type S = Sim<UsbModel>;
pub type D = SimDma<UsbModel>;
pub type Cfg = Configuration<8, 16>;

pub struct World {
    pub sim: S,
    pub host: ModelHost,
    pub usb: usb::Config,
    pub scratch: D,
    pub root: Hub,
    pub devices: Vec<(Device, Cfg)>,
}

pub fn world() -> World {
    world_with(ModelConfig::default(), usb::Config::LINUX)
}

#[allow(clippy::large_types_passed_by_value)] // the workspace convention: `world_with` takes its configs by value
pub fn world_with(mc: ModelConfig, usb: usb::Config) -> World {
    let (sim, host) = ModelHost::world(mc);
    let scratch = sim.alloc(4096, 64);
    let root = Hub::root(&host);
    World {
        sim,
        host,
        usb,
        scratch,
        root,
        devices: Vec::new(),
    }
}

impl World {
    pub fn attach(&self, port: u8, dev: VirtualDevice) {
        self.host.with(|m, _| m.attach(port, dev));
    }

    pub fn alloc(&self, len: usize) -> D {
        self.sim.alloc(len, 64)
    }

    /// `hub_activate` on the root hub, then each changed root port:
    /// debounce, reset, address, configure. The last device's
    /// configuration blob is left in `scratch`.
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
            ));
            let Connect::Device(mut dev) = r? else {
                continue;
            };
            let config: Cfg = sim.run(enumerate::configure(
                &mut self.host,
                &sim,
                &self.usb,
                &mut dev,
                &mut self.scratch,
            ))?;
            self.devices.push((dev, config));
        }
        Ok(())
    }

    pub fn run<F: Future>(&self, f: F) -> F::Output {
        self.sim.run(f)
    }

    /// Poll the host until a completion for `(dev, ep)` shows up or
    /// `limit` of virtual time passes.
    pub fn wait_completion(&mut self, dev: &Device, ep: u8, limit: Duration) -> Option<Completion> {
        let end = self.sim.now() + limit;
        loop {
            self.host.poll(&self.sim);
            if let Some(c) = self.host.take_completion(dev.handle, ep) {
                return Some(c);
            }
            if self.sim.now() >= end {
                return None;
            }
            self.sim.advance(Duration::from_millis(1));
        }
    }
}

/// Config for the model's function, keyed as Linux's table is.
pub fn config_for(dev: &Device, config: &Cfg) -> Config {
    let intf = config.interface(0, 0).unwrap().desc;
    Config {
        timeouts: fast(),
        ..Config::for_usb(dev.descriptor.vendor_id, dev.descriptor.product_id, &intf).unwrap()
    }
}

/// Linux's bounds shortened for virtual time (the model answers at once).
pub fn fast() -> Timeouts {
    Timeouts {
        ctrl_get: ms(100),
        ctrl_set: ms(100),
        cancel: ms(100),
        ..Timeouts::LINUX
    }
}

/// A bound NCM function and buffers for every pipe.
pub struct Net {
    pub w: World,
    pub dev: Device,
    pub config: Cfg,
    pub cfg: Config,
    pub ncm: Ncm,
    pub alts: [u8; 32],
    pub tx: TxAggregator,
    pub rx: RxParser,
    pub link: LinkState,
    pub ntb_bufs: Vec<D>,
    pub next_buf: usize,
    pub rx_buf: D,
    pub notify_buf: D,
}

/// Enumerate a device with `mc` at `speed` and bind it with `tweak`
/// applied to the Linux config.
pub fn try_net(
    mc: NcmModelConfig,
    speed: Speed,
    tweak: impl FnOnce(&mut Config),
    model: impl FnOnce(&mut NcmFunction),
) -> (
    World,
    Device,
    Cfg,
    Config,
    Result<Ncm, usb_ncm::Error>,
    [u8; 32],
) {
    let mut w = world();
    let mut vd = NcmFunction::device(speed, mc);
    model(vd.class_mut::<NcmFunction>().unwrap());
    let port = if speed >= Speed::Super { 5 } else { 1 };
    w.attach(port, vd);
    w.bring_up().unwrap();
    let (mut dev, config) = w.devices[0].clone();
    let mut cfg = config_for(&dev, &config);
    tweak(&mut cfg);
    let mut alts = [0u8; 32];
    let sim = w.sim.clone();
    let r = Binding::detect(&cfg, &config).and_then(|b| {
        sim.run(Ncm::bind(
            &mut w.host,
            &sim,
            &cfg,
            &mut dev,
            &config,
            &b,
            &mut alts,
            &mut w.scratch,
        ))
    });
    (w, dev, config, cfg, r, alts)
}

pub fn net_with(mc: NcmModelConfig, speed: Speed, tweak: impl FnOnce(&mut Config)) -> Net {
    let (w, dev, config, cfg, r, alts) = try_net(mc, speed, tweak, |_| {});
    let ncm = r.unwrap();
    let tx = ncm.tx_aggregator(&cfg).unwrap();
    let rx = ncm.rx_parser(&cfg);
    let link = ncm.link_state();
    let ntb_bufs = (0..4).map(|_| w.alloc(tx.buffer_len())).collect();
    let rx_buf = w.alloc(ncm.rx_max as usize);
    let notify_buf = w.alloc(64);
    Net {
        w,
        dev,
        config,
        cfg,
        ncm,
        alts,
        tx,
        rx,
        link,
        ntb_bufs,
        next_buf: 0,
        rx_buf,
        notify_buf,
    }
}

pub fn net() -> Net {
    net_with(NcmModelConfig::default(), Speed::High, |_| {})
}

pub const LIMIT: Duration = Duration::from_millis(50);

impl Net {
    /// Run `f` on the model's NCM function.
    pub fn model<R>(&self, f: impl FnOnce(&mut NcmFunction) -> R) -> R {
        self.w.host.with(|m, _| {
            let port = if m.device_mut(1).is_some() { 1 } else { 5 };
            f(m.device_mut(port)
                .unwrap()
                .class_mut::<NcmFunction>()
                .unwrap())
        })
    }

    /// Finish the open NTB, send it and wait for the OUT completion(s).
    pub fn flush(&mut self) -> Option<usb_ncm::Ntb> {
        let i = self.next_buf;
        let ntb = self.tx.finish(&mut self.ntb_bufs[i])?;
        self.next_buf = (i + 1) % self.ntb_bufs.len();
        let sim = self.w.sim.clone();
        self.ncm
            .transmit(&mut self.w.host, &sim, &self.dev, &ntb, i as u32)
            .unwrap();
        let out = self.ncm.bulk_out.address;
        // One completion, with or without URB_ZERO_PACKET.
        let c = self
            .w
            .wait_completion(&self.dev.clone(), out, LIMIT)
            .unwrap();
        assert_eq!(c.status, Ok(()));
        Some(ntb)
    }

    /// Push every frame, sending NTBs as they fill, then flush.
    pub fn send(&mut self, frames: &[Vec<u8>]) -> Vec<usb_ncm::Ntb> {
        let mut sent = Vec::new();
        for f in frames {
            loop {
                let i = self.next_buf;
                match self.tx.push(&mut self.ntb_bufs[i], f) {
                    Push::Queued { ready: false } | Push::Dropped => break,
                    Push::Queued { ready: true } => {
                        sent.extend(self.flush());
                        break;
                    }
                    Push::Full => sent.extend(self.flush()),
                    Push::BufferTooSmall => panic!("buffer too small"),
                }
            }
        }
        sent.extend(self.flush());
        sent
    }

    /// One receive transfer; the frames parsed from it (`None`: no
    /// completion or an error status).
    pub fn recv_once(&mut self) -> Result<Vec<Vec<u8>>, Completion> {
        let sim = self.w.sim.clone();
        let seg = Segment::new(self.rx_buf.bus_addr(), self.ncm.rx_max);
        self.ncm
            .submit_rx(&mut self.w.host, &sim, &self.dev, seg, 7)
            .unwrap();
        let Some(c) = self.w.wait_completion(&self.dev.clone(), EP_IN, LIMIT) else {
            let _ = sim.run(self.w.host.cancel(&sim, self.dev.handle, EP_IN, LIMIT));
            return Ok(Vec::new());
        };
        if c.status.is_err() {
            return Err(c);
        }
        let mut out = Vec::new();
        if let Ok(it) = self.rx.receive(&sim, &self.rx_buf, c.transferred) {
            for d in it {
                let mut v = vec![0u8; d.len as usize];
                self.rx_buf.read_bytes(d.offset as usize, &mut v);
                out.push(v);
            }
        }
        Ok(out)
    }

    /// Receive until the device has nothing more.
    pub fn recv_all(&mut self) -> Vec<Vec<u8>> {
        let mut all = Vec::new();
        loop {
            let got = self.recv_once().expect("rx transfer failed");
            if got.is_empty() && self.model(|m| m.to_host.is_empty() && m.raw_in.is_empty()) {
                return all;
            }
            all.extend(got);
        }
    }

    /// Read the notification endpoint until it NAKs; the events seen.
    pub fn notifications(&mut self) -> Vec<LinkEvent> {
        let sim = self.w.sim.clone();
        let mut ev = Vec::new();
        loop {
            let seg = Segment::new(self.notify_buf.bus_addr(), 64);
            self.ncm
                .submit_status(&mut self.w.host, &sim, &self.dev, seg, 9)
                .unwrap();
            let Some(c) =
                self.w
                    .wait_completion(&self.dev.clone(), EP_NOTIFY, Duration::from_millis(5))
            else {
                let _ = sim.run(self.w.host.cancel(&sim, self.dev.handle, EP_NOTIFY, LIMIT));
                return ev;
            };
            assert_eq!(After::from_status(&c.status), After::Resubmit);
            ev.extend(self.link.receive(&sim, &self.notify_buf, c.transferred));
        }
    }
}

/// An Ethernet-looking frame of `len` bytes with a recognisable pattern.
pub fn frame(len: usize, tag: u8) -> Vec<u8> {
    (0..len).map(|i| (i as u8).wrapping_mul(31) ^ tag).collect()
}
