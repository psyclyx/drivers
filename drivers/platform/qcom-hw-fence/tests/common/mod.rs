//! The driver, the `SoCCP` and the clients' hardware.
#![allow(dead_code, reason = "each test file uses part of it")]
use core::cell::RefMut;
use qcom_hw_fence::{
    Client, Config, Controller, Event, Fence, Notice, Owner, Region, Reset, Share, State,
};
use qcom_hw_fence_model::{Bus, Host, Soccp, Ticks, Told, Tried};
use sim::SimMmio;

pub(crate) type Driver = Controller<SimMmio<Bus>, Tried, Ticks>;

/// A small table, so that fences meet, and short queues.
pub(crate) fn small(fences: u32) -> Config {
    let short = |s: Share| Share { entries: 8, ..s };
    Config {
        fences,
        shares: Config::CANOE.shares.map(short),
        spins: 200,
        ..Config::CANOE
    }
}

pub(crate) const GPU: Client = Client::Gpu;
pub(crate) const DISPLAY: Client = Client::Display(1);
pub(crate) const VPU: Client = Client::Vpu;
pub(crate) const IPE: Client = Client::Ipe;
pub(crate) const IFE: Client = Client::Ife;

pub(crate) struct World {
    pub(crate) host: Host,
    pub(crate) ticks: Ticks,
    pub(crate) f: Driver,
    pub(crate) told: Vec<Notice>,
}

impl World {
    pub(crate) fn cold(cfg: Config, seed: u64) -> Self {
        let host = Host::new(&cfg, seed);
        let ticks = Ticks::default();
        let f = Controller::new(host.frames(), host.memory(), ticks.clone(), cfg).unwrap();
        let told = vec![];
        Self {
            host,
            ticks,
            f,
            told,
        }
    }

    /// Everybody is there and the `SoCCP` is awake.
    pub(crate) fn ready(cfg: Config, seed: u64) -> Self {
        let mut w = Self::cold(cfg, seed);
        w.f.start(&w.host).unwrap();
        w.boot();
        for c in [GPU, VPU, IPE, IFE, DISPLAY, Client::Display(0)] {
            let _: Region = w.f.register(c, false).unwrap();
        }
        w.f.vote(&w.host, true).unwrap();
        assert_eq!(w.events(), [Event::Awake(true)]);
        w
    }

    pub(crate) fn boot(&mut self) {
        self.soccp().reboot();
        self.f.started(&self.host).unwrap();
        assert_eq!(self.events()[0], Event::Ready);
        assert_eq!(self.f.state(), State::Ready);
    }

    pub(crate) fn soccp(&self) -> RefMut<'_, Soccp> {
        self.host.soccp()
    }

    /// Let everybody finish, and hear what the `SoCCP` has to say.
    pub(crate) fn events(&mut self) -> Vec<Event> {
        let mut all = vec![];
        loop {
            self.host.settle();
            if !self.f.take_irq() {
                return all;
            }
            while let Some(e) = self.f.poll(&self.host).unwrap() {
                all.push(e);
            }
        }
    }

    pub(crate) fn fence(&mut self, client: Client, n: u64) -> Fence {
        self.f
            .create(&self.host, Owner::Client(client), 100, n)
            .unwrap()
    }

    pub(crate) fn wait(&mut self, client: Client, fence: &Fence) -> Option<u32> {
        let told = &mut self.told;
        self.f
            .wait(&self.host, client, fence, |n| told.push(n))
            .unwrap()
    }

    pub(crate) fn release(&mut self, fence: Fence) {
        self.f.release(&self.host, fence).unwrap();
    }

    pub(crate) fn reset(&mut self, client: Client, how: Reset) {
        let told = &mut self.told;
        self.f
            .reset(&self.host, client, how, |n| told.push(n))
            .unwrap();
    }

    /// The hardware is done with a job.
    pub(crate) fn done(&self, client: Client, fence: &Fence, error: u32) {
        self.soccp()
            .done(Host::number(client), fence.handle(), error);
    }

    /// The hardware looks into its queue: handles and errors.
    pub(crate) fn read(&self, client: Client) -> Vec<(u32, u32)> {
        let all = self.soccp().read(Host::number(client));
        all.iter().map(|t: &Told| (t.handle, t.error)).collect()
    }

    /// Interrupts since the last look.
    pub(crate) fn rings(&self, client: Client) -> usize {
        let to = match client {
            Client::Gpu => (4, 0),
            Client::Display(i) => (21, u32::from(i)),
            Client::Validation(i) => (3, 21 + u32::from(i)),
            Client::Ipe => (9, 0),
            Client::Vpu => (20, 0),
            Client::Ife => (12, 0),
        };
        self.soccp().rings.remove(&to).unwrap_or(0)
    }

    /// The `SoCCP` crashes, and the kernel deals with it.
    pub(crate) fn crash(&mut self) {
        self.soccp().crash();
        self.f.stopping(&self.host).unwrap();
        self.swept();
    }

    pub(crate) fn swept(&mut self) {
        let told = &mut self.told;
        self.f.stopped(&self.host, |n| told.push(n)).unwrap();
    }

    /// Nothing went wrong, and the table is empty.
    pub(crate) fn clean(&self) {
        let none: [String; 0] = [];
        assert_eq!(self.soccp().wrong, none);
        assert_eq!(self.soccp().used(), 0);
    }
}
