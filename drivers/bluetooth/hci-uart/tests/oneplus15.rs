//! The Bluetooth half of the OnePlus 15 in one piece: shared power
//! sequencing, the two-wire GENI port, setup, the HCI host core and the
//! SoundWire audio ports. The radio only sees bytes the engine sent.
mod common;
use bt_hci::{Control, Data, Link, Transport, XportError};
use btfm_swr::{Change, Codec, Dai, Params, Variant};
use common::*;
use hci_uart::{Config, Controller, NoWake, command_only, qca::Image};
use hci_uart_model::{ModelConfig, Profile, Radio};
use hw::{Diag, Kind, Sleep, error::BusError, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_geni::{Payloads, Protocol, uart::DmaPort, uart::Source};
use qcom_geni_model::GeniModel;
use qcom_wcn_power::{Client, Line as Wire, canoe};
use sim::{DMA_BASE, Sim};
use soundwire::{Frame, Mapping, Number, Port, Protocol as Audio, Schedule, Timing};
use std::collections::VecDeque;
use uart::{Flow, Line, Uart};
use uart_model::Peer;

const START: Line = Line::new(115_200, Flow::Ready);
const MONO: Params = Params {
    hz: 48_000,
    channels: 1,
    codec: Codec::Plain,
};

/// The two wires between the engine and the radio.
struct Wires<'a, U> {
    sim: &'a Sim<GeniModel>,
    uart: U,
    line: Line,
    radio: Radio,
    rx: VecDeque<u8>,
    fed: usize,
}
impl<U: Uart> Uart for Wires<'_, U> {
    type Error = U::Error;
    async fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        line: Line,
    ) -> Result<(), U::Error> {
        assert_eq!(line.flow, Flow::Ready, "RTS and CTS are not wired");
        self.uart.set_line(h, line).await?;
        self.line = line;
        self.radio.switched(line, &mut self.rx);
        Ok(())
    }
    fn write(&mut self, src: &[u8]) -> Result<usize, U::Error> {
        let at = self.sim.with_device(|m, _| m.tx.len());
        let n = self.uart.write(src)?;
        self.sim
            .with_device(|m, _| self.radio.receive(self.line, &m.tx[at..], &mut self.rx));
        Ok(n)
    }
    fn read(&mut self, dst: &mut [u8]) -> Result<usize, U::Error> {
        if self.fed == 0 && !self.rx.is_empty() {
            let limit = self.rx.len().min(16);
            let chunk = &self.rx.make_contiguous()[..limit];
            self.fed = self.sim.with_device(|m, cx| m.receive_burst(cx, chunk));
            self.rx.drain(..self.fed);
        }
        let n = self.uart.read(dst)?;
        self.fed -= n;
        Ok(n)
    }
    fn tx_idle(&mut self) -> Result<bool, U::Error> {
        self.uart.tx_idle()
    }
}
fn class(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn link(e: XportError) -> Kind {
    match e {
        XportError::Gone => Kind::Gone,
        _ => Kind::Device,
    }
}
fn host(e: bt_hci::Error) -> Kind {
    e.kind()
}

/// One call's audio on manager port 1, the phone's map for playback.
async fn call_audio(
    s: &Sim<GeniModel>,
    link: &mut btfm_swr_model::Radio,
    audio: &mut btfm_swr::Controller,
) -> Result<(), Kind> {
    audio.reset(link, s, Number::FIRST).await.map_err(class)?;
    audio.bind(link, s, Number::FIRST).await.map_err(class)?;
    let request = audio.requests(Change::Open(Dai::Playback, MONO));
    let request = request.map_err(class)?.next().unwrap();
    let map = [Mapping {
        target: request.target,
        port: Port::new(1).unwrap(),
        channels: 1,
    }];
    let timing = Timing {
        full: true,
        word: Some(16),
        ..Timing::new(400, 0)
    };
    let path = request
        .connect(request.resolve(&map).unwrap(), Audio::Pcm, timing, timing)
        .unwrap();
    let paths = [path];
    let plan = |p| Schedule::new(9_600_000, Frame::new(50, 16).unwrap(), p).unwrap();
    audio
        .open(link, s, Dai::Playback, MONO, plan(&paths))
        .await
        .map_err(class)?;
    let port = Variant::Ganges.port(Dai::Playback).unwrap();
    assert_eq!(link.channels(port), 1);
    let close = audio.close(link, s, Dai::Playback, plan(&[])).await;
    close.map_err(class)
}

fn phone(plan: &Removal) -> Result<(), Kind> {
    let protocol = Protocol::Uart {
        baud: START.baud,
        flow: false,
    };
    let s = Sim::new(
        GeniModel::new(qcom_geni_model::ModelConfig::new(protocol.id())),
        DMA_BASE,
    );
    let result = s
        .run_within(ms(5000), async {
            let mut board = qcom_wcn_power_model::Model::new(
                qcom_wcn_power_model::ModelConfig::new(&canoe::WLAN, &canoe::BLUETOOTH),
            );
            let mut power = qcom_wcn_power::Controller::new(canoe::CONFIG).unwrap();
            power.configure(&mut board, &s).await.map_err(class)?;
            // WLAN runs beside it on the same chip.
            power.wlan_on(&mut board, &s).await.map_err(class)?;

            let data = Payloads {
                tx: s.alloc(64, 64),
                rx: s.alloc(2048, 64),
            };
            let source = async |baud| {
                let clocks = [(7_372_800, 0), (48_000_000, 1), (64_000_000, 2)];
                Source::select(&clocks.map(|(hz, index)| Source { hz, index }), baud)
            };
            let cfg = qcom_geni::Config::sm8850(protocol, 7_372_800);
            let ring = s.alloc(2048, 64);
            let mut engine = DmaPort::new(Faulty::new(s.mmio(), plan), &s, data, ring, cfg, source)
                .map_err(class)?;

            power.bluetooth_on(&mut board, &s).await.map_err(class)?;
            engine.start(&s).await.map_err(class)?;
            let mut cfg = ModelConfig::new(Profile::Peach);
            (cfg.soc, cfg.board) = (0x4021_0200, 0x12);
            let mut u = Wires {
                sim: &s,
                uart: &mut engine,
                line: START,
                radio: Radio::new(cfg),
                rx: VecDeque::new(),
                fed: 0,
            };
            u.radio.powered = board.line(Wire::BluetoothEnable);

            let mut buffers = Buffers::new();
            let cfg = Config {
                line: START,
                ..fast()
            };
            let mut c = Controller::new(&mut buffers.rx, &mut buffers.tx, cfg).unwrap();
            // UWB has to wait while Bluetooth loads the shared cores.
            assert!(power.request(Client::Bluetooth).unwrap());
            let cores = shared(&mut c, &mut u, &s, PEACH).await.map_err(class)?;
            assert_eq!(cores.board, Some(0x12));
            power.release(Client::Bluetooth).unwrap();
            let version = c.probe_wcn(&mut u, &s, PEACH).await.map_err(class)?;
            let (image, mut nvram) = (patch(300, 3), nvm());
            let files = single(PEACH, &image, &mut nvram, true);
            let up = c.load_wcn(&mut u, &s, Image::Files(files), Some(ADDRESS));
            let up = up.await.map_err(class)?;
            assert_eq!((up.board, up.detected.address), (Some(0x12), Some(ADDRESS)));

            // The version read over HCI selects the audio layout.
            let variant = Variant::for_soc(version.soc).unwrap();
            let mut audio = btfm_swr::Controller::new(variant, btfm_swr::Config::LINUX);
            let ganges = btfm_swr_model::ModelConfig::new(variant.id());
            let mut sound = btfm_swr_model::Radio::new(ganges);

            let peer = u.radio.config().hci.peers[0].bdaddr;
            let mut control = Control::new(bt_hci::Config::with_quirks(up.detected.quirks));
            let mut data = Data::<2>::new();
            {
                let mut port = c.port(&mut u, &s, command_only, NoWake);
                let mut hci = Link::new(&mut port, &mut data, |_, _| {});
                control.up(&s, &mut hci).await.map_err(host)?;
                let peer = control.create_connection(&s, &mut hci, peer);
                let handle = peer.await.map_err(host)?.handle;
                call_audio(&s, &mut sound, &mut audio).await?;
                let bye = control.disconnect_user(&s, &mut hci, handle);
                bye.await.map_err(host)?;
                control.close(&s, &mut hci).await.map_err(host)?;
                port.open(&s).await.map_err(link)?;
                port.shutdown(&s).await.map_err(class)?;
            }
            assert!(u.radio.shutdown);
            assert_eq!((u.radio.errors, u.radio.baud), (0, 115_200));
            assert!(!u.radio.active);
            c.after_reset(&s);
            engine.stop(&s).await.map_err(class)?;
            power.bluetooth_off(&mut board, &s).await.map_err(class)?;
            assert!(!board.line(Wire::BluetoothEnable) && board.line(Wire::WlanEnable));
            assert_eq!(power.need(Client::Bluetooth), qcom_wcn_power::Need::Off);
            power.wlan_off(&mut board, &s).await.map_err(class)?;
            assert!(board.dark() && board.violations.is_empty());
            Ok(())
        })
        .expect("bounded");
    let geni = qcom_geni::regs::GENI;
    assert_eq!(audit::fences(&s.records(), geni).count(), 0);
    assert_eq!(audit::sync(&s.records(), geni).count(), 0);
    result
}

#[test]
fn power_serial_host_and_audio_compose() {
    phone(&Removal::after(u64::MAX)).unwrap();
}

#[test]
fn removal_at_every_access() {
    let plan = Removal::after(u64::MAX);
    phone(&plan).unwrap();
    println!("{} accesses", plan.accesses());
    assert!(plan.accesses() > 500);
    for k in 0..=plan.accesses() {
        let fault = Removal::after(k);
        match phone(&fault) {
            Ok(()) => assert_eq!(fault.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "k={k}"),
        }
    }
}
