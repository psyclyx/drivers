//! Synthetic virtual link and test IP packets.
#![allow(dead_code)]
use hw::{
    Bound, Clock, Diag,
    time::{ms, us},
};
use qmap::Mode;
use qmi::data::Endpoint;
use raw_ip::Version;
use rmnet::{
    Bearer, Binding, Client, Config, Control, Controller, Direction, Flow, Format, Interface, Key,
    Service, Tables, Timeouts,
};
use sim::{DMA_BASE, FlatRegs, Sim};
pub(crate) const MUX: u8 = 7;
pub(crate) const EP: Endpoint = Endpoint {
    kind: Endpoint::EMBEDDED,
    interface: 23,
};
pub(crate) const KEY: Key = Key {
    mux: MUX,
    bearer: 9,
};
pub(crate) const MARK: Binding = Binding {
    mux: MUX,
    mark: 0,
    version: Version::V4,
};
pub(crate) const fn config(mode: Control) -> Config {
    Config {
        control: mode,
        timeouts: Timeouts {
            service: Bound::new(ms(4), us(20)),
            ..Timeouts::LINUX
        },
        ..Config::LINUX
    }
}
pub(crate) const fn format(mode: Mode) -> Format {
    let dir = Direction {
        mode,
        datagrams: 16,
        bytes: 16384,
    };
    let mut f = Format {
        up: dir,
        down: dir,
        alignment: 4,
    };
    if matches!(mode, Mode::UplinkV4 | Mode::DownlinkV4) {
        f.up.mode = Mode::UplinkV4;
        f.down.mode = Mode::DownlinkV4;
    }
    f
}
#[derive(Default)]
pub(crate) struct Banks {
    pub(crate) interfaces: [Interface; 4],
    pub(crate) bearers: [Bearer; 4],
    pub(crate) flows: [Flow; 6],
}
impl Banks {
    pub(crate) fn tables(&mut self) -> Tables<'_> {
        Tables {
            interfaces: &mut self.interfaces,
            bearers: &mut self.bearers,
            flows: &mut self.flows,
        }
    }
    pub(crate) fn start(
        &mut self,
        h: &(impl Clock + Diag),
        cfg: Config,
        f: Format,
    ) -> Controller<'_> {
        let mut c = Controller::new(self.tables(), cfg).unwrap();
        c.start(h, f).unwrap();
        c.bind(MUX, 1500, Some(2)).unwrap();
        c
    }
    pub(crate) fn bearer(&mut self, h: &(impl Clock + Diag), cfg: Config) -> Controller<'_> {
        let mut c = self.start(h, cfg, format(Mode::V5));
        c.activate(KEY).unwrap();
        c.map(MARK, KEY.bearer).unwrap();
        c
    }
}
pub(crate) fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub(crate) type EndpointClient = Client<[u8; 256], [u8; 1024]>;
pub(crate) fn client(service: Service) -> EndpointClient {
    Client::new(service, [0; 256], [0; 1024]).unwrap()
}
pub(crate) fn ip(v6: bool, tcp: bool, payload: &[u8]) -> Vec<u8> {
    let network = if v6 { 40 } else { 20 };
    let transport = if tcp { 20 } else { 8 };
    let at = network + transport;
    let mut b = vec![0; at + payload.len()];
    let proto = if tcp { 6 } else { 17 };
    if v6 {
        b[0] = 0x60;
        b[6] = proto;
        b[7] = 64;
        b[23] = 11;
        b[39] = 12;
    } else {
        b[0] = 0x45;
        b[4..6].copy_from_slice(&0xfffeu16.to_be_bytes());
        b[8] = 64;
        b[9] = proto;
        b[12..20].copy_from_slice(&[192, 0, 2, 4, 198, 51, 100, 8]);
    }
    b[network..network + 4].copy_from_slice(&[0, 80, 0x91, 0x82]);
    if tcp {
        b[network + 4..network + 8].copy_from_slice(&0xffff_fffcu32.to_be_bytes());
        b[network + 12] = 0x50;
        b[network + 13] = if payload.is_empty() { 0x10 } else { 0x99 };
    }
    b[at..].copy_from_slice(payload);
    raw_ip::repair(&mut b, raw_ip::Checksum::Full).unwrap();
    b
}
pub(crate) fn udp(data: &[u8]) -> Vec<u8> {
    ip(false, false, data)
}
pub(crate) fn command(p: qmap::dfc::Packet) -> Vec<u8> {
    let mut b = vec![0; 32];
    let n = p.write(&mut b).unwrap();
    b.truncate(n);
    b
}
pub(crate) fn packet(b: &[u8]) -> qmap::dfc::Packet {
    let f = Mode::Plain.parse(b).unwrap();
    qmap::dfc::Packet::parse(qmap::control::Command::parse(f).unwrap()).unwrap()
}
pub(crate) fn grant(n: u32) -> qmap::dfc::Grant {
    qmap::dfc::Grant {
        bytes: n,
        received: None,
        bidirectional: false,
    }
}
