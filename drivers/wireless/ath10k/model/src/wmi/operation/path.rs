//! Simulated consent, confirmation and teardown of a matched NDP.
use super::{ByteSource, Ctx, MacAddr, Model, Tlvs};
use qca_fw::wmi::Writer;

/// Firmware allocation associated with a single data interface.
#[derive(Debug, Clone, Copy)]
pub struct Path {
    /// Assigned by firmware on successful initiation.
    pub instance: u32,
    /// Matched publishing service.
    pub service: u32,
    /// Publisher's discovery identity.
    pub discovery: MacAddr,
    /// Its data interface after negotiation.
    pub peer: Option<MacAddr>,
    /// Confirmed by both sides.
    pub active: bool,
}

impl Model {
    /// The matched peer agrees to negotiate. Firmware reports the
    /// peer's data interface, triggering a host PEER_CREATE.
    pub fn nan_accept(&mut self, cx: &mut Ctx, vdev: u8, peer: MacAddr) -> bool {
        let Some(path) = self.radio.paths.get_mut(&vdev) else {
            return false;
        };
        if path.peer.is_some() || !peer.is_valid() {
            return false;
        }
        path.peer = Some(peer);
        let mut fixed = [0u32; 18];
        fixed[0] = vdev.into();
        fixed[3] = path.service;
        fixed[4] = path.discovery.0.u32_at(0);
        fixed[5] = path.discovery.0.u16_at(4).into();
        fixed[6] = peer.0.u32_at(0);
        fixed[7] = peer.0.u16_at(4).into();
        fixed[8] = path.instance;
        self.response(cx, 0x38005, None, |w| {
            w.words(510, &fixed).unwrap();
            for _ in 0..3 {
                w.push(17, &[]).unwrap();
            }
        });
        true
    }

    /// Confirm an offered path, or reject a pending negotiation.
    pub fn nan_confirm(&mut self, cx: &mut Ctx, vdev: u8, accepted: bool) -> bool {
        let Some(p) = self.radio.paths.get_mut(&vdev) else {
            return false;
        };
        if p.active || accepted && p.peer.is_none() {
            return false;
        }
        let address = p.peer.unwrap_or_default().0;
        let values = [
            vdev.into(),
            p.instance,
            address.u32_at(0),
            address.u16_at(4).into(),
            u32::from(!accepted),
            0,
            0,
            0,
            u32::from(accepted),
            u32::from(accepted),
        ];
        if accepted {
            p.active = true;
        } else {
            self.radio.paths.remove(&vdev);
        }
        let mhz = self.radio.ports[&vdev].channel.unwrap();
        self.response(cx, 0x38006, None, |w| {
            w.words(511, &values).unwrap();
            w.push(17, &[]).unwrap();
            w.push(17, &[]).unwrap();
            if accepted {
                Writer::array(w.reserve(18, 28).unwrap())
                    .words(80, &[mhz, mhz, 0, 0, 0, 0])
                    .unwrap();
                w.words(16, &[1]).unwrap();
            }
        });
        true
    }

    /// Peer-driven disconnect. A prior host end request is unnecessary.
    pub fn nan_disconnect(&mut self, cx: &mut Ctx, vdev: u8) -> bool {
        let Some(p) = self.radio.paths.remove(&vdev) else {
            return false;
        };
        let address = p.peer.unwrap_or_default().0;
        self.response(cx, 0x38007, None, |w| {
            Writer::array(w.reserve(18, 32).unwrap())
                .words(
                    512,
                    &[
                        2,
                        vdev.into(),
                        2,
                        p.instance,
                        address.u32_at(0),
                        address.u16_at(4).into(),
                        0,
                    ],
                )
                .unwrap();
        });
        true
    }

    pub(super) fn initiate(
        &mut self,
        cx: &mut Ctx,
        v: &[u8],
        body: &[u8],
        credit: Option<u8>,
    ) -> Option<()> {
        let vdev = u8::try_from(v.u32_at(0)).ok()?;
        let interface = self.radio.ports.get(&vdev)?;
        let (subscription, service, discovery) = self.radio.nan.found?;
        if interface.role != [7, 0]
            || interface.bssid != Some(interface.mac)
            || !self.radio.peers.contains_key(&(vdev, interface.mac))
            || self.radio.paths.contains_key(&vdev)
            || !self.radio.nan.subscriptions.contains_key(&subscription)
            || v.u32_at(8) != service
            || v[12..18] != discovery.0
            || v[18..].iter().any(|x| *x != 0)
        {
            return None;
        }
        let mut fields = Tlvs::new(body).skip(1);
        let channel = fields.next()?.ok()?;
        if channel.tag != 80 || channel.value != [0; 24] {
            return None;
        }
        for _ in 0..5 {
            let arg = fields.next()?.ok()?;
            if arg.tag != 17 || !arg.value.is_empty() {
                return None;
            }
        }
        if fields.next().is_some() {
            return None;
        }
        let status = self.rejected();
        let txn = v.u32_at(4);
        let instance = 0x10000 + txn;
        self.radio.nan.found = None;
        if status == 0 {
            self.radio.paths.insert(
                vdev,
                Path {
                    instance,
                    service,
                    discovery,
                    peer: None,
                    active: false,
                },
            );
        }
        self.response(cx, 0x38002, credit, |w| {
            w.words(507, &[vdev.into(), txn, status, 0, instance])
                .unwrap();
        });
        Some(())
    }

    pub(super) fn end_path(
        &mut self,
        cx: &mut Ctx,
        v: &[u8],
        body: &[u8],
        credit: Option<u8>,
    ) -> Option<()> {
        let entry = Tlvs::find(body, 18).ok()?;
        if body.len() != 28
            || entry.len() != 16
            || entry.u32_at(0) != (19 << 16) | 0x0c
            || entry[8..] != [0; 8]
        {
            return None;
        }
        let (&vdev, _) = self
            .radio
            .paths
            .iter()
            .find(|(_, p)| p.instance == entry.u32_at(4))?;
        let status = self.rejected();
        self.response(cx, 0x38004, credit, |w| {
            w.words(509, &[v.u32_at(0), status, 0]).unwrap();
            w.push(18, &[]).unwrap();
            w.push(18, &[]).unwrap();
        });
        if status == 0 {
            self.nan_disconnect(cx, vdev);
        }
        Some(())
    }
}
