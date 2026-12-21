//! Input envelope intersection and PDO selection.
use super::{Config, Port, State};
use crate::{Envelope, Input, Invalid, Limits, Point, Result, Unsupported, error::local};
use usb_pd::{
    Message, Revision,
    power::{Draw, Offer, Request},
};

/// A particular requested operating point together with the exact PDO
/// used for validation. New advertisements do not mutate old agreements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Contract {
    /// Source PDO.
    pub offer: Offer,
    /// Received or submitted RDO.
    pub request: Request,
}
impl Contract {
    /// Programmable power.
    pub const fn pps(self) -> bool {
        matches!(self.request.draw, Draw::Pps(..))
    }
    /// Exact output and requested operating current for fixed or PPS
    /// contracts. Variable and battery PDOs need a separate measurement.
    pub const fn point(self) -> Option<Point> {
        match (self.offer, self.request.draw) {
            (Offer::Fixed { mv, .. }, Draw::Current(ma, _))
            | (Offer::Pps { .. }, Draw::Pps(mv, ma)) => {
                if let (Some(uv), Some(ua)) = (mv.checked_mul(1000), ma.checked_mul(1000)) {
                    Some(Point { uv, ua })
                } else {
                    None
                }
            }
            _ => None,
        }
    }
}
fn full(l: Limits, o: Offer) -> bool {
    match o {
        Offer::Fixed { mv: max, ma, .. }
        | Offer::Variable { max, ma, .. }
        | Offer::Pps { max, ma, .. } => l.allows(Point {
            uv: max * 1000,
            ua: ma * 1000,
        }),
        Offer::Battery { min, max, mw } => {
            max * 1000 <= l.max_uv
                && mw * 1000 <= l.max_uw
                && u64::from(mw) * 1_000_000 <= u64::from(min) * u64::from(l.max_ua)
        }
    }
}
pub(super) fn validate(cfg: &Config) -> Result<()> {
    if cfg.limits.current(5_000_000) < 10_000 {
        return Err(Invalid::Limits.into());
    }
    if let Some(caps) = cfg.source {
        for &raw in caps.words(cfg.revision) {
            if !full(cfg.limits, Offer::decode(raw).map_err(local)?) {
                return Err(Invalid::Limits.into());
            }
        }
    }
    Ok(())
}
fn range(local: Offer, src: Offer, l: Limits) -> Option<(u32, u32, u32)> {
    match (local, src) {
        (Offer::Fixed { mv, ma, .. }, Offer::Fixed { mv: v, ma: i, .. }) if mv == v => {
            Some((mv, mv, ma.min(i).min(l.current(mv * 1000) / 1000)))
        }
        (
            Offer::Variable {
                min: lo,
                max: hi,
                ma,
                ..
            },
            Offer::Variable { min, max, ma: i },
        ) if min >= lo && max <= hi => {
            Some((min, max, ma.min(i).min(l.current(max * 1000) / 1000)))
        }
        (
            Offer::Battery {
                min: lo,
                max: hi,
                mw,
            },
            Offer::Battery {
                min,
                max,
                mw: power,
            },
        ) if min >= lo && max <= hi && max * 1000 <= l.max_uv => {
            let clamp = u64::from(min) * u64::from(l.max_ua) / 1_000_000;
            Some((
                min,
                max,
                u64::from(mw.min(power).min(l.max_uw / 1000)).min(clamp) as u32,
            ))
        }
        _ => None,
    }
}
impl Port {
    fn caps(&self) -> Result<Message> {
        if self.roles.source || self.state != State::Ready {
            return Err(Invalid::State.into());
        }
        self.offers.ok_or(Unsupported::Offer.into())
    }
    fn alternatives(&self) -> impl Iterator<Item = Offer> + '_ {
        self.cfg
            .sink
            .as_ref()
            .into_iter()
            .flat_map(|caps| caps.words(self.roles.revision))
            .filter_map(|w| Offer::decode(*w).ok())
    }
    fn permitted(&self, src: Offer) -> u32 {
        self.alternatives()
            .filter_map(|o| range(o, src, self.cfg.limits))
            .map(|(_, _, x)| x)
            .max()
            .unwrap_or(0)
    }
    fn draw(&self, pos: u8, draw: Draw) -> Result<Request> {
        Ok(Request {
            position: pos,
            draw,
            usb: self.cfg.sink.ok_or(Invalid::Role)?.fixed().usb(),
            no_suspend: self.cfg.no_suspend,
            mismatch: false,
        })
    }
    /// Prefer the fixed offer delivering the greatest allowed power,
    /// breaking ties by the first advertised PDO. Mark a mismatch when
    /// the operating power requested by the host is unavailable.
    pub fn best_fixed(&self, need_uw: u32) -> Result<Request> {
        let caps = self.caps()?;
        let mut best = None;
        let mut power = 0;
        for pos in 1..=caps.count() {
            if let Ok(src @ Offer::Fixed { mv, .. }) = caps.offer(pos) {
                let ma = self.permitted(src) / 10 * 10;
                let uw = mv * ma;
                if uw > power {
                    let mut req = self.draw(pos, Draw::Current(ma, ma))?;
                    req.mismatch = uw < need_uw;
                    best = Some(req);
                    power = uw;
                }
            }
        }
        best.ok_or(Unsupported::Offer.into())
    }
    /// Usable window for one PPS APDO. Query Source Capabilities Extended
    /// first when the source sets its power-limited flag.
    pub fn envelope(&self, position: u8) -> Result<Envelope> {
        let src = self.caps()?.offer(position).map_err(local)?;
        if self.roles.revision != Revision::R3 {
            return Err(Unsupported::Revision.into());
        }
        let Offer::Pps {
            min,
            max,
            ma,
            limited,
        } = src
        else {
            return Err(Unsupported::Offer.into());
        };
        let max_uw = if limited {
            u32::from(self.pdp.filter(|v| *v != 0).ok_or(Unsupported::Power)?) * 1_000_000
        } else {
            u32::MAX
        };
        self.alternatives()
            .filter_map(|local| {
                let Offer::Pps {
                    min: lo,
                    max: hi,
                    ma: i,
                    ..
                } = local
                else {
                    return None;
                };
                let limits = self.cfg.limits.intersect(Limits {
                    max_uv: hi.min(max) * 1000,
                    max_ua: i.min(ma) * 1000,
                    max_uw,
                });
                let e = Envelope {
                    input: Input::Usb,
                    min_uv: lo.max(min) * 1000,
                    step_uv: 20_000,
                    step_ua: 50_000,
                    limits,
                };
                e.allows(Point {
                    uv: e.min_uv,
                    ua: e.step_ua,
                })
                .then_some(e)
            })
            .max_by_key(|e| e.limits.max_ua as u64 * e.limits.max_uv as u64)
            .ok_or(Unsupported::Offer.into())
    }
    /// Build an exact PPS request for a caller-selected APDO.
    pub fn programmable(&self, position: u8, p: Point) -> Result<Request> {
        if !self.envelope(position)?.allows(p) {
            return Err(Invalid::Limits.into());
        }
        self.draw(position, Draw::Pps(p.uv / 1000, p.ua / 1000))
    }
    /// Check a custom request against local capabilities and source limits.
    pub fn validate(&self, r: Request) -> Result<Contract> {
        let offer = self.caps()?.offer(r.position).map_err(local)?;
        r.encode(offer).map_err(local)?;
        match r.draw {
            Draw::Pps(mv, ma) => {
                self.programmable(
                    r.position,
                    Point {
                        uv: mv * 1000,
                        ua: ma * 1000,
                    },
                )?;
            }
            Draw::Current(op, max) | Draw::Power(op, max) => {
                let cap = self.permitted(offer);
                if op > cap || (!r.mismatch && max > cap) {
                    return Err(Invalid::Limits.into());
                }
            }
        }
        Ok(Contract { offer, request: r })
    }
}
