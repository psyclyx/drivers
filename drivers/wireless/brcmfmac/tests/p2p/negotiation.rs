//! Group Owner exchanges on real station control and event buffers.
use super::*;
use brcmfmac::{
    device::station::{WlcVersion, p2p::Negotiation},
    wire::wl::{
        code,
        p2p::action::{Candidate, Format, Incoming, V1_BYTES, V2_BYTES},
    },
};
use hw::ByteSource;
use proptest::prelude::*;
use wlan::p2p::{Action as Go, Kind as Step, Message, Profile};

fn profile(local: bool) -> Profile<'static> {
    Profile {
        device: if local { DEVICE } else { PEER }.0,
        interface: if local { GROUP } else { PEER }.0,
        device_type: [1, 2],
        name: if local { "local" } else { "peer" },
        ssid: if local { b"DIRECT-ab" } else { b"DIRECT-test" },
        timeout: [9, 8],
        country: *b"XX",
        intent: if local { 2 } else { 9 },
        listen: channel(2437).primary(),
        operating: channel(5180).primary(),
    }
}

fn incoming(tx: &Go) -> Vec<u8> {
    let mut b = protocol::receive(3);
    b.truncate(36);
    b[24..30].copy_from_slice(&tx.peer());
    b[30..36].copy_from_slice(&tx.bssid());
    let mut body = [0; 192];
    let n = tx.encode(&mut body).unwrap();
    b.extend_from_slice(&body[..n]);
    b
}
fn invite() -> Go {
    Go::request(
        Profile {
            intent: 1,
            ..profile(false)
        },
        DEVICE.0,
        35,
        false,
    )
    .unwrap()
}
fn notification(data: &[u8]) -> Event<'_> {
    Event {
        flags: 0,
        kind: Kind::ACTION_RX,
        status: 0,
        reason: 0,
        auth: 0,
        peer: PEER,
        name: b"p2p0",
        interface: 0,
        bss: 1,
        data,
    }
}
fn answer(format: Format) -> Negotiation<'static> {
    let b = incoming(&invite());
    Negotiation::Response {
        format,
        local: profile(true),
        approved: PEER,
        request: Incoming::parse(notification(&b)).unwrap().unwrap(),
    }
}
fn inject(s: &S, tx: &Go) {
    s.with_device(|m, cx| {
        assert!(
            m.station
                .as_mut()
                .unwrap()
                .management(false, tx.device(), &incoming(tx))
        );
        m.work(cx);
    });
}
fn sent(s: &S) -> Message {
    edit(s, |s| {
        Message::parse(&s.direct.as_ref().unwrap().actions.sent.last().unwrap().body)
            .unwrap()
            .unwrap()
    })
}

impl Fixture<'_> {
    fn abi(&mut self, major: u16, legacy: bool) -> Format {
        edit(&self.s, |s| {
            s.wlc_version = [major, 4];
            s.direct.as_mut().unwrap().actions.legacy = legacy;
        });
        let mut control = self
            .control
            .session(&mut self.radio, &self.s, 0, |_| panic!());
        let version = self.s.run(control.wlc_version()).unwrap();
        assert_eq!(
            version,
            WlcVersion {
                major,
                minor: 4,
                epi: [20, 2, 0, 43]
            }
        );
        let format = self.s.run(control.p2p_format()).unwrap();
        assert_eq!(format, Format::new(major, (!legacy).then_some(2)).unwrap());
        format
    }
    fn offer(&mut self) -> Candidate {
        // P2P capability plus a Device Info attribute with PBC support.
        edit(&self.s, |s| {
            let ad = &mut s.networks[0];
            ad.ssid = b"DIRECT-".to_vec();
            ad.channel = 0x1006;
            ad.extra = vec![221, 37, 0x50, 0x6f, 0x9a, 9, 2, 2, 0, 4, 0, 13, 25, 0];
            ad.extra.extend_from_slice(&PEER.0);
            ad.extra.extend([
                0, 0x80, 0, 1, 0, 0x50, 0xf2, 4, 0, 2, 0, 0x10, 0x11, 0, 4, b'p', b'e', b'e', b'r',
            ]);
        });
        let channels = [channel(2437)];
        let mut scan = search(Phase::Scan, &channels);
        scan.passive = true;
        self.run(Request::Search(scan));
        let bytes = group::event(&self.s, &mut self.radio);
        let e = Event::parse(&bytes).unwrap();
        let ScanEvent::Partial(seen) = e.scan().unwrap() else {
            panic!()
        };
        assert_eq!((e.bss, seen.sync), (1, scan.sync));
        assert_eq!(seen.len(), 1);
        assert!(Candidate::approved(e, SECOND).is_err());
        let peer = Candidate::approved(e, PEER).unwrap();
        let bytes = group::event(&self.s, &mut self.radio);
        assert_eq!(
            Event::parse(&bytes).unwrap().scan().unwrap(),
            ScanEvent::Done {
                sync: Some(scan.sync),
                status: 0
            }
        );
        edit(&self.s, |s| {
            let ad = &mut s.networks[0];
            ad.ssid = profile(false).ssid.to_vec();
            ad.channel = 0xd024;
            ad.extra.clear();
        });
        peer
    }
    fn pages<const N: usize>(&mut self) -> [D; N] {
        core::array::from_fn(|i| {
            let d = self.s.alloc(512, 128);
            d.sync_for_device(0, 512);
            self.radio
                .post(&self.s, Buffer::Event, segment(&d), i as u64)
                .unwrap();
            d
        })
    }
    fn negotiate(&mut self, op: Negotiation<'_>) -> brcmfmac::Result<()> {
        self.direct
            .port(&mut self.radio, &mut self.control, |_| None)
            .negotiate(&self.s, op, &mut [0; V1_BYTES])
    }
    fn finish_action(&mut self, pages: &[D]) -> brcmfmac::Result<()> {
        let mut p = self.direct.port(
            &mut self.radio,
            &mut self.control,
            group::notify(pages, Signal::parse),
        );
        self.s.run(p.finish(&self.s))
    }
    fn cancel(&mut self) {
        self.direct
            .port(&mut self.radio, &mut self.control, |_| None)
            .cancel_negotiation()
            .unwrap();
    }
}

#[test]
fn negotiated_client_uses_bss_and_flow_rings() {
    for (major, legacy) in [(13, true), (14, true), (16, false)] {
        world!(f);
        f.control = Control::new(f.s.alloc(2048, 128), f.s.alloc(2048, 128));
        let format = f.abi(major, legacy);
        f.start();
        let peer = f.offer();
        assert_eq!(peer.channel(), channel(2437));
        edit(&f.s, |s| s.direct.as_mut().unwrap().actions.hold = true);
        let op = Negotiation::Request {
            local: profile(true),
            peer,
            format,
            tie: true,
        };
        assert_eq!(f.negotiate(op), Err(Invalid::Busy.into()));
        let events = f.pages::<3>();
        f.negotiate(op).unwrap();
        assert!(f.negotiate(op).is_err());
        let response = Go::response(profile(false), DEVICE.0, sent(&f.s)).unwrap();
        inject(&f.s, &response);
        f.finish_action(&events).unwrap();
        let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
        let reply = p.incoming().unwrap().unwrap();
        assert_eq!(reply.message().kind(), Step::Response);
        assert!(p.agreement(None).is_err());
        assert!(p.begin(&f.s, add(Role::Client), &mut []).is_err());
        edit(&f.s, |s| {
            s.early_interface = true;
            let actions = &mut s.direct.as_mut().unwrap().actions;
            assert_eq!(actions.aborts, 1);
            assert!(!actions.active());
            actions.hold = false;
            actions.reverse = true;
        });
        let confirmation = f.pages::<2>();
        f.negotiate(Negotiation::Confirmation(reply)).unwrap();
        f.finish_action(&confirmation).unwrap();
        let agreement = f
            .direct
            .port(&mut f.radio, &mut f.control, |_| None)
            .agreement(None)
            .unwrap();
        assert_eq!(agreement.role(), Role::Client);
        let group = agreement.group();
        assert_eq!(group.ssid(), b"DIRECT-test");
        assert_eq!(group.owner(), PEER.0);
        assert_eq!(group.channel(), channel(5180).primary());
        assert_eq!(response.accepted(sent(&f.s)).unwrap().ssid(), group.ssid());
        edit(&f.s, |s| {
            let a = &s.direct.as_ref().unwrap().actions;
            assert_eq!(a.sent.len(), 2);
            assert_eq!(a.sent[0].channel, if major < 14 { 6 } else { 0x1006 });
            assert_eq!((a.sent[0].packet, a.sent[1].packet), (1, 2));
        });
        f.run(agreement.add(0).unwrap());
        let g = f.binding(0).unwrap();
        f.join(g);
        group::traffic(
            &f.s,
            &mut f.radio,
            g.interface,
            g.address,
            MacAddr(group.peer_interface()),
        );
        let mut client = f
            .control
            .session(&mut f.radio, &f.s, g.interface, |_| panic!())
            .with_bss(g.bss.into());
        f.s.run(client.leave(PEER, 3)).unwrap();
        f.link(g, false);
        f.run(Request::Delete(0));
        f.stop();
    }
}

#[test]
fn responder_checks_request_and_peer_confirmation() {
    world!(f);
    let format = f.abi(16, false);
    f.start();
    let request = invite();
    inject(&f.s, &request);
    let b = group::event(&f.s, &mut f.radio);
    let rx = Incoming::parse(Event::parse(&b).unwrap()).unwrap().unwrap();
    let op = |approved| Negotiation::Response {
        format,
        local: profile(true),
        approved,
        request: rx,
    };
    let pages = f.pages::<3>();
    assert!(f.negotiate(op(SECOND)).is_err());
    f.negotiate(op(PEER)).unwrap();
    let tx = sent(&f.s);
    assert_eq!(tx.kind(), Step::Response);
    let confirm = request.confirm(tx).unwrap();
    f.finish_action(&pages).unwrap();
    inject(&f.s, &confirm);
    let Poll::Item(c) = f.radio.poll(&f.s, Ring::Control).unwrap() else {
        panic!()
    };
    let Some(Signal::Incoming(current)) = group::notify(&pages, Signal::parse)(c) else {
        panic!()
    };
    let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
    assert_eq!(p.incoming(), Ok(None));
    let b = incoming(&confirm);
    for at in [5, 24, 30, 43] {
        let mut stale = b.clone();
        stale[at] ^= 1;
        if let Ok(Some(other)) = Incoming::parse(notification(&stale)) {
            assert!(p.agreement(Some(other)).is_err());
        }
    }
    let mut wrong = notification(&b);
    wrong.bss = 2;
    assert!(p.agreement(Incoming::parse(wrong).unwrap()).is_err());
    let a = p.agreement(Some(current)).unwrap();
    assert_eq!(a.role(), Role::Owner);
    assert_eq!(a.group().ssid(), b"DIRECT-ab");
    assert!(p.agreement(Some(current)).is_err());
    f.run(a.add(0).unwrap());
    assert_eq!(f.binding(0).unwrap().role, Role::Owner);
    f.run(Request::Disable(0));
    f.run(Request::Delete(0));
    f.stop();
}

#[test]
fn cancellation_and_lost_ack_leave_no_second_transmission() {
    for drop_status in [false, true] {
        world!(f);
        let format = f.abi(16, false);
        f.start();
        let pages = f.pages::<3>();
        edit(&f.s, |s| {
            let a = &mut s.direct.as_mut().unwrap().actions;
            a.hold = true;
            a.drop_status = drop_status;
        });
        let op = answer(format);
        f.negotiate(op).unwrap();
        let mut p = f.direct.port(
            &mut f.radio,
            &mut f.control,
            group::notify(&pages, Signal::parse),
        );
        assert_eq!(f.s.run_within(us(4), p.finish(&f.s)), None);
        assert_eq!(f.direct.state(), State::Changing);
        assert!(f.release().is_err());
        assert!(matches!(
            f.finish_action(&pages),
            Err(Error::Timeout {
                waiting_for: Wait::Interface,
                ..
            })
        ));
        assert!(f.negotiate(op).is_err());
        assert_eq!(
            f.s.run(f.radio.allow_sleep(&f.s)),
            Err(Invalid::Busy.into())
        );
        f.cancel();
        let mut p = f.direct.port(
            &mut f.radio,
            &mut f.control,
            group::notify(&pages, Signal::parse),
        );
        assert_eq!(f.s.run_within(us(4), p.finish(&f.s)), None);
        f.finish_action(&pages).unwrap();
        edit(&f.s, |s| {
            let a = &s.direct.as_ref().unwrap().actions;
            assert_eq!((a.sent.len(), a.aborts), (1, 1));
            assert!(!a.active());
        });
        assert!(
            f.direct
                .port(&mut f.radio, &mut f.control, |_| None)
                .agreement(None)
                .is_err()
        );
        f.stop();
    }
}

#[test]
fn refusal_noack_and_interrupted_release() {
    for kind in 0..3 {
        world!(f);
        let format = f.abi(16, false);
        f.start();
        let pages = f.pages::<3>();
        edit(&f.s, |s| {
            let a = &mut s.direct.as_mut().unwrap().actions;
            a.hold = true;
            a.status = 5;
            s.reject = match kind {
                0 => Some((0, -4)),
                1 => Some((1, -16)),
                _ => None,
            };
        });
        f.negotiate(answer(format)).unwrap();
        let r = f.finish_action(&pages);
        match kind {
            0 => assert_eq!(
                r,
                Err(Fault::Command {
                    code: code::SET_VAR,
                    status: -4
                }
                .into())
            ),
            1 => {
                assert_eq!(
                    r,
                    Err(Fault::Command {
                        code: code::SET_VAR,
                        status: -16
                    }
                    .into())
                );
                assert!(f.release().is_err());
                f.s.with_device(|m, cx| {
                    assert!(m.station.as_mut().unwrap().release_action());
                    m.work(cx);
                });
                assert_eq!(
                    f.finish_action(&pages),
                    Err(Fault::Action { status: 5 }.into())
                );
            }
            _ => assert_eq!(r, Err(Fault::Action { status: 5 }.into())),
        }
        assert_eq!(f.direct.state(), State::Ready);
        assert!(
            f.direct
                .port(&mut f.radio, &mut f.control, |_| None)
                .incoming()
                .is_err()
        );
        f.stop();
    }
}

#[test]
fn never_rebind_pending_dwell_after_reset() {
    world!(f);
    let format = f.abi(16, false);
    f.start();
    let pages = f.pages::<3>();
    edit(&f.s, |s| s.direct.as_mut().unwrap().actions.hold = true);
    f.negotiate(answer(format)).unwrap();
    assert!(f.finish_action(&pages).is_err());
    f.s.run(f.radio.stop(&f.s, &f.pci)).unwrap();
    f.control.reset_stopped(&f.radio).unwrap();
    f.radio.drain_stopped(|_, _| {}).unwrap();
    f.s.run(f.radio.reload(&f.s, &f.pci, &image())).unwrap();
    f.radio.start(&f.s, DEPTHS, Wake::InBand).unwrap();
    assert_eq!(f.finish_action(&pages), Err(Invalid::State.into()));
    f.direct.after_reset(&f.s);
    f.start();
    assert!(
        f.direct
            .port(&mut f.radio, &mut f.control, |_| None)
            .incoming()
            .is_err()
    );
    f.stop();
}
#[test]
fn version_fallback_only_on_unsupported_and_short_output() {
    world!(f);
    let bad = Fault::Response {
        code: code::GET_VAR,
    };
    f.s.with_device(|m, _| m.replies.push_back((0, vec![0; 16])));
    let mut c = f.control.session(&mut f.radio, &f.s, 0, |_| panic!());
    assert_eq!(f.s.run(c.wlc_version()), Err(bad.into()));
    edit(&f.s, |s| s.reject = Some((1, -14)));
    assert_eq!(
        f.s.run(c.p2p_format()),
        Err(Fault::Command {
            code: code::GET_VAR,
            status: -14
        }
        .into())
    );
    assert!(Format::new(16, Some(1)).is_err());
    assert!(Format::new(16, Some(3)).is_err());
    let format = f.abi(13, true);
    f.start();
    let pages = f.pages::<3>();
    let mut p = f.direct.port(&mut f.radio, &mut f.control, |_| None);
    assert_eq!(
        p.negotiate(&f.s, answer(format), &mut [0; V2_BYTES]),
        Err(Invalid::Command.into())
    );
    assert_eq!(
        p.negotiate(&f.s, answer(format), &mut [0; V1_BYTES]),
        Err(Invalid::Dma.into())
    );
    assert_eq!(f.direct.state(), State::Ready);
    assert!(edit(&f.s, |s| s
        .direct
        .as_ref()
        .unwrap()
        .actions
        .sent
        .is_empty()));
    f.stop();
    drop(pages);
}

#[test]
fn observation_expires_on_new_scan_and_publication() {
    world!(f);
    let format = f.abi(16, false);
    f.start();
    let peer = f.offer();
    let op = Negotiation::Request {
        format,
        peer,
        local: profile(true),
        tie: false,
    };
    let mut cancelled = search(Phase::Scan, &[]);
    cancelled.action = Action::Abort;
    f.run(Request::Search(cancelled));
    let status = group::event(&f.s, &mut f.radio);
    assert!(matches!(
        Event::parse(&status).unwrap().scan().unwrap(),
        ScanEvent::Done { status: 4, .. }
    ));
    assert_eq!(f.negotiate(op), Err(Invalid::State.into()));
    let offer = f.offer();
    let op = Negotiation::Request {
        format,
        peer: offer,
        local: profile(true),
        tie: false,
    };
    let pages = f.pages::<3>();
    f.negotiate(op).unwrap();
    f.finish_action(&pages).unwrap();
    f.cancel();
    assert_eq!(f.negotiate(op), Err(Invalid::State.into()));
    f.stop();
}

#[test]
fn unrelated_status_and_release_do_not_commit_transmission() {
    for stale_tx in [false, true] {
        world!(f);
        let format = f.abi(16, false);
        f.start();
        let pages = f.pages::<3>();
        f.negotiate(answer(format)).unwrap();
        let parse = |mut e: Event<'_>| {
            if (e.kind == Kind::ACTION_COMPLETE) == stale_tx {
                assert!(Signal::parse(e)?.is_some());
                e.bss = 8;
            }
            Signal::parse(e)
        };
        let mut p = f
            .direct
            .port(&mut f.radio, &mut f.control, group::notify(&pages, parse));
        assert!(matches!(
            f.s.run(p.finish(&f.s)),
            Err(Error::Timeout {
                waiting_for: Wait::Interface,
                ..
            })
        ));
        assert!(f.release().is_err());
        // The real status was lost. Keep control ownership until
        // hardware isolation if there is no unambiguous dwell release.
        f.s.run(f.radio.stop(&f.s, &f.pci)).unwrap();
        f.control.reset_stopped(&f.radio).unwrap();
        f.radio.drain_stopped(|_, _| {}).unwrap();
        f.direct.after_reset(&f.s);
    }
}

#[test]
fn removal_during_submission_and_abort() {
    let n = control::sweep(station, &async |s, radio, control| {
        let mut setup = control.session(radio, s, 0, |_| panic!());
        let format = setup.p2p_format().await?;
        setup.events(Mask::p2p(), true).await?;
        setup.p2p_concurrency(true).await?;
        setup.up(true).await?;
        let mut table = [Group::EMPTY; 1];
        let mut direct = Controller::new(DEVICE, &mut table, WAIT)?;
        direct.port(radio, control, |_| None).start(s).await?;
        let events: [_; 3] = core::array::from_fn(|_| s.alloc(512, 128));
        for (i, dma) in events.iter().enumerate() {
            dma.sync_for_device(0, 512);
            radio.post(s, Buffer::Event, segment(dma), i as u64)?;
        }
        edit(s, |s| s.direct.as_mut().unwrap().actions.hold = true);
        let mut p = direct.port(radio, control, group::notify(&events, Signal::parse));
        p.negotiate(s, answer(format), &mut [0; V2_BYTES])?;
        p.cancel_negotiation()?;
        p.finish(s).await?;
        // Reuse only the two consumed event slots. The third page
        // is still posted, ready for a new peer response.
        for (i, dma) in events[..2].iter().enumerate() {
            dma.sync_for_device(0, 512);
            radio.post(s, Buffer::Event, segment(dma), i as u64)?;
        }
        let offer = Go::request(
            Profile {
                intent: 1,
                ..profile(false)
            },
            DEVICE.0,
            36,
            true,
        )
        .unwrap();
        let request = Incoming::parse(notification(&incoming(&offer)))?.unwrap();
        let reply = Go::response(profile(true), PEER.0, request.message()).unwrap();
        let confirmation = offer
            .confirm(Message::parse(&incoming(&reply)[36..]).unwrap().unwrap())
            .unwrap();
        let mut p = direct.port(radio, control, group::notify(&events, Signal::parse));
        p.negotiate(
            s,
            Negotiation::Response {
                format,
                local: profile(true),
                approved: PEER,
                request,
            },
            &mut [0; V2_BYTES],
        )?;
        inject(s, &confirmation);
        p.finish(s).await?;
        let matched = p.agreement(p.incoming()?)?;
        for op in [matched.add(0)?, Request::Disable(0), Request::Delete(0)] {
            events[0].sync_for_device(0, 512);
            radio.post(s, Buffer::Event, segment(&events[0]), 0)?;
            let mut p = direct.port(radio, control, group::notify(&events, Signal::parse));
            p.begin(s, op, &mut [])?;
            p.finish(s).await?;
        }
        direct.port(radio, control, |_| None).stop(s).await?;
        edit(s, |s| {
            let a = &s.direct.as_ref().unwrap().actions;
            assert_eq!((a.sent.len(), a.aborts), (2, 2));
        });
        Ok(())
    });
    println!("P2P negotiation {n} accesses");
    assert!(n > 100);
}

proptest! {
    #[test]
    fn action_envelope(
        major in 12u16..20,
        variable in any::<bool>(),
        token in 1u8..=255,
        packet in 1u32..=u32::MAX,
        tie in any::<bool>(),
        intent in 0u8..=15,
        name in "[a-zA-Z0-9]{1,32}"
    ) {
        let format=Format::new(major,variable.then_some(2)).unwrap();
        let action=Go::request(Profile{intent,name:&name,..profile(true)},PEER.0,token,tie).unwrap();
        let ch=channel(2437);
        let mut data=[0xfe;V1_BYTES+1];
        let n=format.encode(&action,ch,packet,&mut data).unwrap();
        prop_assert_eq!(data[n],0xfe);
        let off=if variable{4}else{0};
        prop_assert_eq!(data.u32_at(off),if major>=14{0x1006}else{6});
        prop_assert_eq!(data.u32_at(off+4),400);
        prop_assert_eq!(&data[off+8..off+14],&PEER.0);
        prop_assert_eq!(data.u16_at(off+14),0);
        let body=if variable{
            prop_assert_eq!((data.u16_at(0),data.u16_at(2)),(2,n as u16));
            prop_assert_eq!((data.u16_at(20),data.u16_at(22)),(0,n as u16-20));
            prop_assert_eq!(data.u16_at(24),32);
            prop_assert_eq!(data.array_at(26),PEER.0);
            prop_assert_eq!(data.u32_at(32),packet);
            prop_assert_eq!(&data[36..50],&[0;14]);
            prop_assert_eq!(usize::from(data.u16_at(50)),n-52);
            &data[52..n]
        }else{
            prop_assert_eq!(n,1828);
            prop_assert_eq!(data.array_at(16),PEER.0);
            prop_assert_eq!(data.u32_at(24),packet);
            let end=28+usize::from(data.u16_at(22));
            prop_assert!(data[end..n].iter().all(|b|*b==0));
            &data[28..end]
        };
        let msg=Message::parse(body).unwrap().unwrap();
        prop_assert_eq!(msg.device(),Some(DEVICE.0));
        prop_assert_eq!(msg.token(),token);
        let mut short=[0xc8;V1_BYTES];
        prop_assert!(format.encode(&action,ch,packet,&mut short[..n-1]).is_err());
        prop_assert!(short.iter().all(|b|*b==0xc8));
    }
    #[test]
    fn reception_requires_valid_origin(
        version in 1u16..=3, idx in 0u8..4, bss in 0u8..4, peer in any::<[u8;6]>(),
    ) {
        let tx=invite();
        let mut data=protocol::receive(version);
        data.truncate(data.len()-7);
        if version==3 {data[30..36].copy_from_slice(&DEVICE.0);}
        let mut body=[0;192];
        let n=tx.encode(&mut body).unwrap();
        data.extend_from_slice(&body[..n]);
        let mut e=notification(&data);
        e.bss=bss;
        e.interface=idx;
        e.peer=MacAddr(peer);
        let parsed=Incoming::parse(e);
        prop_assert_eq!(matches!(parsed,Ok(Some(_))),idx==0 && bss!=0 && e.peer==PEER);
        e.peer=PEER;
        if let Some(rx)=Incoming::parse(e).unwrap(){
            prop_assert_eq!(rx.matches(1,DEVICE,PEER),bss==1);
        }
    }
}
