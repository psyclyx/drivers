//! One GLINK receive intent delays each successive packet until its
//! predecessor is released, even across QRTR server reincarnation.
use hw::Kind;
use qcom_qrtr_model::fixture::{Phase, Restart, kind, restart, sweep};
use qrtr::Service;
fn exercise(mode: Restart) {
    let n = sweep(&async |s, plan| {
        restart(
            s,
            plan,
            Service {
                id: 17,
                instance: 3,
            },
            mode,
            |fresh| {
                move |req| {
                    assert_eq!(req, &[0x50]);
                    let value = u8::from(fresh);
                    vec![
                        vec![value; 260],
                        vec![value + 2; 550],
                        vec![value + 4; 1024],
                    ]
                }
            },
            async |phase, p| {
                let mut scratch = [0; 1024];
                if phase == Phase::Removed {
                    assert_eq!(p.try_recv(&mut scratch), Err(qcom_qrtr::Error::Gone));
                    return Ok(());
                }
                let fresh = phase == Phase::After;
                let mut sent = false;
                let mut index = 0;
                for _ in 0..64 {
                    if !sent {
                        sent = p.try_send(&[0x50]).map_err(kind)?;
                    }
                    if let Some(len) = p.try_recv(&mut scratch).map_err(kind)? {
                        assert_eq!(len, [260, 550, 1024][index]);
                        let value = u8::from(fresh) + 2 * index as u8;
                        assert!(scratch[..len].iter().all(|b| *b == value));
                        index += 1;
                        if index == 3 {
                            return Ok(());
                        }
                    }
                }
                Err(Kind::Timeout)
            },
        )
        .await
    });
    println!("{mode:?} {n} MMIO accesses");
    assert!(n > 60);
}
#[test]
fn reconnect_after_server_withdrawal() {
    exercise(Restart::Service);
}
#[test]
fn reconnect_after_router_departure() {
    exercise(Restart::Peer);
}

#[test]
fn receive_credit_return_precedes_long_batches() {
    use qcom_qrtr_model::fixture::batch;
    let count = sweep(&async |s, plan| {
        batch(
            s,
            plan,
            Service { id: 3, instance: 5 },
            |bytes| vec![bytes.to_vec(), vec![bytes[0] + 1]],
            async |port| {
                for n in 0..13 {
                    let mut scratch = [0; 2];
                    let mut sent = false;
                    let mut responses = 0;
                    for _ in 0..12 {
                        if !sent {
                            sent = port.try_send(&[n]).map_err(kind)?;
                        }
                        if let Some(len) = port.try_recv(&mut scratch).map_err(kind)? {
                            assert!(sent);
                            assert_eq!(len, 1);
                            assert_eq!(scratch[0], n + responses);
                            responses += 1;
                            if responses == 2 {
                                break;
                            }
                        }
                    }
                    assert_eq!(responses, 2);
                }
                Ok(())
            },
        )
        .await
    });
    println!("resumed {count} MMIO accesses");
    assert!(count > 100);
}

#[test]
fn transport_reboot_replaces_pending_reply_and_reuses_addresses() {
    let n = sweep(&async |s, plan| {
        qcom_qrtr_model::fixture::reboot(
            s,
            plan,
            Service {
                id: 17,
                instance: 3,
            },
            |fresh| {
                move |req| {
                    assert_eq!(req, &[0x50]);
                    vec![vec![u8::from(fresh); 300]]
                }
            },
            async |fresh, port| {
                let mut sent = false;
                let mut bytes = [0; 300];
                for _ in 0..64 {
                    if !sent {
                        sent = port.try_send(&[0x50]).map_err(kind)?;
                    }
                    if sent && !fresh {
                        return Ok(());
                    }
                    if let Some(n) = port.try_recv(&mut bytes).map_err(kind)? {
                        assert_eq!(n, bytes.len());
                        assert_eq!(bytes, [1; 300]);
                        return Ok(());
                    }
                }
                Err(Kind::Timeout)
            },
        )
        .await
    });
    println!("transport reboot {n} MMIO accesses");
    assert!(n > 60);
}

#[test]
fn server_reregisters_after_unread_datagram_and_transport_reboot() {
    use qcom_qrtr_model::fixture::{PEER, latest, post, server_restart};
    let count = sweep(&async |s, plan| {
        server_restart(
            s,
            plan,
            Service {
                id: 17,
                instance: 7,
            },
            async |fresh, p| {
                let value = u8::from(fresh);
                post(s, &[value; 18]);
                if !fresh {
                    return Ok(());
                }
                let mut scratch = [0; 32];
                for _ in 0..16 {
                    if let Some((peer, len)) = p.try_recv_from(&mut scratch).map_err(kind)? {
                        assert_eq!(peer, PEER);
                        assert_eq!(&scratch[..len], &[1; 18]);
                        for _ in 0..16 {
                            if p.try_send_to(PEER, &scratch[..len]).map_err(kind)? {
                                if !plan.is_gone() {
                                    assert_eq!(latest(s), [1; 18]);
                                }
                                return Ok(());
                            }
                        }
                        break;
                    }
                }
                Err(Kind::Timeout)
            },
        )
        .await
    });
    println!("server reboot {count} MMIO accesses");
    assert!(count > 60);
}
