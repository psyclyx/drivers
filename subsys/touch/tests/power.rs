//! A deliberately interruptible platform and a controller with no DMA.
use core::{
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
};
use hw::{Diag, Kind, NopHal, Sleep, error::BusError, exec::step, hal::block_on};
use touch::power::{Error, Mode, Panel, Platform, Session, State};

async fn yield_once() {
    let mut pending = true;
    poll_fn(|_| {
        if core::mem::take(&mut pending) {
            Poll::Pending
        } else {
            Poll::Ready(())
        }
    })
    .await;
}
fn run<T>(f: impl Future<Output = T> + Send) -> T {
    block_on(f, || {})
}
#[derive(Default)]
struct Board {
    selected: Option<Mode>,
    enabled: bool,
    powered: bool,
    reset: usize,
    fault: Option<Kind>,
}
impl Platform for Board {
    type Error = Kind;
    async fn quiesce<H: Sleep + Diag + ?Sized>(&mut self, _: &H) -> Result<(), Kind> {
        self.enabled = false;
        yield_once().await;
        Ok(())
    }
    async fn supplies<H: Sleep + Diag + ?Sized>(&mut self, _: &H, on: bool) -> Result<(), Kind> {
        assert!(!self.enabled);
        if !on {
            assert_eq!(self.selected, Some(Mode::Released));
        }
        self.powered = on;
        yield_once().await;
        Ok(())
    }
    async fn reset<H: Sleep + Diag + ?Sized>(&mut self, _: &H) -> Result<(), Kind> {
        assert!(self.powered && !self.enabled);
        assert_eq!(self.selected, Some(Mode::Active));
        self.reset += 1;
        yield_once().await;
        Ok(())
    }
    fn select(&mut self, mode: Mode) -> Result<(), Kind> {
        assert!(!self.enabled);
        self.selected = Some(mode);
        Ok(())
    }
    fn asserted(&self) -> Result<bool, Kind> {
        if let Some(k) = self.fault {
            return Err(k);
        }
        Ok(true)
    }
    fn enable(&mut self) -> Result<bool, Kind> {
        assert!(self.powered && !self.enabled);
        assert_eq!(self.selected, Some(Mode::Active));
        self.enabled = true;
        self.asserted()
    }
}
struct Device;
impl Panel<Vec<u8>> for Device {
    type Error = Kind;
    async fn start<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Vec<u8>,
        h: &H,
        p: &mut P,
    ) -> Result<(), Error<Kind, P::Error>> {
        p.reset(h).await.map_err(Error::Platform)?;
        b.push(1);
        yield_once().await;
        Ok(())
    }
    async fn suspend<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Vec<u8>,
        _: &H,
        _: &mut P,
    ) -> Result<(), Error<Kind, P::Error>> {
        b.push(2);
        yield_once().await;
        Ok(())
    }
    async fn resume<P: Platform + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Vec<u8>,
        _: &H,
        _: &mut P,
    ) -> Result<(), Error<Kind, P::Error>> {
        b.push(3);
        yield_once().await;
        Ok(())
    }
}

#[test]
fn ownership() {
    let (mut p, mut s, mut b) = (Board::default(), Session::new(), vec![]);
    assert_eq!(
        run(s.suspend(&mut Device, &mut b, &NopHal, &mut p)),
        Err(Error::State)
    );
    run(s.prepare(&NopHal, &mut p)).unwrap();
    assert_eq!(s.state(), State::Ready);
    assert_eq!(run(s.prepare(&NopHal, &mut p)), Err(Error::State));
    assert!(run(s.start(&mut Device, &mut b, &NopHal, &mut p)).unwrap());
    assert!(p.enabled && s.state() == State::Running);
    assert_eq!(
        run(s.start(&mut Device, &mut b, &NopHal, &mut p)),
        Err(Error::State)
    );
    assert_eq!(
        run(s.resume(&mut Device, &mut b, &NopHal, &mut p)),
        Err(Error::State)
    );
    run(s.suspend(&mut Device, &mut b, &NopHal, &mut p)).unwrap();
    assert!(p.powered && !p.enabled && s.state() == State::Asleep);
    assert_eq!(p.selected, Some(Mode::Sleep));
    assert!(run(s.resume(&mut Device, &mut b, &NopHal, &mut p)).unwrap());
    run(s.stop(&NopHal, &mut p)).unwrap();
    assert_eq!(b, [1, 2, 3]);
    assert_eq!(p.reset, 1);
    assert!(!p.powered && !p.enabled && s.state() == State::Off);
}
#[test]
fn cancellation_at_each_await() {
    for n in 1..=9 {
        let (mut p, mut s, mut b) = (Board::default(), Session::new(), vec![]);
        {
            let mut f = pin!(async {
                s.start(&mut Device, &mut b, &NopHal, &mut p).await.unwrap();
                s.suspend(&mut Device, &mut b, &NopHal, &mut p)
                    .await
                    .unwrap();
                s.resume(&mut Device, &mut b, &NopHal, &mut p)
                    .await
                    .unwrap();
                s.stop(&NopHal, &mut p).await.unwrap();
            });
            for _ in 0..n {
                assert!(step(f.as_mut()).is_pending());
            }
        }
        assert_eq!(s.state(), State::Busy);
        assert_eq!(
            run(s.start(&mut Device, &mut b, &NopHal, &mut p)),
            Err(Error::State)
        );
        run(s.stop(&NopHal, &mut p)).unwrap();
        assert!(!p.powered && !p.enabled && s.state() == State::Off);
    }
}
#[test]
fn activation_failure() {
    let (mut p, mut s, mut b) = (
        Board {
            fault: Some(Kind::Gone),
            ..Board::default()
        },
        Session::new(),
        vec![],
    );
    let error = run(s.start(&mut Device, &mut b, &NopHal, &mut p)).unwrap_err();
    assert_eq!(error, Error::Platform(Kind::Gone));
    assert_eq!(error.bus_kind(), Kind::Gone);
    assert!(s.state() == State::Busy && p.enabled);
    run(s.stop(&NopHal, &mut p)).unwrap();
    assert!(!p.powered && !p.enabled && s.state() == State::Off);
}

#[test]
fn retained_irq_reload_and_resume() {
    let (mut p, mut s, mut b) = (Board::default(), Session::new(), vec![]);
    assert_eq!(
        run(s.reload(&mut Device, &mut b, &NopHal, &mut p)),
        Err(Error::State)
    );
    run(s.start(&mut Device, &mut b, &NopHal, &mut p)).unwrap();
    assert!(run(s.reload(&mut Device, &mut b, &NopHal, &mut p)).unwrap());
    assert_eq!(s.state(), State::Running);
    assert!(run(s.suspend_wake(&mut Device, &mut b, &NopHal, &mut p)).unwrap());
    assert_eq!(s.state(), State::Wake);
    assert!(p.powered && p.enabled);
    assert_eq!(p.selected, Some(Mode::Active));
    assert!(run(s.reload(&mut Device, &mut b, &NopHal, &mut p)).unwrap());
    assert_eq!(s.state(), State::Wake);
    assert_eq!(p.reset, 3);
    assert!(p.enabled);
    run(s.resume(&mut Device, &mut b, &NopHal, &mut p)).unwrap();
    assert_eq!(b, [1, 1, 2, 1, 2, 3]);
    assert_eq!(s.state(), State::Running);
    run(s.stop(&NopHal, &mut p)).unwrap();
    assert!(!p.enabled && !p.powered);
}

#[test]
fn cancelled_gesture_reload_keeps_irq_quiesced() {
    for n in 1..=4 {
        let (mut p, mut s, mut b) = (Board::default(), Session::new(), vec![]);
        run(s.start(&mut Device, &mut b, &NopHal, &mut p)).unwrap();
        run(s.suspend_wake(&mut Device, &mut b, &NopHal, &mut p)).unwrap();
        {
            let mut panel = Device;
            let mut f = pin!(s.reload(&mut panel, &mut b, &NopHal, &mut p));
            for _ in 0..n {
                assert!(step(f.as_mut()).is_pending());
            }
        }
        assert!(p.powered && !p.enabled);
        assert_eq!(s.state(), State::Busy);
        run(s.stop(&NopHal, &mut p)).unwrap();
        assert_eq!(s.state(), State::Off);
    }
}
