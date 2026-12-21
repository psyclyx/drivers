//! Nonoverlapping physical storage over one or two buses.
use core::{pin::pin, task::Poll};
use hw::{Diag, Kind, NopHal, Sleep, exec::step};
use nvmem::{Pair, Port, Reader, Span, Writer};
use proptest::prelude::*;
#[derive(Default)]
struct Mem([u8; 8]);
#[derive(Default)]
struct Context {
    calls: u8,
    gone: bool,
}
impl Context {
    fn request(&mut self) -> core::future::Ready<Result<(), Kind>> {
        self.calls += 1;
        core::future::ready(if self.gone { Err(Kind::Gone) } else { Ok(()) })
    }
}
impl Reader<Context> for Mem {
    type Error = Kind;
    async fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Context,
        _: &H,
        offset: u32,
        out: &mut [u8],
    ) -> Result<(), Kind> {
        c.request().await?;
        let start = offset as usize;
        out.copy_from_slice(&self.0[start..start + out.len()]);
        Ok(())
    }
}
impl Writer<Context> for Mem {
    async fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Context,
        _: &H,
        offset: u32,
        data: &[u8],
    ) -> Result<(), Kind> {
        c.request().await?;
        let start = offset as usize;
        self.0[start..start + data.len()].copy_from_slice(data);
        Ok(())
    }
}
#[test]
fn shared() {
    let mut bus = Context::default();
    let (mut a, mut b) = (Mem::default(), Mem::default());
    let mut pair = Pair::new(
        Port {
            provider: &mut a,
            bus: |c: &mut Context| c,
            span: Span::new(6, 2, 4).unwrap(),
        },
        Port {
            provider: &mut b,
            bus: |c: &mut Context| c,
            span: Span::new(10, 0, 8).unwrap(),
        },
    )
    .unwrap();
    assert_eq!(
        step(pin!(pair.write_at(&mut bus, &NopHal, 9, &[1, 2]))),
        Poll::Ready(Err(Kind::Invalid))
    );
    assert_eq!(
        step(pin!(pair.write_at(&mut bus, &NopHal, 10, &[1, 2]))),
        Poll::Ready(Ok(()))
    );
    assert_eq!(
        step(pin!(pair.write_at(&mut bus, &NopHal, 8, &[3, 4]))),
        Poll::Ready(Ok(()))
    );
    assert_eq!(bus.calls, 2);
    assert_eq!(a.0, [0, 0, 0, 0, 3, 4, 0, 0]);
    assert_eq!(b.0, [1, 2, 0, 0, 0, 0, 0, 0]);
}
#[test]
fn split() {
    let mut c = [
        Context::default(),
        Context {
            gone: true,
            ..Context::default()
        },
    ];
    let (mut a, mut b) = (Mem([1; 8]), Mem([2; 8]));
    let mut pair = Pair::new(
        Port {
            provider: &mut a,
            bus: |c: &mut [Context; 2]| &mut c[0],
            span: Span::new(12, 2, 4).unwrap(),
        },
        Port {
            provider: &mut b,
            bus: |c: &mut [Context; 2]| &mut c[1],
            span: Span::new(2, 0, 8).unwrap(),
        },
    )
    .unwrap();
    let mut out = [0; 3];
    assert_eq!(
        step(pin!(pair.read_at(&mut c, &NopHal, 12, &mut out))),
        Poll::Ready(Ok(()))
    );
    assert_eq!(out, [1; 3]);
    assert_eq!(
        step(pin!(pair.read_at(&mut c, &NopHal, 7, &mut out))),
        Poll::Ready(Err(Kind::Gone))
    );
    assert_eq!(
        step(pin!(pair.read_at(&mut c, &NopHal, 10, &mut out))),
        Poll::Ready(Err(Kind::Invalid))
    );
    assert_eq!([c[0].calls, c[1].calls], [1, 1]);
}
#[test]
fn ends() {
    assert!(Span::new(0, 0, 0).is_none());
    assert!(Span::new(0, 2, u32::MAX).is_none());
    let top = Span::new(u32::MAX - 1, u32::MAX - 1, 2).unwrap();
    assert_eq!(top.map(u32::MAX, 1), Some(u32::MAX));
    assert_eq!(top.map(u32::MAX - 1, usize::MAX), None);
    assert!(top.overlaps(Span::new(u32::MAX, 0, 1).unwrap()));
    assert!(!top.overlaps(Span::new(0, 0, u32::MAX - 1).unwrap()));
}
proptest! {
    #[test]
    fn translated(start in 0u32..200, local in any::<u32>(), len in 1u32..140, address in 0u32..350, request in 0usize..150){
        if let Some(span)=Span::new(start,local,len){
            let expected=if address>=start && address<start+len && address+request as u32<=start+len{
                Some(local+(address-start))
            }else{None};
            prop_assert_eq!(span.map(address,request),expected);
        }
    }
}
