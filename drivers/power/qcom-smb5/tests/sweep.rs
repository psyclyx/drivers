//! Qualify the USB input against a supply with programmable droop.
use adc::{Voltage, Window};
use charger::Pack;
use hw::{Diag, Kind, Sleep, time::ms};
use qcom_smb5::{
    Controller, Error, Fault, Invalid, State,
    regs::{
        AICL_OPTIONS, APSD_STATUS, CHG_ENABLE, CMD_IL, OTG, RT_STS, TYPE_C_MISC, TYPE_C_SNK,
        USB_LIMIT, USB_OPTIONS_1,
    },
    sweep::{Qualified, Request, Timing},
};
use qcom_smb5_model::{BANK, CONFIG, Page, Source};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
type Hal = Sim<FlatRegs>;

fn usb(bus: &mut TargetBus) -> &mut Page {
    bus.target(BANK.usb).unwrap()
}
fn reg(bus: &mut TargetBus, at: u8) -> u8 {
    usb(bus).regs[at as usize]
}

#[derive(Clone, Copy)]
enum Event {
    Weak(u32),
    Water,
    Detach,
    Suspend,
    Timeout,
    Removed,
    Stale,
    Reject,
    High,
}
struct Meter {
    count: usize,
    at: usize,
    event: Event,
    loads: Vec<u16>,
}
impl Voltage<TargetBus> for Meter {
    type Channel = ();
    type Error = Kind;
    fn microvolts<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut TargetBus,
        _h: &H,
        (): (),
    ) -> impl Future<Output = Result<u32, Kind>> {
        core::future::ready(self.read(b))
    }
}
impl Meter {
    fn read(&mut self, b: &mut TargetBus) -> Result<u32, Kind> {
        self.count += 1;
        if self.count > 1 {
            assert_eq!(reg(b, AICL_OPTIONS) & 4, 0);
            self.loads.push(u16::from(reg(b, USB_LIMIT)) * 50);
        }
        if self.at == self.count {
            match self.event {
                Event::Weak(uv) => return Ok(uv),
                Event::Water => {
                    b.target::<Page>(BANK.typec).unwrap().regs[TYPE_C_MISC as usize] |= 128;
                }
                Event::Detach => usb(b).regs[RT_STS as usize] = 0,
                Event::Suspend => usb(b).regs[CMD_IL as usize] = 1,
                Event::Timeout => return Err(Kind::Timeout),
                Event::Removed => return Err(Kind::Gone),
                Event::Stale => usb(b).regs[USB_LIMIT as usize] = 255,
                Event::Reject => usb(b).stuck = Some(AICL_OPTIONS),
                Event::High => return Ok(9_000_000),
            }
        }
        Ok(5_000_000)
    }
}
fn setup(at: usize, event: Event) -> (Hal, TargetBus, Controller, Request, Meter) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = qcom_smb5_model::bus();
    usb(&mut b).adapter(Source::Dcp);
    usb(&mut b).regs[AICL_OPTIONS as usize] = 0xac;
    let cc = b.target::<Page>(BANK.typec).unwrap();
    cc.regs[TYPE_C_MISC as usize] = 9;
    cc.regs[TYPE_C_SNK as usize] = 2;
    let mut config = CONFIG;
    config.cap.usb_ma = 3000;
    let mut c = Controller::new(config);
    h.run(c.start(&mut b, &h)).unwrap();
    let request = Request {
        pack: Pack::new(4_100_000, 500_000, 25_000, 7000).unwrap(),
        target_ma: 3000,
        ceiling_ma: 3000,
        vbus: Window::new(4_000_000, 5_500_000).unwrap(),
        timing: Timing::LINUX,
    };
    b.log.clear();
    (
        h,
        b,
        c,
        request,
        Meter {
            count: 0,
            at,
            event,
            loads: Vec::new(),
        },
    )
}
#[test]
fn dedicated_input_droop() {
    let steps = [500, 900, 1200, 1350, 1500, 1750, 2000, 3000];
    for (i, back) in [500, 500, 900, 900, 900, 1200, 1500, 2000]
        .into_iter()
        .enumerate()
    {
        let (h, mut b, mut c, request, mut adc) = setup(i + 2, Event::Weak(4_499_999));
        let chosen = h.run(c.qualify(&mut b, &h, &mut adc, (), request)).unwrap();
        assert_eq!(
            chosen,
            Qualified {
                current_ma: back,
                droop: Some((steps[i], 4_499_999))
            }
        );
        assert_eq!(adc.loads[..=i], steps[..=i]);
        assert_eq!(adc.loads[i + 1..], [back]);
        assert_eq!(reg(&mut b, AICL_OPTIONS), 0xac);
        assert_eq!(c.state(), State::Running);
    }
}
#[test]
fn settling_time_and_cell_threshold() {
    for (cell, expected) in [(4_100_999, 3000), (4_101_000, 500)] {
        let (h, mut b, mut c, mut request, mut adc) = setup(3, Event::Weak(4_500_000));
        request.pack.voltage_uv = cell;
        let start = h.now();
        let got = h.run(c.qualify(&mut b, &h, &mut adc, (), request)).unwrap();
        assert_eq!(got.current_ma, expected);
        let period = if expected == 500 { 230 } else { 870 };
        assert_eq!(h.now().since(start), ms(period));
    }
}
#[test]
fn authorized_peaks_and_steady_limits() {
    for (target, ceiling, peak, final_ma) in [
        (300, 300, 300, 300),
        (490, 500, 300, 300),
        (700, 900, 500, 500),
        (900, 1000, 900, 900),
        (1200, 1200, 1200, 1200),
        (1200, 1350, 1350, 1200),
        (1200, 1500, 1500, 1200),
        (1499, 2500, 1500, 1200),
        (1500, 2000, 1500, 1500),
        (1750, 3000, 1500, 1500),
        (2500, 3000, 2000, 2000),
        (3000, 3000, 3000, 3000),
    ] {
        let (h, mut b, mut c, mut request, mut adc) = setup(0, Event::Detach);
        request.target_ma = target;
        request.ceiling_ma = ceiling;
        usb(&mut b).regs[USB_LIMIT as usize] = 60;
        let choice = h.run(c.qualify(&mut b, &h, &mut adc, (), request)).unwrap();
        assert_eq!(choice.current_ma, final_ma);
        assert_eq!(adc.loads.iter().max(), Some(&peak));
        assert_eq!(adc.loads.last(), Some(&final_ma));
        let writes = b.log.iter().filter(|e| e.2).collect::<Vec<_>>();
        assert_eq!(writes[0].1, USB_LIMIT);
        assert!(
            writes
                .iter()
                .filter(|e| e.1 == USB_LIMIT)
                .all(|e| u16::from(e.3[0]) * 50 <= ceiling)
        );
    }
}
#[test]
fn refuse_ineligible_sources_before_writes() {
    for n in 0..10 {
        let (h, mut b, mut c, mut request, mut adc) = setup(0, Event::Detach);
        match n {
            0 => request.target_ma = 299,
            1 => request.ceiling_ma = 3001,
            2 => request.ceiling_ma = 2999,
            3 => usb(&mut b).regs[APSD_STATUS as usize + 1] = 4,
            4 => usb(&mut b).regs[APSD_STATUS as usize + 1] = 1,
            5 => usb(&mut b).regs[USB_OPTIONS_1 as usize] |= 4,
            6 => b.target::<Page>(BANK.dcdc).unwrap().regs[OTG as usize] = 1,
            7 => usb(&mut b).regs[CMD_IL as usize] = 1,
            8 => request.vbus = Window::around(5_000_000, 1_000_000),
            _ => adc.at = 1,
        }
        assert!(h.run(c.qualify(&mut b, &h, &mut adc, (), request)).is_err());
        assert!(b.log.iter().all(|e| !e.2));
        assert_eq!(c.state(), State::Running);
    }
}
#[test]
fn fault_cleanup_and_retry() {
    for event in [
        Event::Timeout,
        Event::Water,
        Event::Detach,
        Event::Suspend,
        Event::Stale,
        Event::Reject,
        Event::High,
    ] {
        let (h, mut b, mut c, request, mut adc) = setup(4, event);
        b.target::<Page>(BANK.charger).unwrap().regs[CHG_ENABLE as usize] = 1;
        let e = h
            .run(c.qualify(&mut b, &h, &mut adc, (), request))
            .unwrap_err();
        assert!(matches!(e, Error::Device(_)));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(reg(&mut b, CMD_IL) & 1, 1);
        assert_eq!(
            b.target::<Page>(BANK.charger).unwrap().regs[CHG_ENABLE as usize] & 1,
            0
        );
        assert_eq!(
            h.run(c.start(&mut b, &h)),
            Err(Error::Invalid(Invalid::Conflict))
        );
        if matches!(event, Event::Reject) {
            assert_eq!(
                h.run(c.stop(&mut b, &h)),
                Err(Error::Device(Fault::Readback(AICL_OPTIONS)))
            );
            usb(&mut b).stuck = None;
        }
        h.run(c.stop(&mut b, &h)).unwrap();
        assert_eq!(reg(&mut b, AICL_OPTIONS), 0xac);
        h.run(c.start(&mut b, &h)).unwrap();
    }
}
#[test]
fn removal_and_late_droop() {
    let (h, mut b, mut c, request, mut adc) = setup(3, Event::Removed);
    assert_eq!(
        h.run(c.qualify(&mut b, &h, &mut adc, (), request)),
        Err(Error::Gone)
    );
    assert_ne!(c.state(), State::Running);
    assert_eq!(reg(&mut b, USB_LIMIT), 18);
    let (h, mut b, mut c, request, mut adc) = setup(10, Event::Weak(4_400_000));
    assert_eq!(
        h.run(c.qualify(&mut b, &h, &mut adc, (), request)),
        Err(Error::Device(Fault::Voltage(4_400_000)))
    );
    assert_eq!(reg(&mut b, CMD_IL) & 1, 1);
}
#[test]
fn preserve_disabled_aicl() {
    let (h, mut b, mut c, request, mut adc) = setup(0, Event::Detach);
    usb(&mut b).regs[AICL_OPTIONS as usize] = 0xa8;
    h.run(c.qualify(&mut b, &h, &mut adc, (), request)).unwrap();
    assert_eq!(reg(&mut b, AICL_OPTIONS), 0xa8);
}

proptest::proptest! {
    #[test]
    fn never_cross_authorized_current(
        target in 300..=3000u16, headroom in 0..=2700u16, at in 2..=9usize,
        voltage in 4_400_000..=4_600_000u32) {
        let (h,mut bus,mut ctrl,mut request,mut adc)=setup(at, Event::Weak(voltage));
        request.target_ma=target;
        request.ceiling_ma=(target+headroom).min(3000);
        let result=h.run(ctrl.qualify(&mut bus,&h,&mut adc,(),request));
        for load in &adc.loads {
            proptest::prop_assert!(*load<=request.ceiling_ma);
        }
        match result {
            Ok(choice)=>{
                let steady=[300,500,900,1200,1500,2000,3000];
                proptest::prop_assert!(steady.contains(&choice.current_ma));
                proptest::prop_assert!(choice.current_ma<=target);
                if choice.droop.is_none(){
                    let best=steady.into_iter().rev().find(|&ma|ma<=target).unwrap();
                    proptest::prop_assert_eq!(choice.current_ma,best);
                }
            }
            Err(Error::Device(Fault::Voltage(uv)))=>{
                // A late drop can also occur during final confirmation.
                proptest::prop_assert_eq!(at,adc.count);
                proptest::prop_assert_eq!(uv,voltage);
                proptest::prop_assert!(voltage<4_500_000);
                proptest::prop_assert_eq!(reg(&mut bus,CMD_IL)&1,1);
            }
            Err(e)=>proptest::prop_assert!(false,"{e:?}"),
        }
    }
}
