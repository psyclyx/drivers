//! Sequence timings. linux: modem_ctrl_s5100.c, modem_prj.h and
//! modem_utils.c mif_gpio_set_value.
use crate::Wait;
use core::time::Duration;
use hw::{
    Bound,
    time::{ms, us},
};

macro_rules! timing{
    ($($(#[$doc:meta])* $variant:ident=>$field:ident=$value:expr;)*)=>{
        /// Sideband deadlines and minimum times between changed levels.
        #[derive(Debug,Clone,Copy,PartialEq,Eq)]
        pub struct Timeouts{
            /// CP2AP_WAKEUP during boot or recovery.
            pub wake:Bound,
            /// CP2AP_CP_WRST_N after a warm-reset request.
            pub warm:Bound,
            /// Grace period before final shutdown.
            pub active:Bound,
            $($(#[$doc])* pub $field:Duration,)*
        }
        #[derive(Clone,Copy)]
        pub(super) enum Delay{None,$($variant,)*}
        impl Timeouts{
            /// Linux timings. Linux may busy wait. The controller
            /// yields to the host until each absolute deadline.
            pub const LINUX:Self=Self{
                wake:Bound::new(ms(4000),ms(20)),
                warm:Bound::new(ms(20),ms(1)),
                active:Bound::new(ms(3000),ms(20)),
                $($field:$value,)*
            };
            pub(super) const fn delay(&self,d:Delay)->Duration{
                match d{Delay::None=>Duration::ZERO,$(Delay::$variant=>self.$field,)*}
            }
        }
    };
}

timing! {
    /// Wait for users of a resetting CP.
    Reset=>reset=ms(200);
    /// Wake pulse before removing power.
    Kick=>kick=ms(10);
    /// Supply to PMIC reset.
    Hold=>hold=ms(30);
    /// Off-state discharge or reset assertion before clock shutdown.
    Off=>off=ms(50);
    /// PMIC release, supply and reset edges.
    Rise=>rise=ms(10);
    /// Gap before power enable on the two-line variant.
    Gap=>gap=us(50);
    /// Edge time on the two-line variant.
    Simple=>simple=ms(50);
    /// Short hold if warm acknowledgement was already asserted.
    Asserted=>asserted=ms(1);
    /// PMIC warm-reset edges.
    Pmic=>pmic=ms(5);
    /// Warm reset to PMIC command.
    Warm=>warm_release=ms(45);
    /// Either edge of a partial reset.
    Partial=>partial=ms(50);
    /// Wait before registering the link.
    Register=>register=ms(200);
    /// Drain transmitters before runtime sleep.
    Drain=>drain=ms(30);
    /// Wake GPIO transitions during link changes.
    Link=>link=ms(5);
    /// Additional hold if wake was already asserted at boot.
    Settle=>settle=ms(20);
    /// Hold the dump request before pulsing AP_ACTIVE.
    Announce=>announce=ms(10);
    /// AP_ACTIVE pulse width during dump notification.
    Pulse=>pulse=ms(50);
}
impl Timeouts {
    pub(super) const fn bound(&self, wait: Wait) -> Bound {
        match wait {
            Wait::Wake => self.wake,
            Wait::Warm => self.warm,
            Wait::Active => self.active,
        }
    }
    pub(super) fn valid(&self) -> bool {
        [self.wake, self.warm, self.active]
            .into_iter()
            .all(Bound::is_paced)
    }
}
