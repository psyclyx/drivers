//! Invalid setup, hardware and lifetime errors.
use crate::Resource;
hw::errors! {
    /// Each asynchronous poll has a distinct bounded wait.
    pub enum Wait{
        /// CR acknowledgement deassertion.
        CrIdle=>"CR port idle",
        /// CR read or write acknowledgement.
        CrAck=>"CR acknowledgement",
        /// ROM-to-SRAM copy or initial PHY boot.
        Sram=>"initial SRAM readiness",
        /// SRAM load completion.
        Patch=>"SRAM patch completion",
        /// USB receiver termination / calibration.
        Rx=>"USB receiver calibration",
        /// Type-C synchronous request.
        Crossbar=>"Type-C crossbar acknowledgement",
        /// DisplayPort mode switch.
        Display=>"DisplayPort crossbar acknowledgement",
        /// TX update request accepted.
        TxRequest=>"DP TX request low",
        /// TX update completed.
        TxAck=>"DP TX acknowledge low",
        /// Entry to high-speed retention.
        Retain=>"HS retention enabled",
        /// Return from retention.
        Restore=>"HS retention disabled",
        /// Restore HS link control.
        Bypass=>"HS bypass disabled",
        /// Completion of HS wake sequence.
        Wake=>"HS wake complete",
        /// Secondary error while cleaning up after an earlier failure.
        Release=>"USB PHY unwind",
    }
    /// Configuration or lifecycle violations.
    pub enum Invalid{
        /// Request conflicts with another owner or a transition.
        State=>"wrong USB PHY state",
        /// Every HSI0 rail requires a nonzero operating level.
        Level=>"zero HSI0 supply level",
        /// Malformed tune setting.
        Tune=>"invalid PHY tuning value",
        /// External SRAM load selected without any supplied words.
        Patch=>"empty PHY patch",
        /// The requested link exceeds the selected pin assignment.
        Lanes=>"invalid DP lane count",
        /// Cannot make progress on a positive timeout.
        Poll=>"invalid poll interval",
    }
    /// Unsupported configurations.
    pub enum Unsupported{
        /// Only one input clock has DP frequency tables.
        Reference=>"DP requires a 19.2 MHz PHY reference",
    }
    /// Hardware and resource failures.
    pub enum Fault{
        /// Atomic resource request was refused.
        Resource{resource:Resource,enable:bool}=>"resource {resource:?} enable={enable}",
        /// A regulator provider rejected this HSI0 level.
        Supply{rail:crate::hsi::Rail,level:u16,kind:hw::Kind}=>"HSI0 {rail:?} level={level} {kind:?}",
        /// Failed to report an HSI0 power edge to the repeater.
        Notify{on:bool,kind:hw::Kind}=>"repeater power={on} {kind:?}",
        /// Crossbar completed with a hardware timeout.
        Crossbar=>"Type-C crossbar timeout event",
        /// A stable configuration field did not latch.
        Readback{offset:usize,wanted:u32,got:u32}=>"at {offset:#x} wanted {wanted:#x}, got {got:#x}",
        /// UTMI is still active at retention entry.
        Active=>"UTMI is active",
        /// Disconnect during retention entry.
        Disconnect=>"HS disconnected",
        /// Wake handoff failed.
        Wake=>"HS wake error",
    }
}
