//! Named scenarios run in sequence, each reporting `PASS`/`FAIL`/`SKIP`.

use core::fmt;

use crate::ctx::Ctx;
use crate::println;

/// A fixed-capacity string, so a failure message can be formatted without
/// an allocator. Truncates on a character boundary.
pub struct ArrayString<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> ArrayString<N> {
    /// Empty.
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }
    /// Contents.
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("<invalid utf-8>")
    }
}

impl<const N: usize> Default for ArrayString<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> fmt::Write for ArrayString<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for ch in s.chars() {
            let n = ch.len_utf8();
            if self.len + n > N {
                return Ok(());
            }
            ch.encode_utf8(&mut self.buf[self.len..]);
            self.len += n;
        }
        Ok(())
    }
}

impl<const N: usize> fmt::Display for ArrayString<N> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Why a scenario did not pass.
pub struct Failure {
    /// `true` for a skip (precondition unmet), `false` for a real failure.
    pub skipped: bool,
    msg: ArrayString<192>,
}

impl Failure {
    /// A failure with a formatted reason.
    pub fn new(skipped: bool, args: fmt::Arguments<'_>) -> Self {
        let mut msg = ArrayString::new();
        let _ = fmt::Write::write_fmt(&mut msg, args);
        Self { skipped, msg }
    }
}

impl fmt::Display for Failure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.msg.fmt(f)
    }
}

/// Outcome of a scenario body.
pub type Result = core::result::Result<(), Failure>;

/// Return a failure from a scenario.
#[macro_export]
macro_rules! fail {
    ($($arg:tt)*) => {
        return Err($crate::runner::Failure::new(false, format_args!($($arg)*)))
    };
}

/// Skip a scenario because a precondition (a device, a feature) is absent.
#[macro_export]
macro_rules! skip {
    ($($arg:tt)*) => {
        return Err($crate::runner::Failure::new(true, format_args!($($arg)*)))
    };
}

/// Fail unless `cond` holds.
#[macro_export]
macro_rules! ensure {
    ($cond:expr, $($arg:tt)*) => {
        if !$cond {
            $crate::fail!($($arg)*);
        }
    };
}

/// A named test.
pub struct Scenario {
    /// Printed in the result line.
    pub name: &'static str,
    /// The body.
    pub run: fn(&mut Ctx) -> Result,
}

/// Counts from a run.
#[derive(Debug, Default, Clone, Copy)]
pub struct Summary {
    /// Scenarios that passed.
    pub passed: usize,
    /// Scenarios that failed.
    pub failed: usize,
    /// Scenarios skipped.
    pub skipped: usize,
}

/// Run every scenario in order, printing one result line each.
pub fn run_all(ctx: &mut Ctx, scenarios: &[Scenario]) -> Summary {
    let mut summary = Summary::default();
    for s in scenarios {
        println!("--- {}", s.name);
        let t0 = crate::clock::now_ns();
        let r = (s.run)(ctx);
        let ms = (crate::clock::now_ns() - t0) / 1_000_000;
        if let Some(g) = ctx.stack
            && g.overflowed()
        {
            // `.bss`, `.data` and `.rodata` sit below the stack: nothing
            // after this can be trusted, so stop here.
            summary.failed += 1;
            println!(
                "FAIL {}: stack overflow ({} KiB stack) ({ms} ms)",
                s.name,
                g.size() / 1024
            );
            return summary;
        }
        match r {
            Ok(()) => {
                summary.passed += 1;
                println!("PASS {} ({ms} ms)", s.name);
            }
            Err(f) if f.skipped => {
                summary.skipped += 1;
                println!("SKIP {}: {f}", s.name);
            }
            Err(f) => {
                summary.failed += 1;
                println!("FAIL {}: {f} ({ms} ms)", s.name);
            }
        }
    }
    if let Some(g) = ctx.stack {
        println!(
            "stack high-water mark {} KiB of {} KiB",
            g.high_water() / 1024,
            g.size() / 1024
        );
    }
    crate::metrics::summary();
    summary
}
