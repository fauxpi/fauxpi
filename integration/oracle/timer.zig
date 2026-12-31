//! The ARM generic timer, which is the only clock this image has.
//!
//! Bringing a MAC up is full of waits that are measured in microseconds rather than in register
//! reads: a reset has to be held, a buffer flushed, and a PHY given seconds to negotiate. A spin
//! count cannot express any of those, because how long one takes depends on what the compiler did
//! with the loop. `CNTPCT_EL0` is a counter that runs at a frequency the firmware puts in
//! `CNTFRQ_EL0`, is readable at EL1 without being set up first, and is the same mechanism on both
//! boards, so the waits here mean what they say.

/// Ticks per second, as the firmware left it. A Pi 4 is 54 MHz and a Pi 3 19.2 MHz, but nothing
/// here needs to know which: the register says.
fn frequency() u64 {
    return asm volatile ("mrs %[out], cntfrq_el0"
        : [out] "=r" (-> u64),
    );
}

/// The counter itself. `isb` first, because without it the read can be hoisted above whatever
/// was being waited for and the wait measures nothing.
pub fn now() u64 {
    asm volatile ("isb");
    return asm volatile ("mrs %[out], cntpct_el0"
        : [out] "=r" (-> u64),
    );
}

/// A point `us` microseconds from now, for a loop to run until.
pub fn deadline(us: u64) u64 {
    return now() + (frequency() * us) / 1_000_000;
}

pub fn expired(at: u64) bool {
    return now() >= at;
}

/// Waits, doing nothing else. Only for the short holds a reset needs; anything longer should be a
/// deadline with work or a bounded poll inside it, so that a chip which never answers is reported
/// rather than waited on for ever.
pub fn delayUs(us: u64) void {
    const until = deadline(us);
    while (!expired(until)) {}
}
