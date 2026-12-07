//! Crash record in reset-surviving RAM plus the boot snapshot. The three
//! ways the adapter can leave the USB bus silently, a synchronous
//! exception (trap -> reset), a panic (panic -> reset) and a hang (IWDG
//! reset), all leave their trace here, and INFO carries it to the client.
//!
//! Home: the board's CRASH region, mid-RAM (`osc-crash.x` resolves
//! `_crash` against it; `-Tosc-crash.x` in the board link). Both ends of
//! RAM belong to the resident IAP loader, which runs on every reset (its
//! data at the bottom, its stack at the top), so a record at either end
//! would not survive the loader.
//!
//! Persistence rule: the record lives until the next exception or panic
//! overwrites it; the host never clears it. `seq` counts both since the record
//! was born (0 = none), so a changed `seq` is the host's "new crash" signal.
//! `resets` is the one field a power-on clears: it counts the resets since
//! then, where the boot's reset flags name only the latest.

#[cfg(any(target_arch = "riscv32", test))]
use core::ops::Range;
use core::sync::atomic::{AtomicU8, Ordering};

use osc_adapter_protocol::result::{self, Diag};

use crate::hal::rcc;

// INFO `phase` values (adapter-protocol sec 5.1): the steps of this
// adapter's main loop. 0 is `result::PHASE_NONE`, no phase on record.

/// The reset hit during bring-up.
pub const PHASE_BRINGUP: u8 = 1;
/// The reset hit while the main loop serviced the USB device.
pub const PHASE_USB_POLL: u8 = 2;
/// The reset hit while the main loop fed received pipe bytes to the
/// protocol server.
pub const PHASE_PIPE: u8 = 3;
/// The reset hit after ADAPTER_IAP, while the adapter flushed its pipe and
/// entered its loader.
pub const PHASE_ADAPTER_REQ: u8 = 4;
/// The reset hit while the main loop turned bus events into records.
pub const PHASE_PUMP: u8 = 5;
/// The reset hit while the main loop sent a packet of records to the USB
/// host.
pub const PHASE_USB_TX: u8 = 6;
/// The crystal failed to start.
pub const PHASE_HSE_FAIL: u8 = 7;

// Bump on any `Record` layout change: the record outlives a reflash, and a
// layout must never adopt fields another layout wrote.
const MAGIC: u32 = 0x5343_4F54;

#[repr(C)]
struct Record {
    magic: u32,
    seq: u32,
    mcause: u32,
    mepc: u32,
    mtval: u32,
    hse_fail: u32,
    /// Main-loop phase, rewritten at every stage boundary: names where a
    /// watchdog reset caught the loop (the exception fields name a trap).
    phase: u32,
    resets: u32,
}

const _: () = assert!(
    size_of::<Record>() <= 32,
    "record outgrew the CRASH region osc-crash.x reserves"
);

const BLANK: Record = Record {
    magic: MAGIC,
    seq: 0,
    mcause: 0,
    mepc: 0,
    mtval: 0,
    hse_fail: 0,
    phase: result::PHASE_NONE as u32,
    resets: 0,
};

/// Boot snapshot (`boot`, pre-IRQ, once): the reset flags this boot found,
/// and the phase the record held when that reset hit.
static BOOT_RESET: AtomicU8 = AtomicU8::new(0);
static BOOT_PHASE: AtomicU8 = AtomicU8::new(result::PHASE_NONE);

/// Gated on the target, because an ungated extern links on the host only
/// by codegen-unit luck. The host stub lets the record logic run under
/// `cargo test`.
#[cfg(target_arch = "riscv32")]
fn record() -> *mut Record {
    unsafe extern "C" {
        static mut _crash: Record;
    }
    &raw mut _crash
}

#[cfg(not(target_arch = "riscv32"))]
fn record() -> *mut Record {
    use core::cell::SyncUnsafeCell;
    static HOST: SyncUnsafeCell<Record> = SyncUnsafeCell::new(BLANK);
    HOST.get()
}

/// Raw pointer to one field. SAFETY for every volatile access through it:
/// `_crash` is the linker-reserved CRASH region (4-aligned, never aliased
/// by any section), and the writers (pre-IRQ bringup, the main loop, a
/// trap or a panic, both with interrupts off and never returning) never
/// run concurrently.
macro_rules! field {
    ($f:ident) => {
        &raw mut (*record()).$f
    };
}

fn valid() -> bool {
    // SAFETY: see `field!`.
    unsafe { field!(magic).read_volatile() == MAGIC }
}

fn reset_record() {
    // SAFETY: see `field!`.
    unsafe { record().write_volatile(BLANK) }
}

/// Adopt the record (a magic mismatch, first boot or loader clobber,
/// starts it blank), count this reset (a power-on restarts the count),
/// returning the phase the last reset interrupted and marking bringup.
fn adopt(por: bool) -> u8 {
    if !valid() {
        reset_record();
    }
    // SAFETY: see `field!`.
    unsafe {
        let resets = if por {
            0
        } else {
            field!(resets).read_volatile().saturating_add(1)
        };
        field!(resets).write_volatile(resets);
        let at = field!(phase).read_volatile() as u8;
        field!(phase).write_volatile(PHASE_BRINGUP as u32);
        at
    }
}

/// Exception fields in, `seq` up. Adopts a blank record first: a trap
/// before `boot` must still leave evidence.
#[cfg(any(target_arch = "riscv32", test))]
fn write_exception(mcause: u32, mepc: u32, mtval: u32) {
    if !valid() {
        reset_record();
    }
    // SAFETY: see `field!`.
    unsafe {
        field!(mcause).write_volatile(mcause);
        field!(mepc).write_volatile(mepc);
        field!(mtval).write_volatile(mtval);
        let seq = field!(seq).read_volatile().wrapping_add(1);
        field!(seq).write_volatile(seq);
    }
}

/// A panic into the exception fields: `CAUSE_PANIC`, the return address in
/// the code that panicked as `pc`, the one in the core panic function it
/// called as `addr`.
#[cfg(any(target_arch = "riscv32", test))]
fn write_panic(fp: usize, stack: Range<usize>) {
    let (site, entry) = panic_callers(fp, stack);
    write_exception(result::CAUSE_PANIC, site, entry);
}

/// The panic's two return addresses `(site, entry)`, read off the frame
/// chain from `fp`, the frame pointer of `core::panicking::panic_fmt` that
/// the panic handler finds in `s0`. `entry` returns into the core panic
/// function that called `panic_fmt` (bounds check, division by zero,
/// assertion), `site` into the code that called that function. The core
/// panic functions keep frame pointers and the image's own code does not,
/// so a frame pointer is read only while it points into the stack. A
/// panic that calls `panic_fmt` directly gives the code that panicked as
/// `entry` and a `site` that may be 0 or stale.
#[cfg(any(target_arch = "riscv32", test))]
fn panic_callers(fp: usize, stack: Range<usize>) -> (u32, u32) {
    let (entry, up) = frame(fp, &stack).unwrap_or((0, 0));
    let site = frame(up, &stack).map_or(0, |(ra, _)| ra);
    (site, entry)
}

/// The return address and the caller's frame pointer that a function with
/// a frame pointer saves just under it (RISC-V psABI frame layout), or
/// `None` when `fp` is not a word-aligned address within `stack`.
#[cfg(any(target_arch = "riscv32", test))]
fn frame(fp: usize, stack: &Range<usize>) -> Option<(u32, usize)> {
    const W: usize = size_of::<usize>();
    if !fp.is_multiple_of(W) || fp < stack.start + 2 * W || fp > stack.end {
        return None;
    }
    // SAFETY: both words are aligned and lie within the stack.
    unsafe {
        let ra = ((fp - W) as *const usize).read();
        let up = ((fp - 2 * W) as *const usize).read();
        Some((ra as u32, up))
    }
}

/// The stack's span: from the end of `.bss` to the stack top, both
/// placed by qingke-rt's link script.
#[cfg(target_arch = "riscv32")]
fn stack() -> Range<usize> {
    unsafe extern "C" {
        static _ebss: u8;
        static _stack_start: u8;
    }
    (&raw const _ebss) as usize..(&raw const _stack_start) as usize
}

/// First thing after the PFIC scrub: read and clear the reset-cause flags,
/// adopt the record, snapshot both for INFO.
pub fn boot() {
    let r = rcc::take_reset_flags();
    let mut reset = 0;
    for (set, bit) in [
        (r.pinrstf(), result::RESET_PIN),
        (r.porrstf(), result::RESET_POWER_ON),
        (r.sftrstf(), result::RESET_SOFTWARE),
        (r.iwdgrstf(), result::RESET_WATCHDOG),
        (r.wwdgrstf(), result::RESET_WINDOW_WATCHDOG),
        (r.lpwrrstf(), result::RESET_LOW_POWER),
    ] {
        if set {
            reset |= bit;
        }
    }
    BOOT_RESET.store(reset, Ordering::Relaxed);
    BOOT_PHASE.store(
        adopt(reset & result::RESET_POWER_ON != 0),
        Ordering::Relaxed,
    );
}

/// Mark the main-loop stage (one volatile store).
#[inline(always)]
pub fn phase(p: u8) {
    // SAFETY: see `field!`.
    unsafe { field!(phase).write_volatile(p as u32) }
}

/// The crystal never came ready: count it, mark the phase.
pub fn note_hse_fail() {
    // SAFETY: see `field!`.
    unsafe {
        let n = field!(hse_fail).read_volatile().saturating_add(1);
        field!(hse_fail).write_volatile(n);
    }
    phase(PHASE_HSE_FAIL);
}

/// The trap backstop's tail: record the exception, then reset. The loader
/// re-enters the app, bringup re-attaches USB, INFO carries the evidence.
#[cfg(target_arch = "riscv32")]
pub fn exception(mcause: u32, mepc: u32, mtval: u32) -> ! {
    write_exception(mcause, mepc, mtval);
    crate::hal::pfic::software_reset()
}

/// The panic handler's tail, entered by a jump with interrupts off and
/// `fp` the frame pointer it found: record the panic, then reset.
#[cfg(target_arch = "riscv32")]
pub extern "C" fn panic(fp: usize) -> ! {
    write_panic(fp, stack());
    crate::hal::pfic::software_reset()
}

pub fn diag() -> Diag {
    let mut d = Diag::default();
    d.reset = BOOT_RESET.load(Ordering::Relaxed);
    d.phase = BOOT_PHASE.load(Ordering::Relaxed);
    // SAFETY: see `field!`.
    unsafe {
        d.crash_seq = field!(seq).read_volatile();
        d.cause = field!(mcause).read_volatile();
        d.pc = field!(mepc).read_volatile();
        d.addr = field!(mtval).read_volatile();
        d.crystal_fail = field!(hse_fail).read_volatile();
        d.resets = field!(resets).read_volatile();
    }
    d
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;

    /// One static record on the host: tests serialize through a lock and
    /// invalidate it first.
    fn fresh() -> std::sync::MutexGuard<'static, ()> {
        static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
        let g = LOCK.lock().unwrap_or_else(|e| e.into_inner());
        // SAFETY: host stub record, serialized by LOCK.
        unsafe { field!(magic).write_volatile(0) };
        g
    }

    #[test]
    fn garbage_adopts_blank() {
        let _g = fresh();
        // SAFETY: host stub record.
        unsafe { field!(seq).write_volatile(77) };
        assert_eq!(adopt(false), result::PHASE_NONE);
        let d = diag();
        assert_eq!((d.crash_seq, d.crystal_fail), (0, 0));
    }

    #[test]
    fn adopt_reports_phase_at_reset_then_marks_bringup() {
        let _g = fresh();
        adopt(false);
        phase(PHASE_PUMP);
        assert_eq!(adopt(false), PHASE_PUMP);
        // SAFETY: host stub record.
        let now = unsafe { field!(phase).read_volatile() };
        assert_eq!(now, PHASE_BRINGUP as u32);
    }

    #[test]
    fn exceptions_count_and_survive_adopt() {
        let _g = fresh();
        write_exception(5, 0x2a1c, 0x2000_4000);
        write_exception(7, 0x3000, 0x0);
        assert_eq!(adopt(false), result::PHASE_NONE, "record kept, not blanked");
        let d = diag();
        assert_eq!(d.crash_seq, 2);
        assert_eq!((d.cause, d.pc, d.addr), (7, 0x3000, 0));
    }

    /// A fake stack word. The tests read the stack only through
    /// addresses, which the unused-assignment lint does not follow.
    fn put(s: &mut [usize], i: usize, v: usize) {
        s[i] = v;
    }

    #[test]
    fn panic_records_both_callers() {
        let _g = fresh();
        // Two frames, each `.. up ra | fp`: the core panic function's
        // frame above the frame of `panic_fmt`.
        let mut s = [0usize; 8];
        let base = s.as_ptr() as usize;
        let w = size_of::<usize>();
        put(&mut s, 2, base + 8 * w);
        put(&mut s, 3, 0x2d70);
        put(&mut s, 7, 0x3e8a);
        let stack = base..base + 8 * w;
        write_panic(base + 4 * w, stack);
        let d = diag();
        assert_eq!(d.crash_seq, 1);
        assert_eq!(
            (d.cause, d.pc, d.addr),
            (result::CAUSE_PANIC, 0x3e8a, 0x2d70)
        );
        adopt(false);
        assert_eq!(diag().cause, result::CAUSE_PANIC, "kept across a reset");
    }

    #[test]
    fn panic_callers_stop_at_a_frame_pointer_off_the_stack() {
        let mut s = [0usize; 4];
        let base = s.as_ptr() as usize;
        let w = size_of::<usize>();
        let stack = base..base + 4 * w;
        put(&mut s, 3, 0x2d70);
        for up in [0, base + 4 * w + w, base + w, base + 3 * w + 1] {
            put(&mut s, 2, up);
            assert_eq!(panic_callers(base + 4 * w, stack.clone()), (0, 0x2d70));
        }
        assert_eq!(panic_callers(base + 5 * w, stack.clone()), (0, 0));
        assert_eq!(panic_callers(base + w, stack.clone()), (0, 0));
        assert_eq!(panic_callers(base + 4 * w - 2, stack), (0, 0));
    }

    #[test]
    fn resets_count_until_power_on() {
        let _g = fresh();
        adopt(true);
        assert_eq!(diag().resets, 0);
        adopt(false);
        adopt(false);
        assert_eq!(diag().resets, 2);
        adopt(true);
        assert_eq!(diag().resets, 0);
    }

    #[test]
    fn hse_failures_count() {
        let _g = fresh();
        adopt(false);
        note_hse_fail();
        note_hse_fail();
        assert_eq!(diag().crystal_fail, 2);
        assert_eq!(adopt(false), PHASE_HSE_FAIL);
    }
}
