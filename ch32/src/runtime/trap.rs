//! Vector-table backstops, both overriding qingke-rt's weak defaults, and
//! the panic handler.
//!
//! Interrupts: this firmware enables no PFIC sources, but the loader's jump
//! is not a reset and qingke-rt's startup turns MIE on: a source the loader
//! left enabled+pending would dispatch before bringup's scrub.
//! `DefaultHandler` retires exactly the offending source and returns,
//! instead of parking in the stock loop.
//!
//! Exceptions: the stock handler parks forever, USB dead, nothing recorded.
//! `ExceptionHandler` (every `__EXCEPTIONS` entry resolves to it) writes
//! mcause/mepc/mtval into the crash record and resets; bringup re-attaches
//! and INFO carries the evidence.
//!
//! Panics: the handler masks interrupts, as a trap entry does, and passes
//! `s0` to the crash record, which reads the panic's return addresses off
//! the frame chain from it and resets within microseconds. A parked core
//! would leave the bus pin as the panic found it, claimed or held low,
//! until the watchdog reset.

#[cfg(target_arch = "riscv32")]
#[unsafe(export_name = "DefaultHandler")]
extern "riscv-interrupt-m" fn default_handler() {
    let mcause: u32;
    // SAFETY: read-only CSR read.
    unsafe { core::arch::asm!("csrr {0}, mcause", out(reg) mcause) };
    if mcause & 0x8000_0000 != 0 {
        crate::hal::pfic::mask_and_unpend(mcause & 0xFF);
    }
}

#[cfg(target_arch = "riscv32")]
#[unsafe(export_name = "ExceptionHandler")]
extern "C" fn exception_handler() -> ! {
    let (mcause, mepc, mtval): (u32, u32, u32);
    // SAFETY: read-only CSR reads.
    unsafe {
        core::arch::asm!(
            "csrr {0}, mcause",
            "csrr {1}, mepc",
            "csrr {2}, mtval",
            out(reg) mcause,
            out(reg) mepc,
            out(reg) mtval,
        )
    };
    crate::runtime::crash::exception(mcause, mepc, mtval)
}

#[cfg(target_arch = "riscv32")]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // `s0` holds the frame pointer of `core::panicking::panic_fmt`, which
    // calls this handler or inlines it. The asm is the whole body, so no
    // code of this function runs before it.
    // SAFETY: masks interrupts and jumps to a function that never returns.
    unsafe {
        core::arch::asm!(
            "csrci mstatus, 0x8",
            "mv a0, s0",
            "j {tail}",
            tail = sym crate::runtime::crash::panic,
            options(noreturn),
        )
    }
}
