//! Compile-only production codegen audit of the guest OS-event exercise.
#![no_std]
#![allow(dead_code)]
#[path = "../../src/nvidia/kernel/clock.rs"]
mod clock;
#[path = "../../src/nvidia/kernel/dma.rs"]
mod dma;
#[path = "../../src/nvidia/kernel/gpu.rs"]
mod gpu;
#[path = "../../src/nvidia/kernel/gpu_registry.rs"]
mod gpu_registry;
#[path = "../../src/nvidia/kernel/nano_timer.rs"]
mod nano_timer;
#[path = "../../src/nvidia/kernel/scheduling.rs"]
mod scheduling;
#[path = "../../src/nvidia/kernel/thread.rs"]
mod thread;
#[path = "../../src/nvidia/kernel/timer_event.rs"]
mod timer_event;
#[path = "timer_event.rs"]
mod timer_event_test;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    unsafe { core::arch::asm!("ud2", options(noreturn, nostack)) }
}
