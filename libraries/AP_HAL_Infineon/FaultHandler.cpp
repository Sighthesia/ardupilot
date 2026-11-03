/*
  Fault diagnostics for the Infineon CYT4BB7 HAL.

  The SDK declares HardFault_Handler/UsageFault_Handler as weak aliases of
  Default_Fault_Handler, so they can be overridden here.

  The handlers stay deliberately minimal: the CPU is already in an
  unrecoverable state, and calling into C++ (or anything that might touch a
  corrupt stack) escalates a HardFault into a Lockup, which loses the very
  information we want. All they do is copy the exception frame into a fixed
  RAM word and spin. The frame is read back over SWD afterwards.
 */
#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_INFINEON

#include <stdint.h>

#include "infineon.h"

extern "C" {

/*
  Copied verbatim from the exception stack on entry: R0, R1, R2, R3, R12,
  LR, PC, xPSR. g_fault_extra holds CFSR, HFSR, MMFAR, BFAR so the fault can
  be decoded without another debugger round trip.
 */
uint32_t g_fault_frame[8];
uint32_t g_fault_extra[4];
uint32_t g_fault_count;

/*
  Naked handlers, so the compiler cannot adjust sp before we sample it.

  Naked functions may not reference C objects directly, but loading the
  address with a PC-relative literal is fine. Only r0-r3 and r12 are used,
  and nothing is called: any call would need a valid stack and could turn a
  recoverable HardFault into a Lockup.
 */
#define INFINEON_FAULT_FRAME_SAVE                                   \
        "tst   lr, #4              \n"                              \
        "ite   eq                  \n"                              \
        "mrseq r0, msp             \n"                              \
        "mrsne r0, psp             \n"                              \
        "ldr   r1, =g_fault_frame  \n"                              \
        "ldr   r2, [r0, #0]        \n"                              \
        "str   r2, [r1, #0]        \n"                              \
        "ldr   r2, [r0, #4]        \n"                              \
        "str   r2, [r1, #4]        \n"                              \
        "ldr   r2, [r0, #8]        \n"                              \
        "str   r2, [r1, #8]        \n"                              \
        "ldr   r2, [r0, #12]       \n"                              \
        "str   r2, [r1, #12]       \n"                              \
        "ldr   r2, [r0, #16]       \n"                              \
        "str   r2, [r1, #16]       \n"                              \
        "ldr   r2, [r0, #20]       \n"                              \
        "str   r2, [r1, #20]       \n"                              \
        "ldr   r2, [r0, #24]       \n"                              \
        "str   r2, [r1, #24]       \n"                              \
        "ldr   r2, [r0, #28]       \n"                              \
        "str   r2, [r1, #28]       \n"

#define INFINEON_FAULT_STATUS_SAVE                                  \
        "ldr   r1, =g_fault_extra  \n"                              \
        "ldr   r2, =0xE000ED28     \n"                              \
        "ldr   r3, [r2, #0]        \n" /* CFSR  */                  \
        "str   r3, [r1, #0]        \n"                              \
        "ldr   r3, [r2, #4]        \n" /* HFSR  */                  \
        "str   r3, [r1, #4]        \n"                              \
        "ldr   r3, [r2, #12]       \n" /* MMFAR */                  \
        "str   r3, [r1, #8]        \n"                              \
        "ldr   r3, [r2, #16]       \n" /* BFAR  */                  \
        "str   r3, [r1, #12]       \n"                              \
        "ldr   r1, =g_fault_count  \n"                              \
        "ldr   r3, [r1]            \n"                              \
        "adds  r3, r3, #1          \n"                              \
        "str   r3, [r1]            \n"                              \
        "1: b  1b                  \n"

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile(INFINEON_FAULT_FRAME_SAVE
                   INFINEON_FAULT_STATUS_SAVE);
}

__attribute__((naked)) void UsageFault_Handler(void)
{
    __asm volatile(INFINEON_FAULT_FRAME_SAVE
                   INFINEON_FAULT_STATUS_SAVE);
}

}  // extern "C"

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_INFINEON
