/*
  Fault diagnostics for the Infineon CYT4BB7 HAL.

  The SDK declares HardFault_Handler/UsageFault_Handler as weak aliases of
  Default_Fault_Handler, so they can be overridden here. When the target
  faults before the console is usable (which happens if the crash is in the
  early FreeRTOS bring-up), this writes a short report straight into the
  SCB0 TX FIFO, bypassing the whole AP_HAL serial stack.
 */
#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_INFINEON

#include <stdint.h>

#include "infineon.h"

namespace {

// SCB0 is SERIAL0 / the debug console on this board (P0.1 = DEBUG_TX).
// Only the raw FIFO register is touched, so this works before AP_HAL's
// UARTDriver exists.
constexpr uintptr_t SCB0_TX_FIFO_WR = 0x40600240;
constexpr uintptr_t SCB0_TX_FIFO_STATUS = 0x40600208;
constexpr uint32_t SCB0_TX_FIFO_FULL = 0x200;

void fault_putc(char c)
{
    // spin until the FIFO has room; the UART keeps draining it in hardware
    for (uint32_t spin = 0; spin < 200000; spin++) {
        if ((*reinterpret_cast<volatile uint32_t *>(SCB0_TX_FIFO_STATUS) &
             SCB0_TX_FIFO_FULL) == 0) {
            break;
        }
    }
    *reinterpret_cast<volatile uint32_t *>(SCB0_TX_FIFO_WR) =
        static_cast<uint32_t>(static_cast<uint8_t>(c));
}

void fault_puts(const char *s)
{
    while (*s != '\0') {
        fault_putc(*s++);
    }
}

void fault_hex(uint32_t v)
{
    static const char digits[] = "0123456789abcdef";
    fault_puts("0x");
    for (int shift = 28; shift >= 0; shift -= 4) {
        fault_putc(digits[(v >> shift) & 0xF]);
    }
}

}  // namespace

/*
  Naked trampolines. The CPU has already pushed {R0,R1,R2,R3,R12,LR,PC,xPSR}
  on the stack that was active before the fault, so copy that frame into
  g_fault_frame and then call the C reporter. Naked, because the compiler
  must not adjust sp before we read it.
 */
extern "C" {

// Filled by the assembly trampoline before the C reporter runs. C linkage so
// the naked handlers can name it directly in asm.
uint32_t g_fault_frame[8];

void infineon_hard_fault_report(void);
void infineon_usage_fault_report(void);

__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile(
        "tst  lr, #4            \n"
        "ite  eq                \n"
        "mrseq r0, msp          \n"
        "mrsne r0, psp          \n"
        "ldr  r1, =g_fault_frame \n"
        "ldmia r0, {r2-r9}      \n"
        "stmia r1, {r2-r9}      \n"
        "bl   infineon_hard_fault_report \n"
        "1: b 1b                \n");
}

__attribute__((naked)) void UsageFault_Handler(void)
{
    __asm volatile(
        "tst  lr, #4            \n"
        "ite  eq                \n"
        "mrseq r0, msp          \n"
        "mrsne r0, psp          \n"
        "ldr  r1, =g_fault_frame \n"
        "ldmia r0, {r2-r9}      \n"
        "stmia r1, {r2-r9}      \n"
        "bl   infineon_usage_fault_report \n"
        "1: b 1b                \n");
}

void infineon_hard_fault_report(void)
{
    fault_puts("\r\n*** HARD FAULT ***\r\n");
    fault_puts("CFSR  ");
    fault_hex(SCB->CFSR);
    fault_puts("\r\nHFSR  ");
    fault_hex(SCB->HFSR);
    fault_puts("\r\nMMFAR ");
    fault_hex(SCB->MMFAR);
    fault_puts("\r\nBFAR  ");
    fault_hex(SCB->BFAR);
    fault_puts("\r\nICSR  ");
    fault_hex(SCB->ICSR);
    fault_puts("\r\n");

    static const char *names[] = {"R0  ", "R1  ", "R2  ", "R3  ",
                                  "R12 ", "LR  ", "PC  ", "xPSR"};
    for (uint8_t i = 0; i < 8; i++) {
        fault_puts(names[i]);
        fault_hex(g_fault_frame[i]);
        fault_puts("\r\n");
    }
    fault_puts("\r\n");
}

void infineon_usage_fault_report(void)
{
    fault_puts("\r\n*** USAGE FAULT ***\r\n");
    fault_puts("CFSR  ");
    fault_hex(SCB->CFSR);
    fault_puts("\r\nHFSR  ");
    fault_hex(SCB->HFSR);
    fault_puts("\r\nICSR  ");
    fault_hex(SCB->ICSR);
    fault_puts("\r\n");

    static const char *names[] = {"R0  ", "R1  ", "R2  ", "R3  ",
                                  "R12 ", "LR  ", "PC  ", "xPSR"};
    for (uint8_t i = 0; i < 8; i++) {
        fault_puts(names[i]);
        fault_hex(g_fault_frame[i]);
        fault_puts("\r\n");
    }
    fault_puts("\r\n");
}

}  // extern "C"

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_INFINEON
