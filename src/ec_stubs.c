/*
 * ec_stubs.c - Empty 1-byte RET hook stubs referenced across EC modules.
 *
 * Each function below maps directly to a verified 1-byte RET (0x22) entry in
 * asm/nonmatchings/. Keeping them in one dedicated file lets every cross-file
 * call resolve cleanly under SDCC 4.6.0 without cluttering core modules.
 */

#include "sdcc_compat.h"

/* bank0:eb38 — empty RET hook */
void intc_isr3_bit0_hook(void) {}

/* bank0:eb3b — empty RET hook */
void intc_isr3_bit3_hook(void) {}

/* bank0:eec8 — empty RET hook */
void intc_post_dispatch_hook(void) {}

/* bank0:ec79 — empty RET hook */
void intc_pre_dispatch_hook(void) {}

/* bank0:eb39 — empty RET hook */
void pmc2_isr3_bit1_hook(void) {}

/* bank0:eb16 — empty RET hook */
void ps2_ch1_irq_handler(void) {}

/* bank0:eb15 — empty RET hook */
void ps2_ch2_irq_handler(void) {}

/* bank0:eb14 — empty RET hook */
void ps2_ch3_irq_handler(void) {}

/* bank0:a036 — empty RET hook */
void kbc_dispatch_pending_byte(uint8_t val)
{
    (void)val;
}

/* bank0:a033 — empty RET hook */
void main_loop_hook_a033(void) {}

/* bank0:a037 — empty RET hook */
void main_loop_hook_a037(void) {}

/* bank0:9fec — empty RET hook */
void tick_even_preamble_9fec(void) {}

/* bank0:9fea — empty RET hook */
void tick_hid_hook_9fea(void) {}

/* bank0:9f60 — empty RET hook */
void tick_odd_handler_9f60(void) {}

/* bank0:a022 — empty RET hook */
void tick_outer_case2_a022(void) {}

/* bank0:a024 — empty RET hook */
void tick_outer_case4_a024(void) {}

/* bank0:a021 — empty RET hook */
void tick_outer_handler_a021(void) {}

/* bank0:9ff9 — empty RET hook */
void tick_phase4_handler(void) {}

/* bank0:9ffa — empty RET hook */
void tick_phase6_handler(void) {}

/* bank0:a020 — empty RET hook */
void tick_phase8_even_handler(void) {}

/* bank0:c749 — empty RET hook called before ec_ram_zero_init */
void boot_pre_ram_init_hook(void) {}

/* bank0:c74a — empty RET hook called after ec_ram_zero_init */
void boot_post_ram_init_hook(void) {}

/* bank0:ec70 — empty RET hook tail-called by boot_irq_enable_072a */
void boot_irq_post_hook_ec70(void) {}

/* bank0:9f61 — empty RET hook */
void tick_pre_hook_9f61(void) {}
