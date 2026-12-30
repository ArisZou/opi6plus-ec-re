/*
 * spi_recovery.c - Minimal UART2-to-SPI BIOS recovery mode (v1, 460800 8N1)
 *
 * Placed in COMMON (unbanked) so BANK2 (flash_smfi.c) is untouched.
 * Reuses g_flash_page_buf (XDATA 0x8200, 256 B) and static __xdata locals
 * to keep SSEG stack usage flat.
 *
 * Safety invariants:
 *   - Requires SoC off: g_sys_power_state >= PWR_STATE_SD (S5/G3/G3P/G3PP)
 *     and both SOC_SLP3 (GPDRH.0) and SOC_SLP5 (GPDRB.5) high (1).
 *   - Hardcodes external SPI flash only (smfi_set_mode_flag(1U) -> 0x0f).
 *     Never touches internal e-flash (0x4f) or SPI_OP_INT_* ops.
 *   - Verifies Winbond W25Q64.W JEDEC ID (EF 60 17) before accepting commands.
 *   - Enforces < 8 MiB (0x800000) bounds and 4 KiB / 256 B alignment.
 *   - Kicks ETWD watchdog during UART waits and flash operations.
 *
 * Stop-and-Wait Protocol (CRC-16/CCITT-FALSE, poly 0x1021, init 0xFFFF):
 *   Host -> EC: [0xAA] [CMD] [LEN_HI] [LEN_LO] [PAYLOAD 0..259B] [CRC_HI] [CRC_LO]
 *               (CRC covers CMD..PAYLOAD)
 *   EC -> Host: [0x06] (when DATA empty)
 *               [0x06] [DATA...] [CRC_HI] [CRC_LO] (CRC covers DATA)
 *               [0x15] [ERR] on error
 */

#include "sdcc_compat.h"
#include "it5570_mmio.h"
#include "ec_globals.h"

/* --- Protocol framing & command opcodes --- */
#define SPI_REC_SYNC              0xaaU
#define SPI_REC_ACK               0x06U
#define SPI_REC_NAK               0x15U
#define SPI_REC_PROTO_REV         0x01U

#define SPI_REC_CMD_GET_INFO      0x01U
#define SPI_REC_CMD_ERASE_4K      0x02U
#define SPI_REC_CMD_WRITE_PAGE    0x03U
#define SPI_REC_CMD_READ_PAGE     0x04U
#define SPI_REC_CMD_CHECKSUM      0x05U
#define SPI_REC_CMD_EXIT_RESET    0x07U

/* --- NAK error codes --- */
#define SPI_REC_ERR_BAD_CRC       0x01U
#define SPI_REC_ERR_BAD_CMD       0x02U
#define SPI_REC_ERR_BAD_ADDR      0x03U
#define SPI_REC_ERR_SOC_NOT_OFF   0x04U
#define SPI_REC_ERR_JEDEC         0x05U
#define SPI_REC_ERR_TIMEOUT       0x06U

/* --- Hardware / flash constants --- */
#define SPI_REC_MAX_PAYLOAD       259U
#define SPI_REC_FLASH_SIZE        0x00800000UL /* 8 MiB (W25Q64.W) */
#define SPI_REC_JEDEC_MFR         0xefU
#define SPI_REC_JEDEC_TYPE        0x60U
#define SPI_REC_JEDEC_CAP         0x17U
#define SPI_REC_CMD_SE_4K         0x20U

#define UART2_LSR_DR              0x01U
#define UART2_LSR_TEMT            0x40U
#define UART2_FCR_RESET           0xc7U

#define FLASH_PAGE_BUF_HI         0x82U
#define FLASH_PAGE_BUF_LO         0x00U

#define RX_TIMEOUT_OUTER          8U
#define RX_TIMEOUT_INNER          60000U
#define TX_DRAIN_LIMIT            2000U

/* --- External subsystem declarations --- */
extern void disable_global_irqs(void);
extern void enable_global_irqs(void);
extern void uart2_tx_byte(uint8_t ch);
extern void smfi_set_mode_flag(uint8_t mode) BANKED;
extern void smfi_rom_op_dispatch(uint8_t op) BANKED;

/* --- Static XDATA state (keeps SSEG stack usage flat) --- */
static __xdata uint8_t  s_rx_byte;
static __xdata uint8_t  s_cmd;
static __xdata uint16_t s_len;
static __xdata uint16_t s_crc;
static __xdata uint16_t s_rx_crc;
static __xdata uint8_t  s_arg[6];
static __xdata uint8_t  s_info_buf[5];
static __xdata uint32_t s_csum_addr;
static __xdata uint32_t s_csum_rem;
static __xdata uint16_t s_csum_acc;
static __xdata uint8_t  s_saved_flhctrl3;
static __xdata uint8_t  s_saved_gpdrj;

/* --------------------------------------------------------------------------
 * spi_recovery_crc16_update
 * Bitwise CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no final XOR).
 * Exported for unit testing in tools/sim_test.py.
 * -------------------------------------------------------------------------- */
uint16_t spi_recovery_crc16_update(uint16_t crc, uint8_t byte_val)
{
    uint8_t bit;

    crc ^= (uint16_t)((uint16_t)byte_val << 8);
    for (bit = 0U; bit < 8U; bit++) {
        if ((crc & 0x8000U) != 0U) {
            crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021U);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* --------------------------------------------------------------------------
 * spi_recovery_kick_wdt
 * Kicks ETWD keyed watchdog (0x5c) and reloads counter (EWDRST) so long
 * UART transfers and 4 KiB erases do not trigger a watchdog reset.
 * -------------------------------------------------------------------------- */
static void spi_recovery_kick_wdt(void)
{
    ITE_ETWD_EWDKEYR = 0x5cU;
    ITE_ETWD_ETWCTRL |= 0x20U;
}

/* --------------------------------------------------------------------------
 * spi_recovery_soc_is_off
 * Returns 1 only when the SoC is off (S5/SD, G3, G3P, or G3PP) and both
 * SOC_SLP3 (GPDRH.0) and SOC_SLP5 (GPDRB.5) are high (deasserted/sleeping).
 * -------------------------------------------------------------------------- */
static uint8_t spi_recovery_soc_is_off(void)
{
    if (g_sys_power_state < PWR_STATE_SD) {
        return 0U;
    }
    if (((ITE_GPIO_GPDRH & 0x01U) == 0U) || ((ITE_GPIO_GPDRB & 0x20U) == 0U)) {
        return 0U;
    }
    return 1U;
}

/* --------------------------------------------------------------------------
 * UART2 framing helpers
 * -------------------------------------------------------------------------- */
static void spi_recovery_send_nak(uint8_t err_code)
{
    uart2_tx_byte(SPI_REC_NAK);
    uart2_tx_byte(err_code);
}

static void spi_recovery_send_ack_data(__xdata const uint8_t *buf, uint16_t len)
{
    static __xdata uint16_t tx_crc;
    static __xdata uint16_t tx_i;
    static __xdata uint8_t  b;

    uart2_tx_byte(SPI_REC_ACK);
    if (len == 0U) {
        return;
    }

    tx_crc = 0xffffU;
    for (tx_i = 0U; tx_i < len; tx_i++) {
        b = buf[tx_i];
        uart2_tx_byte(b);
        tx_crc = spi_recovery_crc16_update(tx_crc, b);
    }
    uart2_tx_byte((uint8_t)(tx_crc >> 8));
    uart2_tx_byte((uint8_t)(tx_crc & 0xffU));
}

static uint8_t spi_recovery_rx_byte(void)
{
    uint8_t  outer;
    uint16_t inner;

    /* Fast path: drain ready RX FIFO byte immediately (460800 baud = 21.7 us/byte) */
    if ((ITE_UART2_LSR & UART2_LSR_DR) != 0U) {
        s_rx_byte = ITE_UART2_RBR;
        return 1U;
    }

    for (outer = 0U; outer < RX_TIMEOUT_OUTER; outer++) {
        spi_recovery_kick_wdt();
        for (inner = 0U; inner < RX_TIMEOUT_INNER; inner++) {
            if ((ITE_UART2_LSR & UART2_LSR_DR) != 0U) {
                s_rx_byte = ITE_UART2_RBR;
                return 1U;
            }
        }
    }
    return 0U;
}

/* --------------------------------------------------------------------------
 * External SPI flash command helpers (always ECINDAR3 = 0x0f external flash)
 * -------------------------------------------------------------------------- */
static void spi_recovery_stage_addr(uint8_t hi, uint8_t mid, uint8_t lo)
{
    smfi_set_mode_flag(1U);
    g_smfi_flash_addr[0] = hi;
    g_smfi_flash_addr[1] = mid;
    g_smfi_flash_addr[2] = lo;
}

static void spi_recovery_stage_page_buf(void)
{
    g_smfi_buf_ptr_hi = FLASH_PAGE_BUF_HI;
    g_smfi_buf_ptr_lo = FLASH_PAGE_BUF_LO;
}

static uint8_t spi_recovery_page_is_blank(void)
{
    static __xdata uint16_t idx;

    for (idx = 0U; idx < 256U; idx++) {
        if (g_flash_page_buf[idx] != 0xffU) {
            return 0U;
        }
    }
    return 1U;
}

/* --------------------------------------------------------------------------
 * Command handlers
 * -------------------------------------------------------------------------- */
static void spi_recovery_handle_get_info(void)
{
    if (s_len != 0U) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
        return;
    }

    smfi_set_mode_flag(1U);
    spi_recovery_kick_wdt();
    smfi_rom_op_dispatch(SPI_OP_READ_JEDEC_ID);
    spi_recovery_kick_wdt();

    s_info_buf[0] = g_smfi_flash_id[0];
    s_info_buf[1] = g_smfi_flash_id[1];
    s_info_buf[2] = g_smfi_flash_id[2];
    s_info_buf[3] = SPI_REC_PROTO_REV;
    s_info_buf[4] = 0xffU; /* no standalone RDSR helper in BANK2 */
    spi_recovery_send_ack_data(s_info_buf, 5U);
}

static void spi_recovery_handle_erase_4k(void)
{
    if (s_len != 3U) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
        return;
    }
    if ((s_arg[0] >= 0x80U) || ((s_arg[1] & 0x0fU) != 0U) || (s_arg[2] != 0U)) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_ADDR);
        return;
    }

    spi_recovery_stage_addr(s_arg[0], s_arg[1], s_arg[2]);
    g_smfi_erase_cmd = SPI_REC_CMD_SE_4K;

    spi_recovery_kick_wdt();
    smfi_rom_op_dispatch(SPI_OP_WRITE_ENABLE);
    smfi_rom_op_dispatch(SPI_OP_ERASE_ADDR);
    smfi_rom_op_dispatch(SPI_OP_WRITE_DISABLE_WAIT);
    spi_recovery_kick_wdt();

    uart2_tx_byte(SPI_REC_ACK);
}

static void spi_recovery_handle_write_page(void)
{
    if (s_len != 259U) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
        return;
    }
    if ((s_arg[0] >= 0x80U) || (s_arg[2] != 0U)) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_ADDR);
        return;
    }

    if (spi_recovery_page_is_blank() != 0U) {
        uart2_tx_byte(SPI_REC_ACK);
        return;
    }

    spi_recovery_stage_addr(s_arg[0], s_arg[1], s_arg[2]);
    spi_recovery_stage_page_buf();

    spi_recovery_kick_wdt();
    smfi_rom_op_dispatch(SPI_OP_WRITE_ENABLE);
    smfi_rom_op_dispatch(SPI_OP_PAGE_PROG_256);
    smfi_rom_op_dispatch(SPI_OP_WRITE_DISABLE_WAIT);
    spi_recovery_kick_wdt();

    uart2_tx_byte(SPI_REC_ACK);
}

static void spi_recovery_handle_read_page(void)
{
    if (s_len != 3U) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
        return;
    }
    if ((s_arg[0] >= 0x80U) || (s_arg[2] != 0U)) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_ADDR);
        return;
    }

    spi_recovery_stage_addr(s_arg[0], s_arg[1], s_arg[2]);
    spi_recovery_stage_page_buf();

    spi_recovery_kick_wdt();
    smfi_rom_op_dispatch(SPI_OP_FAST_READ_256);
    spi_recovery_kick_wdt();

    spi_recovery_send_ack_data(g_flash_page_buf, 256U);
}

/*
 * Computes the same 16-bit two's-complement checksum as smfi_flash_checksum_range()
 * over [addr24, addr24 + len24), using SPI_OP_FAST_READ_256 so the full 8 MiB
 * external flash is covered (stock smfi_flash_checksum_range is capped at hi < 2
 * / 128 KiB and writes g_flash_range_ar3 instead of ECINDAR3).
 */
static void spi_recovery_handle_checksum(void)
{
    static __xdata uint16_t page_off;
    static __xdata uint16_t chunk;
    static __xdata uint16_t idx;

    if (s_len != 6U) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
        return;
    }

    s_csum_addr = ((uint32_t)s_arg[0] << 16) |
                  ((uint32_t)s_arg[1] << 8) |
                  (uint32_t)s_arg[2];
    s_csum_rem  = ((uint32_t)s_arg[3] << 16) |
                  ((uint32_t)s_arg[4] << 8) |
                  (uint32_t)s_arg[5];

    if ((s_csum_rem == 0UL) ||
        (s_csum_addr >= SPI_REC_FLASH_SIZE) ||
        (s_csum_rem > (SPI_REC_FLASH_SIZE - s_csum_addr))) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_ADDR);
        return;
    }

    s_csum_acc = 0U;
    while (s_csum_rem > 0UL) {
        page_off = (uint16_t)(s_csum_addr & 0xffUL);
        chunk = (uint16_t)(256U - page_off);
        if ((uint32_t)chunk > s_csum_rem) {
            chunk = (uint16_t)s_csum_rem;
        }

        spi_recovery_stage_addr((uint8_t)(s_csum_addr >> 16),
                                (uint8_t)(s_csum_addr >> 8),
                                0x00U);
        spi_recovery_stage_page_buf();
        spi_recovery_kick_wdt();
        smfi_rom_op_dispatch(SPI_OP_FAST_READ_256);

        for (idx = 0U; idx < chunk; idx++) {
            s_csum_acc = (uint16_t)(s_csum_acc + g_flash_page_buf[page_off + idx]);
        }

        s_csum_addr += (uint32_t)chunk;
        s_csum_rem  -= (uint32_t)chunk;
    }
    spi_recovery_kick_wdt();

    s_csum_acc = (uint16_t)((uint16_t)(~s_csum_acc) + 1U);
    s_info_buf[0] = (uint8_t)(s_csum_acc >> 8);
    s_info_buf[1] = (uint8_t)(s_csum_acc & 0xffU);
    spi_recovery_send_ack_data(s_info_buf, 2U);
}

static void spi_recovery_handle_exit_reset(void)
{
    static __xdata uint16_t drain;

    if (s_len != 0U) {
        spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
        return;
    }

    ITE_SMFI_FLHCTRL3 |= 0x01U;
    ITE_GPIO_GPDRJ    |= 0x20U; /* release external SPI mux back to SoC */
    uart2_tx_byte(SPI_REC_ACK);
    for (drain = 0U; drain < TX_DRAIN_LIMIT; drain++) {
        if ((ITE_UART2_LSR & UART2_LSR_TEMT) != 0U) {
            break;
        }
    }
    ITE_ETWD_ETWCTRL &= (uint8_t)~0x20U; /* ensure EWDSCEN does not stall WDT */
    ITE_ETWD_ETWCFG   = 0x20U;
    ITE_ETWD_EWDCNTLR = 0x01U;
    ITE_ETWD_EWDKEYR  = 0x5aU;
    for (;;) {
        /* wait for clean EC watchdog reset */
    }
}

/* --------------------------------------------------------------------------
 * spi_recovery_enter
 * Entry point called from sanity_cmd_handler() on opcode 0xF0 + "SPIR".
 * -------------------------------------------------------------------------- */
void spi_recovery_enter(void)
{
    static __xdata uint16_t i;
    static __xdata uint8_t  len_hi;
    static __xdata uint8_t  len_lo;

    /* 1. Safety gate: require SoC off (S5/SD, G3, G3P, G3PP & SLP3/SLP5 high) */
    if (spi_recovery_soc_is_off() == 0U) {
        spi_recovery_send_nak(SPI_REC_ERR_SOC_NOT_OFF);
        return;
    }

    /* Let any preceding SanityCmd log byte finish shifting out before FIFO flush */
    for (i = 0U; i < TX_DRAIN_LIMIT; i++) {
        if ((ITE_UART2_LSR & UART2_LSR_TEMT) != 0U) {
            break;
        }
    }

    /* 2. Disable IRQs, claim external SPI mux (GPDRJ.5=0) & bus (FLHCTRL3.0=0), verify JEDEC */
    disable_global_irqs();
    spi_recovery_kick_wdt();
    s_saved_gpdrj    = ITE_GPIO_GPDRJ;
    s_saved_flhctrl3 = ITE_SMFI_FLHCTRL3;
    ITE_GPIO_GPDRJ    = (uint8_t)(s_saved_gpdrj & 0xdfU);
    NOP();
    ITE_SMFI_FLHCTRL3 = (uint8_t)(s_saved_flhctrl3 & 0xfeU);
    ITE_UART2_FCR = UART2_FCR_RESET;

    smfi_set_mode_flag(1U);
    smfi_rom_op_dispatch(SPI_OP_READ_JEDEC_ID);

    if ((g_smfi_flash_id[0] != SPI_REC_JEDEC_MFR) ||
        (g_smfi_flash_id[1] != SPI_REC_JEDEC_TYPE) ||
        (g_smfi_flash_id[2] != SPI_REC_JEDEC_CAP)) {
        ITE_SMFI_FLHCTRL3 = s_saved_flhctrl3;
        ITE_GPIO_GPDRJ    = (uint8_t)((ITE_GPIO_GPDRJ & 0xdfU) | (s_saved_gpdrj & 0x20U));
        spi_recovery_send_nak(SPI_REC_ERR_JEDEC);
        enable_global_irqs();
        return;
    }

    /* 3. Stop-and-Wait recovery command loop (exits only via 0x07 EXIT_RESET) */
    for (;;) {
        /* Wait for 0xAA sync byte */
        for (;;) {
            spi_recovery_kick_wdt();
            if ((ITE_UART2_LSR & UART2_LSR_DR) != 0U) {
                if (ITE_UART2_RBR == SPI_REC_SYNC) {
                    break;
                }
            }
        }

        if (spi_recovery_rx_byte() == 0U) {
            spi_recovery_send_nak(SPI_REC_ERR_TIMEOUT);
            continue;
        }
        s_cmd = s_rx_byte;

        if (spi_recovery_rx_byte() == 0U) {
            spi_recovery_send_nak(SPI_REC_ERR_TIMEOUT);
            continue;
        }
        len_hi = s_rx_byte;

        if (spi_recovery_rx_byte() == 0U) {
            spi_recovery_send_nak(SPI_REC_ERR_TIMEOUT);
            continue;
        }
        len_lo = s_rx_byte;
        s_len  = (uint16_t)(((uint16_t)len_hi << 8) | len_lo);

        if (s_len > SPI_REC_MAX_PAYLOAD) {
            ITE_UART2_FCR = UART2_FCR_RESET;
            spi_recovery_send_nak(SPI_REC_ERR_BAD_ADDR);
            continue;
        }

        /* Drain payload + CRC first without inline CRC math to avoid 460800-baud RX FIFO overrun */
        for (i = 0U; i < s_len; i++) {
            if (spi_recovery_rx_byte() == 0U) {
                break;
            }
            if (s_cmd == SPI_REC_CMD_WRITE_PAGE) {
                if (i < 3U) {
                    s_arg[i] = s_rx_byte;
                } else {
                    g_flash_page_buf[i - 3U] = s_rx_byte;
                }
            } else if (i < 6U) {
                s_arg[i] = s_rx_byte;
            } else {
                g_flash_page_buf[i - 6U] = s_rx_byte;
            }
        }
        if (i < s_len) {
            spi_recovery_send_nak(SPI_REC_ERR_TIMEOUT);
            continue;
        }

        if (spi_recovery_rx_byte() == 0U) {
            spi_recovery_send_nak(SPI_REC_ERR_TIMEOUT);
            continue;
        }
        s_rx_crc = (uint16_t)((uint16_t)s_rx_byte << 8);

        if (spi_recovery_rx_byte() == 0U) {
            spi_recovery_send_nak(SPI_REC_ERR_TIMEOUT);
            continue;
        }
        s_rx_crc |= (uint16_t)s_rx_byte;

        /* Compute CRC-16 offline while stop-and-wait host waits for ACK/NAK */
        s_crc = 0xffffU;
        s_crc = spi_recovery_crc16_update(s_crc, s_cmd);
        s_crc = spi_recovery_crc16_update(s_crc, len_hi);
        s_crc = spi_recovery_crc16_update(s_crc, len_lo);
        for (i = 0U; i < s_len; i++) {
            uint8_t b;
            if (s_cmd == SPI_REC_CMD_WRITE_PAGE) {
                b = (i < 3U) ? s_arg[i] : g_flash_page_buf[i - 3U];
            } else if (i < 6U) {
                b = s_arg[i];
            } else {
                b = g_flash_page_buf[i - 6U];
            }
            s_crc = spi_recovery_crc16_update(s_crc, b);
        }

        if (s_rx_crc != s_crc) {
            spi_recovery_send_nak(SPI_REC_ERR_BAD_CRC);
            continue;
        }

        switch (s_cmd) {
        case SPI_REC_CMD_GET_INFO:
            spi_recovery_handle_get_info();
            break;
        case SPI_REC_CMD_ERASE_4K:
            spi_recovery_handle_erase_4k();
            break;
        case SPI_REC_CMD_WRITE_PAGE:
            spi_recovery_handle_write_page();
            break;
        case SPI_REC_CMD_READ_PAGE:
            spi_recovery_handle_read_page();
            break;
        case SPI_REC_CMD_CHECKSUM:
            spi_recovery_handle_checksum();
            break;
        case SPI_REC_CMD_EXIT_RESET:
            spi_recovery_handle_exit_reset();
            break;
        default:
            spi_recovery_send_nak(SPI_REC_ERR_BAD_CMD);
            break;
        }
    }
}
