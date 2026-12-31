/*
 * mcp2515.cpp
 *
 * Copyright (C) 2026, SpaceLab.
 * Copyright (C) 2026, Felipe Juliano.
 *
 * This file is part of AOCS.
 *
 * AOCS is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * AOCS is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with AOCS. If not, see <http://www.gnu.org/licenses/>.
 *
 */

/**
 * \brief Microchip MCP2515 Stand-Alone CAN Controller implementation (DS20001801K).
 */

#include "mcp2515.h"

#include <string.h>
#include <bsp/irq.h>

#include "../../board/adcs_v2_pinout.h"
#include "../../csp/adcs_csp.h"
#include "../stm32f411_spi.h"

namespace {

/* MCP2515 Table 12-1 SPI Instruction Set (DS20001801K). */
constexpr uint8_t CMD_RESET       = 0xC0U;
constexpr uint8_t CMD_READ        = 0x03U;
constexpr uint8_t CMD_WRITE       = 0x02U;
constexpr uint8_t CMD_BIT_MODIFY  = 0x05U;
constexpr uint8_t CMD_READ_STATUS = 0xA0U;
constexpr uint8_t CMD_LOAD_TXB0   = 0x40U;
constexpr uint8_t CMD_LOAD_TXB1   = 0x42U;
constexpr uint8_t CMD_LOAD_TXB2   = 0x44U;
constexpr uint8_t CMD_RTS_BASE    = 0x80U;
constexpr uint8_t CMD_READ_RXB0   = 0x90U;
constexpr uint8_t CMD_READ_RXB1   = 0x94U;

/* MCP2515 Table 11-1 / Table 11-2 Register Map (DS20001801K p. 63). */
constexpr uint8_t REG_RXF0SIDH = 0x00U;
constexpr uint8_t REG_RXF1SIDH = 0x04U;
constexpr uint8_t REG_RXF2SIDH = 0x08U;
constexpr uint8_t REG_CANSTAT  = 0x0EU;
constexpr uint8_t REG_CANCTRL  = 0x0FU;
constexpr uint8_t REG_RXF3SIDH = 0x10U;
constexpr uint8_t REG_RXF4SIDH = 0x14U;
constexpr uint8_t REG_RXF5SIDH = 0x18U;
constexpr uint8_t REG_TEC      = 0x1CU;
constexpr uint8_t REG_REC      = 0x1DU;
constexpr uint8_t REG_RXM0SIDH = 0x20U;
constexpr uint8_t REG_RXM1SIDH = 0x24U;
constexpr uint8_t REG_CNF3     = 0x28U;
constexpr uint8_t REG_CNF2     = 0x29U;
constexpr uint8_t REG_CNF1     = 0x2AU;
constexpr uint8_t REG_CANINTE  = 0x2BU;
constexpr uint8_t REG_CANINTF  = 0x2CU;
constexpr uint8_t REG_EFLG     = 0x2DU;
constexpr uint8_t REG_TXB0CTRL = 0x30U;
constexpr uint8_t REG_TXB1CTRL = 0x40U;
constexpr uint8_t REG_TXB2CTRL = 0x50U;
constexpr uint8_t REG_RXB0CTRL = 0x60U;
constexpr uint8_t REG_RXB1CTRL = 0x70U;

/* CANCTRL / CANSTAT OPMOD bits [7:5]. */
constexpr uint8_t CANCTRL_REQOP_MASK   = 0xE0U;
constexpr uint8_t CANCTRL_REQOP_NORMAL = 0x00U;
constexpr uint8_t CANCTRL_REQOP_CONFIG = 0x80U;

/* CANINTE / CANINTF bits. */
constexpr uint8_t INT_RX0IF = (1U << 0U);
constexpr uint8_t INT_RX1IF = (1U << 1U);
constexpr uint8_t INT_ERRIF = (1U << 5U);
constexpr uint8_t INT_MERRF = (1U << 7U);

/* EFLG bits. */
constexpr uint8_t EFLG_TXBO   = (1U << 5U);
constexpr uint8_t EFLG_RX0OVR = (1U << 6U);
constexpr uint8_t EFLG_RX1OVR = (1U << 7U);

/* RXB0CTRL rollover enable (BUKT = bit 2). */
constexpr uint8_t RXB0CTRL_BUKT = (1U << 2U);

/* TXBnCTRL TXREQ bit (bit 3). */
constexpr uint8_t TXBCTRL_TXREQ = (1U << 3U);

/* READ STATUS response bits for TXREQ of TXB0/1/2 (DS20001801K Figure 12-8). */
constexpr uint8_t STAT_TX0REQ = (1U << 2U);
constexpr uint8_t STAT_TX1REQ = (1U << 4U);
constexpr uint8_t STAT_TX2REQ = (1U << 6U);

/* SIDL / DLC flags. */
constexpr uint8_t SIDL_IDE = (1U << 3U);
constexpr uint8_t SIDL_SRR = (1U << 4U);
constexpr uint8_t DLC_RTR  = (1U << 6U);

/* CFP 29-bit DST field is bits [23:19] (libcsp 1.x csp_if_can.c). */
constexpr uint32_t CFP_DST_SHIFT = 19U;
constexpr uint32_t CFP_DST_MASK_29 = (0x1FUL << CFP_DST_SHIFT);

/* STM32F411 GPIO/RCC/SYSCFG/EXTI minimal register layouts for PC13 & PE3. */
struct stm32f411_rcc_regs_t {
    volatile uint32_t cr;
    volatile uint32_t pllcfgr;
    volatile uint32_t cfgr;
    volatile uint32_t cir;
    volatile uint32_t ahb1rstr;
    volatile uint32_t ahb2rstr;
    volatile uint32_t reserved_18[2];
    volatile uint32_t apb1rstr;
    volatile uint32_t apb2rstr;
    volatile uint32_t reserved_28[2];
    volatile uint32_t ahb1enr;
    volatile uint32_t ahb2enr;
    volatile uint32_t reserved_38[2];
    volatile uint32_t apb1enr;
    volatile uint32_t apb2enr;
};

struct stm32f411_gpio_regs_t {
    volatile uint32_t moder;
    volatile uint32_t otyper;
    volatile uint32_t ospeedr;
    volatile uint32_t pupdr;
    volatile uint32_t idr;
    volatile uint32_t odr;
    volatile uint32_t bsrr;
    volatile uint32_t lckr;
    volatile uint32_t afr[2];
};

struct stm32f411_syscfg_regs_t {
    volatile uint32_t memrmp;
    volatile uint32_t pmc;
    volatile uint32_t exticr[4];
};

struct stm32f411_exti_regs_t {
    volatile uint32_t imr;
    volatile uint32_t emr;
    volatile uint32_t rtsr;
    volatile uint32_t ftsr;
    volatile uint32_t swier;
    volatile uint32_t pr;
};

constexpr uint32_t RCC_APB2ENR_SYSCFGEN = (1UL << 14U);

/* Software RX frame ring buffer (power of two: 32 frames = ~512 bytes). */
constexpr uint16_t RX_RING_CAPACITY = 32U;
constexpr uint16_t RX_RING_MASK = RX_RING_CAPACITY - 1U;
static_assert((RX_RING_CAPACITY & RX_RING_MASK) == 0U,
              "CAN RX ring capacity must be a power of two");

constexpr uint32_t MODE_SWITCH_POLL_LIMIT = 50U;
constexpr rtems_interval TX_SLOT_TIMEOUT_TICKS = 25U;
constexpr uint8_t MAX_IRQ_LOOPS_PER_SERVICE = 16U;

can_frame_t rx_ring[RX_RING_CAPACITY] = {};
uint16_t rx_head = 0U;
uint16_t rx_tail = 0U;

rtems_id notify_task = RTEMS_ID_NONE;
bool driver_initialised = false;
bool link_healthy = false;
bool bus_off_latched = false;

uint32_t diag_flags = 0U;
uint32_t diag_dropped = 0U;
uint8_t last_tec = 0U;
uint8_t last_rec = 0U;
uint8_t last_eflg = 0U;

stm32f411_rcc_regs_t *rcc_regs()
{
    return reinterpret_cast<stm32f411_rcc_regs_t *>(STM32F411_RCC_BASE);
}

stm32f411_gpio_regs_t *gpio_regs(uint32_t port)
{
    return reinterpret_cast<stm32f411_gpio_regs_t *>(
        STM32F411_GPIOA_BASE + port * STM32F411_GPIO_STRIDE);
}

bool spi_reset_cmd()
{
    const uint8_t tx[1] = {CMD_RESET};
    return stm32f411_spi_transfer(SPI_BUS_CAN, tx, nullptr, sizeof(tx));
}

bool spi_read_reg(uint8_t addr, uint8_t *val_out)
{
    const uint8_t tx[3] = {CMD_READ, addr, 0x00U};
    uint8_t rx[3] = {};
    if (!stm32f411_spi_transfer(SPI_BUS_CAN, tx, rx, sizeof(tx))) {
        return false;
    }
    *val_out = rx[2];
    return true;
}

bool spi_read_regs(uint8_t start_addr, uint8_t *buf, size_t len)
{
    if (!buf || len == 0U || len > 16U) {
        return false;
    }
    uint8_t tx[18] = {};
    uint8_t rx[18] = {};
    tx[0] = CMD_READ;
    tx[1] = start_addr;
    if (!stm32f411_spi_transfer(SPI_BUS_CAN, tx, rx, len + 2U)) {
        return false;
    }
    memcpy(buf, &rx[2], len);
    return true;
}

bool spi_write_reg(uint8_t addr, uint8_t val)
{
    const uint8_t tx[3] = {CMD_WRITE, addr, val};
    return stm32f411_spi_transfer(SPI_BUS_CAN, tx, nullptr, sizeof(tx));
}

bool spi_write_regs(uint8_t start_addr, const uint8_t *data, size_t len)
{
    if (!data || len == 0U || len > 16U) {
        return false;
    }
    uint8_t tx[18] = {};
    tx[0] = CMD_WRITE;
    tx[1] = start_addr;
    memcpy(&tx[2], data, len);
    return stm32f411_spi_transfer(SPI_BUS_CAN, tx, nullptr, len + 2U);
}

bool spi_bit_modify(uint8_t addr, uint8_t mask, uint8_t val)
{
    const uint8_t tx[4] = {CMD_BIT_MODIFY, addr, mask, val};
    return stm32f411_spi_transfer(SPI_BUS_CAN, tx, nullptr, sizeof(tx));
}

bool spi_read_status(uint8_t *status_out)
{
    const uint8_t tx[2] = {CMD_READ_STATUS, 0x00U};
    uint8_t rx[2] = {};
    if (!stm32f411_spi_transfer(SPI_BUS_CAN, tx, rx, sizeof(tx))) {
        return false;
    }
    *status_out = rx[1];
    return true;
}

bool set_op_mode(uint8_t reqop)
{
    if (!spi_bit_modify(REG_CANCTRL, CANCTRL_REQOP_MASK, reqop)) {
        return false;
    }

    for (uint32_t i = 0U; i < MODE_SWITCH_POLL_LIMIT; ++i) {
        uint8_t canstat = 0U;
        if (spi_read_reg(REG_CANSTAT, &canstat) &&
            (canstat & CANCTRL_REQOP_MASK) == reqop) {
            return true;
        }
        mcp2515_hw_delay_ms(1U);
    }
    return false;
}

bool write_filter_or_mask(uint8_t base_reg, uint32_t id29, bool is_filter)
{
    uint8_t regs[4] = {};
    mcp2515_encode_ext_id(id29, is_filter, regs);
    return spi_write_regs(base_reg, regs, sizeof(regs));
}

bool configure_chip()
{
    uint8_t cnf1 = 0U;
    uint8_t cnf2 = 0U;
    uint8_t cnf3 = 0U;
    if (!mcp2515_compute_bit_timing(
            MCP2515_FOSC_HZ,
            MCP2515_CAN_BITRATE_BPS,
            &cnf1,
            &cnf2,
            &cnf3)) {
        return false;
    }

    /* Hardware reset pulse (PC13 LOW -> HIGH) + SPI RESET per DS20001801K. */
    mcp2515_hw_set_reset_pin(true);
    mcp2515_hw_delay_ms(2U);
    mcp2515_hw_set_reset_pin(false);
    mcp2515_hw_delay_ms(5U);

    if (!spi_reset_cmd()) {
        return false;
    }
    mcp2515_hw_delay_ms(5U);

    /* Confirm device entered Configuration mode (OPMOD = 100b). */
    uint8_t canstat = 0U;
    if (!spi_read_reg(REG_CANSTAT, &canstat) ||
        (canstat & CANCTRL_REQOP_MASK) != CANCTRL_REQOP_CONFIG) {
        return false;
    }

    /* Program bit timing (CNF3, CNF2, CNF1 are contiguous at 0x28..0x2A). */
    const uint8_t cnf_regs[3] = {cnf3, cnf2, cnf1};
    if (!spi_write_regs(REG_CNF3, cnf_regs, sizeof(cnf_regs))) {
        return false;
    }

    /* Read back CNF1..3 to verify SPI integrity. */
    uint8_t cnf_rb[3] = {};
    if (!spi_read_regs(REG_CNF3, cnf_rb, sizeof(cnf_rb)) ||
        cnf_rb[0] != cnf3 || cnf_rb[1] != cnf2 || cnf_rb[2] != cnf1) {
        return false;
    }

    /*
     * Hardware acceptance filters for CSP/CFP (29-bit extended ID):
     * Mask matches ONLY the 5-bit CFP DST field [23:19].
     * Filters accept unicast ADCS_CSP_ADDRESS and CSP_BROADCAST_ADDRESS.
     */
    const uint32_t unicast_id =
        (static_cast<uint32_t>(ADCS_CSP_ADDRESS) & 0x1FUL) << CFP_DST_SHIFT;
    const uint32_t bcast_id =
        (static_cast<uint32_t>(CSP_BROADCAST_ADDRESS) & 0x1FUL) << CFP_DST_SHIFT;

    if (!write_filter_or_mask(REG_RXM0SIDH, CFP_DST_MASK_29, false) ||
        !write_filter_or_mask(REG_RXM1SIDH, CFP_DST_MASK_29, false) ||
        !write_filter_or_mask(REG_RXF0SIDH, unicast_id, true) ||
        !write_filter_or_mask(REG_RXF1SIDH, bcast_id, true) ||
        !write_filter_or_mask(REG_RXF2SIDH, unicast_id, true) ||
        !write_filter_or_mask(REG_RXF3SIDH, bcast_id, true) ||
        !write_filter_or_mask(REG_RXF4SIDH, unicast_id, true) ||
        !write_filter_or_mask(REG_RXF5SIDH, bcast_id, true)) {
        return false;
    }

    /* RXB0: filters enabled (RXM=00), rollover to RXB1 enabled (BUKT=1). */
    if (!spi_write_reg(REG_RXB0CTRL, RXB0CTRL_BUKT) ||
        !spi_write_reg(REG_RXB1CTRL, 0x00U)) {
        return false;
    }

    /* Clear TX control registers and any pending interrupt/error flags. */
    if (!spi_write_reg(REG_TXB0CTRL, 0x00U) ||
        !spi_write_reg(REG_TXB1CTRL, 0x00U) ||
        !spi_write_reg(REG_TXB2CTRL, 0x00U) ||
        !spi_write_reg(REG_CANINTF, 0x00U) ||
        !spi_write_reg(REG_EFLG, 0x00U)) {
        return false;
    }

    /* Enable RX0, RX1, Error, and Message-Error interrupts on nINT (PE3). */
    const uint8_t inte = INT_RX0IF | INT_RX1IF | INT_ERRIF | INT_MERRF;
    if (!spi_write_reg(REG_CANINTE, inte)) {
        return false;
    }

    /* Enter Normal operating mode (also clears CLKOUT to save EMI/power). */
    if (!spi_write_reg(REG_CANCTRL, CANCTRL_REQOP_NORMAL)) {
        return false;
    }

    return set_op_mode(CANCTRL_REQOP_NORMAL);
}

void push_rx_frame(const can_frame_t &frame)
{
    const uint16_t next_head = static_cast<uint16_t>((rx_head + 1U) & RX_RING_MASK);
    if (next_head == rx_tail) {
        diag_flags |= MCP2515_DIAG_SW_RX_OVERFLOW;
        ++diag_dropped;
        return;
    }
    rx_ring[rx_head] = frame;
    rx_head = next_head;
}

bool read_rx_buffer(uint8_t buf_idx)
{
    /* READ RX BUFFER (0x90 / 0x94) automatically clears RXnIF when CS rises. */
    uint8_t tx[14] = {};
    uint8_t rx[14] = {};
    tx[0] = (buf_idx == 0U) ? CMD_READ_RXB0 : CMD_READ_RXB1;

    if (!stm32f411_spi_transfer(SPI_BUS_CAN, tx, rx, sizeof(tx))) {
        return false;
    }

    can_frame_t frame{};
    bool is_ext = false;
    frame.id = mcp2515_decode_ext_id(&rx[1], &is_ext);
    frame.is_extended = is_ext;
    frame.dlc = static_cast<uint8_t>(rx[5] & 0x0FU);
    if (frame.dlc > CAN_FRAME_MAX_DLC) {
        frame.dlc = CAN_FRAME_MAX_DLC;
    }
    frame.is_rtr = is_ext
        ? ((rx[5] & DLC_RTR) != 0U)
        : ((rx[2] & SIDL_SRR) != 0U);

    if (!frame.is_rtr && frame.dlc > 0U) {
        memcpy(frame.data, &rx[6], frame.dlc);
    }

    push_rx_frame(frame);
    return true;
}

void exti3_isr_handler(void *)
{
    /* Clear EXTI line 3 pending bit (write 1 to clear per RM0383 §10.3.6). */
    stm32f411_exti_regs_t *const exti =
        reinterpret_cast<stm32f411_exti_regs_t *>(STM32F411_EXTI_BASE);
    exti->pr = (1UL << ADCS_CAN_INT_PIN);

    /* Never perform SPI inside ISR: wake tm_tc_task to service MCP2515 safely. */
    if (notify_task != RTEMS_ID_NONE) {
        (void) rtems_event_send(notify_task, OBDH_CAN_RX_EVENT);
    }
}

} // namespace

extern "C" bool mcp2515_compute_bit_timing(
    uint32_t fosc_hz,
    uint32_t bitrate_bps,
    uint8_t *cnf1_out,
    uint8_t *cnf2_out,
    uint8_t *cnf3_out)
{
    if (!cnf1_out || !cnf2_out || !cnf3_out) {
        return false;
    }

    /*
     * DS20001801K Section 5:
     *   TQ = 2 * (BRP + 1) / Fosc
     *   BitTime = (1 + PropSeg + PS1 + PS2) * TQ
     *   CNF1 = ((SJW - 1) << 6) | BRP
     *   CNF2 = BTLMODE(0x80) | ((PS1 - 1) << 3) | (PropSeg - 1)
     *   CNF3 = (PS2 - 1)
     */
    if (fosc_hz == 16000000UL) {
        switch (bitrate_bps) {
            case 1000000UL:
                /* BRP=0, 8 TQ/bit (1+2+3+2), SJW=1, sample point = 75.0%. */
                *cnf1_out = 0x00U;
                *cnf2_out = 0x91U;
                *cnf3_out = 0x01U;
                return true;

            case 500000UL:
                /* BRP=0, 16 TQ/bit (1+5+7+3), SJW=1, sample point = 81.25%. */
                *cnf1_out = 0x00U;
                *cnf2_out = 0xB4U;
                *cnf3_out = 0x02U;
                return true;

            case 250000UL:
                /* BRP=1, 16 TQ/bit (1+5+7+3), SJW=1, sample point = 81.25%. */
                *cnf1_out = 0x01U;
                *cnf2_out = 0xB4U;
                *cnf3_out = 0x02U;
                return true;

            case 125000UL:
                /* BRP=3, 16 TQ/bit (1+5+7+3), SJW=1, sample point = 81.25%. */
                *cnf1_out = 0x03U;
                *cnf2_out = 0xB4U;
                *cnf3_out = 0x02U;
                return true;

            default:
                return false;
        }
    }

    if (fosc_hz == 8000000UL) {
        switch (bitrate_bps) {
            case 500000UL:
                *cnf1_out = 0x00U;
                *cnf2_out = 0x91U;
                *cnf3_out = 0x01U;
                return true;

            case 250000UL:
                *cnf1_out = 0x00U;
                *cnf2_out = 0xB4U;
                *cnf3_out = 0x02U;
                return true;

            case 125000UL:
                *cnf1_out = 0x01U;
                *cnf2_out = 0xB4U;
                *cnf3_out = 0x02U;
                return true;

            default:
                return false;
        }
    }

    return false;
}

extern "C" void mcp2515_encode_ext_id(uint32_t ext_id, bool set_exide, uint8_t regs[4])
{
    if (!regs) {
        return;
    }

    const uint32_t sid = (ext_id >> 18U) & 0x7FFUL;
    const uint32_t eid = ext_id & 0x3FFFFUL;

    regs[0] = static_cast<uint8_t>((sid >> 3U) & 0xFFU);
    regs[1] = static_cast<uint8_t>(
        ((sid & 0x07U) << 5U) |
        (set_exide ? SIDL_IDE : 0U) |
        ((eid >> 16U) & 0x03U));
    regs[2] = static_cast<uint8_t>((eid >> 8U) & 0xFFU);
    regs[3] = static_cast<uint8_t>(eid & 0xFFU);
}

extern "C" uint32_t mcp2515_decode_ext_id(const uint8_t regs[4], bool *is_extended_out)
{
    if (!regs) {
        if (is_extended_out) {
            *is_extended_out = false;
        }
        return 0U;
    }

    const uint32_t sid =
        (static_cast<uint32_t>(regs[0]) << 3U) |
        (static_cast<uint32_t>(regs[1]) >> 5U);
    const bool is_ext = (regs[1] & SIDL_IDE) != 0U;

    if (is_extended_out) {
        *is_extended_out = is_ext;
    }

    if (!is_ext) {
        return sid & 0x7FFUL;
    }

    const uint32_t eid =
        (static_cast<uint32_t>(regs[1] & 0x03U) << 16U) |
        (static_cast<uint32_t>(regs[2]) << 8U) |
        static_cast<uint32_t>(regs[3]);
    return ((sid & 0x7FFUL) << 18U) | eid;
}

extern "C" bool __attribute__((weak)) mcp2515_hw_gpio_irq_init(void (*isr_fn)(void *))
{
    stm32f411_rcc_regs_t *const rcc = rcc_regs();

    /* PC13: MCP2515 active-low RESET push-pull output, idle HIGH. */
    rcc->ahb1enr |= (1UL << ADCS_CAN_RESET_PORT) | (1UL << ADCS_CAN_INT_PORT);
    (void) rcc->ahb1enr;

    stm32f411_gpio_regs_t *const rst_gpio = gpio_regs(ADCS_CAN_RESET_PORT);
    const uint32_t rst_shift2 = ADCS_CAN_RESET_PIN * 2U;
    rst_gpio->bsrr = (1UL << ADCS_CAN_RESET_PIN);
    rst_gpio->otyper &= ~(1UL << ADCS_CAN_RESET_PIN);
    rst_gpio->ospeedr &= ~(0x3UL << rst_shift2);
    rst_gpio->pupdr &= ~(0x3UL << rst_shift2);
    rst_gpio->moder = (rst_gpio->moder & ~(0x3UL << rst_shift2)) | (0x1UL << rst_shift2);

    /* PE3: MCP2515 active-low nINT input with internal pull-up. */
    stm32f411_gpio_regs_t *const int_gpio = gpio_regs(ADCS_CAN_INT_PORT);
    const uint32_t int_shift2 = ADCS_CAN_INT_PIN * 2U;
    int_gpio->moder &= ~(0x3UL << int_shift2);
    int_gpio->pupdr = (int_gpio->pupdr & ~(0x3UL << int_shift2)) | (0x1UL << int_shift2);

    /* Route PE3 -> EXTI3 via SYSCFG_EXTICR1[15:12] = 0100b (Port E). */
    rcc->apb2enr |= RCC_APB2ENR_SYSCFGEN;
    (void) rcc->apb2enr;

    stm32f411_syscfg_regs_t *const syscfg =
        reinterpret_cast<stm32f411_syscfg_regs_t *>(STM32F411_SYSCFG_BASE);
    const uint32_t exti_reg = ADCS_CAN_INT_PIN >> 2U;
    const uint32_t exti_shift = (ADCS_CAN_INT_PIN & 0x3U) * 4U;
    syscfg->exticr[exti_reg] =
        (syscfg->exticr[exti_reg] & ~(0xFUL << exti_shift)) |
        ((ADCS_CAN_INT_PORT & 0xFUL) << exti_shift);

    stm32f411_exti_regs_t *const exti =
        reinterpret_cast<stm32f411_exti_regs_t *>(STM32F411_EXTI_BASE);
    const uint32_t pin_bit = (1UL << ADCS_CAN_INT_PIN);
    exti->rtsr &= ~pin_bit;
    exti->ftsr |= pin_bit; /* Falling edge when nINT drops LOW. */
    exti->pr = pin_bit;

    const rtems_status_code status = rtems_interrupt_handler_install(
        ADCS_CAN_INT_IRQ,
        "MCP2515 EXTI3",
        RTEMS_INTERRUPT_UNIQUE,
        isr_fn,
        nullptr);
    if (status != RTEMS_SUCCESSFUL) {
        return false;
    }

    exti->imr |= pin_bit;
    return true;
}

extern "C" void __attribute__((weak)) mcp2515_hw_set_reset_pin(bool assert_low)
{
    stm32f411_gpio_regs_t *const rst_gpio = gpio_regs(ADCS_CAN_RESET_PORT);
    if (assert_low) {
        rst_gpio->bsrr = (1UL << (ADCS_CAN_RESET_PIN + 16U));
    } else {
        rst_gpio->bsrr = (1UL << ADCS_CAN_RESET_PIN);
    }
}

extern "C" void __attribute__((weak)) mcp2515_hw_delay_ms(uint32_t ms)
{
    (void) rtems_task_wake_after(ms > 0U ? ms : 1U);
}

extern "C" rtems_status_code mcp2515_init(rtems_id target_task)
{
    if (target_task == RTEMS_ID_NONE) {
        return RTEMS_INVALID_ID;
    }

    /* SPI4 on APB2 (76.8 MHz) / 16 = 4.8 MHz (<= 10 MHz MCP2515 limit), Mode 0. */
    if (!stm32f411_spi_init(SPI_BUS_CAN, SPI_MODE_0, SPI_BR_DIV16)) {
        link_healthy = false;
        return RTEMS_IO_ERROR;
    }

    notify_task = target_task;
    rx_head = 0U;
    rx_tail = 0U;
    diag_flags = 0U;
    diag_dropped = 0U;
    last_tec = 0U;
    last_rec = 0U;
    last_eflg = 0U;
    bus_off_latched = false;

    if (!driver_initialised) {
        if (!mcp2515_hw_gpio_irq_init(exti3_isr_handler)) {
            link_healthy = false;
            return RTEMS_IO_ERROR;
        }
    }

    if (!configure_chip()) {
        link_healthy = false;
        return RTEMS_IO_ERROR;
    }

    driver_initialised = true;
    link_healthy = true;
    return RTEMS_SUCCESSFUL;
}

extern "C" void mcp2515_service_interrupts(void)
{
    if (!driver_initialised) {
        return;
    }

    for (uint8_t iter = 0U; iter < MAX_IRQ_LOOPS_PER_SERVICE; ++iter) {
        uint8_t regs[2] = {};
        if (!spi_read_regs(REG_CANINTF, regs, sizeof(regs))) {
            link_healthy = false;
            return;
        }

        const uint8_t intf = regs[0];
        const uint8_t eflg = regs[1];
        last_eflg = eflg;

        const bool has_rx = (intf & (INT_RX0IF | INT_RX1IF)) != 0U;
        const bool has_err = (intf & (INT_ERRIF | INT_MERRF)) != 0U;
        const bool has_ovr = (eflg & (EFLG_RX0OVR | EFLG_RX1OVR)) != 0U;
        const bool is_bus_off = (eflg & EFLG_TXBO) != 0U;

        if (!has_rx && !has_err && !has_ovr && !is_bus_off) {
            break;
        }

        if ((intf & INT_RX0IF) != 0U) {
            (void) read_rx_buffer(0U);
        }
        if ((intf & INT_RX1IF) != 0U) {
            (void) read_rx_buffer(1U);
        }

        if (has_err || has_ovr || is_bus_off) {
            uint8_t err_cnt[2] = {};
            if (spi_read_regs(REG_TEC, err_cnt, sizeof(err_cnt))) {
                last_tec = err_cnt[0];
                last_rec = err_cnt[1];
            }

            diag_flags |= static_cast<uint32_t>(eflg);
            if ((intf & INT_MERRF) != 0U) {
                diag_flags |= MCP2515_DIAG_MERRF;
            }
            if ((eflg & EFLG_RX0OVR) != 0U) {
                ++diag_dropped;
            }
            if ((eflg & EFLG_RX1OVR) != 0U) {
                ++diag_dropped;
            }

            if (has_ovr) {
                (void) spi_bit_modify(REG_EFLG, EFLG_RX0OVR | EFLG_RX1OVR, 0x00U);
            }
            if (has_err) {
                (void) spi_bit_modify(REG_CANINTF, INT_ERRIF | INT_MERRF, 0x00U);
            }

            if (is_bus_off) {
                bus_off_latched = true;
                diag_flags |= MCP2515_DIAG_BUS_RECOVERY;
                /* Clean Bus-Off recovery: full chip reset + reconfigure to Normal mode. */
                if (configure_chip()) {
                    bus_off_latched = false;
                    link_healthy = true;
                } else {
                    link_healthy = false;
                }
                break;
            }
        }
    }
}

extern "C" bool mcp2515_read_frame(can_frame_t *frame_out)
{
    if (!frame_out || !driver_initialised || rx_tail == rx_head) {
        return false;
    }

    *frame_out = rx_ring[rx_tail];
    rx_tail = static_cast<uint16_t>((rx_tail + 1U) & RX_RING_MASK);
    return true;
}

extern "C" bool mcp2515_send_frame(const can_frame_t *frame)
{
    if (!driver_initialised || !frame || frame->dlc > CAN_FRAME_MAX_DLC) {
        return false;
    }

    /* Wait for any of TXB0..TXB2 to become free (bounded timeout). */
    const rtems_interval start = rtems_clock_get_ticks_since_boot();
    int8_t slot = -1;

    while (slot < 0) {
        uint8_t status = 0U;
        if (!spi_read_status(&status)) {
            link_healthy = false;
            return false;
        }

        if ((status & STAT_TX0REQ) == 0U) {
            slot = 0;
        } else if ((status & STAT_TX1REQ) == 0U) {
            slot = 1;
        } else if ((status & STAT_TX2REQ) == 0U) {
            slot = 2;
        } else {
            if ((rtems_clock_get_ticks_since_boot() - start) >= TX_SLOT_TIMEOUT_TICKS) {
                diag_flags |= MCP2515_DIAG_TX_TIMEOUT;
                return false;
            }
            (void) rtems_task_wake_after(1U);
        }
    }

    uint8_t tx[14] = {};
    tx[0] = (slot == 0) ? CMD_LOAD_TXB0 :
            (slot == 1) ? CMD_LOAD_TXB1 : CMD_LOAD_TXB2;

    if (frame->is_extended) {
        mcp2515_encode_ext_id(frame->id, true, &tx[1]);
    } else {
        const uint32_t sid = frame->id & 0x7FFUL;
        tx[1] = static_cast<uint8_t>((sid >> 3U) & 0xFFU);
        tx[2] = static_cast<uint8_t>((sid & 0x07U) << 5U);
        tx[3] = 0U;
        tx[4] = 0U;
    }

    tx[5] = static_cast<uint8_t>((frame->dlc & 0x0FU) | (frame->is_rtr ? DLC_RTR : 0U));
    if (!frame->is_rtr && frame->dlc > 0U) {
        memcpy(&tx[6], frame->data, frame->dlc);
    }

    if (!stm32f411_spi_transfer(SPI_BUS_CAN, tx, nullptr, 6U + frame->dlc)) {
        link_healthy = false;
        return false;
    }

    /* Request-To-Send via dedicated RTS SPI command (avoids TXREQ errata). */
    const uint8_t rts[1] = {
        static_cast<uint8_t>(CMD_RTS_BASE | (1U << static_cast<uint8_t>(slot)))
    };
    if (!stm32f411_spi_transfer(SPI_BUS_CAN, rts, nullptr, sizeof(rts))) {
        link_healthy = false;
        return false;
    }

    /* Clear TXBCTRL_TXREQ check flag? Hardware clears automatically on TX completion. */
    (void) TXBCTRL_TXREQ;
    (void) REG_TXB0CTRL;
    return true;
}

extern "C" void mcp2515_take_diagnostics(mcp2515_diagnostics_t *diag_out)
{
    if (!diag_out) {
        return;
    }

    diag_out->flags = diag_flags;
    diag_out->dropped_frames = diag_dropped;
    diag_out->tec = last_tec;
    diag_out->rec = last_rec;
    diag_out->eflg = last_eflg;

    diag_flags = 0U;
    diag_dropped = 0U;
}

extern "C" bool mcp2515_is_healthy(void)
{
    return driver_initialised && link_healthy && !bus_off_latched;
}

extern "C" bool mcp2515_is_bus_off(void)
{
    return bus_off_latched;
}
