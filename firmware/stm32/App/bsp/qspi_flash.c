#include "qspi_flash.h"

#include "main.h"

#define W25Q_CMD_WRITE_SR1 0x01U
#define W25Q_CMD_READ_SR1 0x05U
#define W25Q_CMD_WRITE_ENABLE 0x06U
#define W25Q_CMD_SECTOR_ERASE_4K 0x20U
#define W25Q_CMD_WRITE_SR2 0x31U
#define W25Q_CMD_QUAD_PAGE_PROGRAM 0x32U
#define W25Q_CMD_READ_SR2 0x35U
#define W25Q_CMD_ENABLE_RESET 0x66U
#define W25Q_CMD_RESET_DEVICE 0x99U
#define W25Q_CMD_READ_JEDEC_ID 0x9FU
#define W25Q_CMD_FAST_READ_QUAD_IO 0xEBU
#define W25Q_CMD_EXIT_QPI 0xFFU

#define QSPI_SR1_WIP_MASK 0x01U
#define QSPI_SR2_QE_MASK 0x02U
#define QSPI_MFR_PUYA 0x85U
#define QSPI_MFR_GIGADEVICE 0xC8U
#define QSPI_MFR_WINBOND 0xEFU
#define QSPI_CAP_64MBIT 0x17U

/* HCLK3 = 240 MHz，分频 3+1 得 60 MHz QSPI 时钟，兼顾带宽与 PB6 底板走线裕量。 */
#define QSPI_CLK_PRESCALER 3U
/* 容量 2^(22+1) = 8 MB；片选高电平保持 4 周期（约 66.7 ns > tSHSL2 50 ns）。 */
#define QSPI_FLASH_SIZE_POW 22U
#define QSPI_CS_HIGH_CYCLES 3U
#define QSPI_CMD_TIMEOUT_MS 100U
#define QSPI_WRITE_SR_TIMEOUT_MS 200U
#define QSPI_PAGE_PROG_TIMEOUT_MS 50U
#define QSPI_SECTOR_ERASE_TIMEOUT_MS 500U

static qspi_flash_status_t flash_state;

static void store_status(const qspi_flash_status_t *next)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    flash_state = *next;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

static bool wait_flag(uint32_t mask, bool want_set, uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();
    while (((QUADSPI->SR & mask) != 0U) != want_set)
    {
        if (HAL_GetTick() - start > timeout_ms)
        {
            return false;
        }
    }
    return true;
}

static void abort_qspi(void)
{
    QUADSPI->CR |= QUADSPI_CR_ABORT;
    (void)wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS);
    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
}

static bool send_cmd_only(uint8_t cmd, uint32_t imode)
{
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF | QUADSPI_FCR_CSMF | QUADSPI_FCR_CTOF;
    QUADSPI->CCR = (0UL << QUADSPI_CCR_FMODE_Pos) |
                   (imode << QUADSPI_CCR_IMODE_Pos) |
                   (uint32_t)cmd;
    if (!wait_flag(QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    return true;
}

static bool read_reg(uint8_t cmd, uint8_t *buf, uint32_t len)
{
    if (len == 0U || !wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        if (len != 0U)
        {
            abort_qspi();
        }
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = len - 1U;
    QUADSPI->CCR = (1UL << QUADSPI_CCR_FMODE_Pos) |
                   (1UL << QUADSPI_CCR_DMODE_Pos) |
                   (1UL << QUADSPI_CCR_IMODE_Pos) |
                   (uint32_t)cmd;

    volatile uint8_t *const dr_byte = (volatile uint8_t *)&QUADSPI->DR;
    for (uint32_t i = 0U; i < len; i++)
    {
        if (!wait_flag(QUADSPI_SR_FTF | QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
        {
            abort_qspi();
            return false;
        }
        buf[i] = *dr_byte;
    }
    if (!wait_flag(QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    return true;
}

static bool write_reg(uint8_t cmd, const uint8_t *buf, uint32_t len)
{
    if (len == 0U || !wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        if (len != 0U)
        {
            abort_qspi();
        }
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = len - 1U;
    QUADSPI->CCR = (0UL << QUADSPI_CCR_FMODE_Pos) |
                   (1UL << QUADSPI_CCR_DMODE_Pos) |
                   (1UL << QUADSPI_CCR_IMODE_Pos) |
                   (uint32_t)cmd;

    volatile uint8_t *const dr_byte = (volatile uint8_t *)&QUADSPI->DR;
    for (uint32_t i = 0U; i < len; i++)
    {
        if (!wait_flag(QUADSPI_SR_FTF, true, QSPI_CMD_TIMEOUT_MS))
        {
            abort_qspi();
            return false;
        }
        *dr_byte = buf[i];
    }
    if (!wait_flag(QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    return true;
}

static bool wait_write_complete(uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();
    uint8_t sr1 = QSPI_SR1_WIP_MASK;
    while ((sr1 & QSPI_SR1_WIP_MASK) != 0U)
    {
        if (!read_reg(W25Q_CMD_READ_SR1, &sr1, 1U))
        {
            return false;
        }
        if ((sr1 & QSPI_SR1_WIP_MASK) == 0U)
        {
            return true;
        }
        if (HAL_GetTick() - start > timeout_ms)
        {
            return false;
        }
    }
    return true;
}

static void init_gpio(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* PB2: QUADSPI_CLK (AF9) */
    gpio.Pin = QSPI_CLK_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_QUADSPI;
    HAL_GPIO_Init(QSPI_CLK_GPIO_Port, &gpio);

    /* PB6: QUADSPI_BK1_NCS (AF10)，使能内部上拉抵消底板 U3 内部下拉。 */
    gpio.Pin = QSPI_BK1_NCS_Pin;
    gpio.Pull = GPIO_PULLUP;
    gpio.Alternate = GPIO_AF10_QUADSPI;
    HAL_GPIO_Init(QSPI_BK1_NCS_GPIO_Port, &gpio);

    /* PD11/PD12/PD13: QUADSPI_BK1_IO0/IO1/IO3 (AF9) */
    gpio.Pin = QSPI_BK1_IO0_Pin | QSPI_BK1_IO1_Pin | QSPI_BK1_IO3_Pin;
    gpio.Pull = GPIO_NOPULL;
    gpio.Alternate = GPIO_AF9_QUADSPI;
    HAL_GPIO_Init(GPIOD, &gpio);

    /* PE2: QUADSPI_BK1_IO2 (AF9) */
    gpio.Pin = QSPI_BK1_IO2_Pin;
    gpio.Pull = GPIO_NOPULL;
    gpio.Alternate = GPIO_AF9_QUADSPI;
    HAL_GPIO_Init(QSPI_BK1_IO2_GPIO_Port, &gpio);
    if (primask == 0U)
    {
        __enable_irq();
    }
}

static bool ensure_quad_enable(void)
{
    uint8_t sr2 = 0U;
    if (!read_reg(W25Q_CMD_READ_SR2, &sr2, 1U))
    {
        return false;
    }
    if ((sr2 & QSPI_SR2_QE_MASK) != 0U)
    {
        return true;
    }

    const uint8_t next_sr2 = (uint8_t)(sr2 | QSPI_SR2_QE_MASK);
    if (!send_cmd_only(W25Q_CMD_WRITE_ENABLE, 1U) ||
        !write_reg(W25Q_CMD_WRITE_SR2, &next_sr2, 1U) ||
        !wait_write_complete(QSPI_WRITE_SR_TIMEOUT_MS) ||
        !read_reg(W25Q_CMD_READ_SR2, &sr2, 1U))
    {
        return false;
    }
    if ((sr2 & QSPI_SR2_QE_MASK) != 0U)
    {
        return true;
    }

    /* 兼容仅支持 0x01 双字节写 SR1+SR2 的早期型号。 */
    uint8_t sr1 = 0U;
    if (!read_reg(W25Q_CMD_READ_SR1, &sr1, 1U))
    {
        return false;
    }
    const uint8_t pair[2] = {sr1, next_sr2};
    if (!send_cmd_only(W25Q_CMD_WRITE_ENABLE, 1U) ||
        !write_reg(W25Q_CMD_WRITE_SR1, pair, 2U) ||
        !wait_write_complete(QSPI_WRITE_SR_TIMEOUT_MS) ||
        !read_reg(W25Q_CMD_READ_SR2, &sr2, 1U))
    {
        return false;
    }
    return (sr2 & QSPI_SR2_QE_MASK) != 0U;
}

static bool manufacturer_supported(uint8_t manufacturer_id)
{
    return manufacturer_id == QSPI_MFR_WINBOND ||
           manufacturer_id == QSPI_MFR_PUYA ||
           manufacturer_id == QSPI_MFR_GIGADEVICE;
}

bool qspi_flash_init(void)
{
    qspi_flash_status_t next = {0};
    store_status(&next);

    /* QSPI 内核时钟使用 HCLK3（240 MHz），先复位外设以清理残留状态。 */
    MODIFY_REG(RCC->D1CCIPR, RCC_D1CCIPR_QSPISEL, 0U);
    __HAL_RCC_QSPI_CLK_ENABLE();
    __HAL_RCC_QSPI_FORCE_RESET();
    __HAL_RCC_QSPI_RELEASE_RESET();

    init_gpio();

    QUADSPI->CR = (QSPI_CLK_PRESCALER << QUADSPI_CR_PRESCALER_Pos) |
                  QUADSPI_CR_SSHIFT;
    QUADSPI->DCR = (QSPI_FLASH_SIZE_POW << QUADSPI_DCR_FSIZE_Pos) |
                   (QSPI_CS_HIGH_CYCLES << QUADSPI_DCR_CSHT_Pos);
    QUADSPI->CR |= QUADSPI_CR_EN;

    /* 退出可能残留的 QPI/连续读模式并复位芯片，回到标准命令态。 */
    if (!send_cmd_only(W25Q_CMD_EXIT_QPI, 3U) ||
        !send_cmd_only(W25Q_CMD_ENABLE_RESET, 3U) ||
        !send_cmd_only(W25Q_CMD_RESET_DEVICE, 3U) ||
        !send_cmd_only(W25Q_CMD_ENABLE_RESET, 1U) ||
        !send_cmd_only(W25Q_CMD_RESET_DEVICE, 1U))
    {
        return false;
    }
    HAL_Delay(1U);

    if (!read_reg(W25Q_CMD_READ_JEDEC_ID, next.jedec_id, 3U))
    {
        return false;
    }
    if (!manufacturer_supported(next.jedec_id[0]) || next.jedec_id[2] != QSPI_CAP_64MBIT)
    {
        store_status(&next);
        return false;
    }
    next.capacity_bytes = QSPI_FLASH_SIZE_BYTES;
    next.quad_enabled = ensure_quad_enable();
    next.ready = next.quad_enabled;
    store_status(&next);
    if (!next.ready)
    {
        return false;
    }
    /* 只读验证一次 4 线 0xEB 读通道，确保 IO0..IO3 全部畅通。 */
    uint8_t probe[4] = {0};
    if (!qspi_flash_read(0U, probe, sizeof(probe)))
    {
        next.ready = false;
        store_status(&next);
        return false;
    }
    return true;
}

void qspi_flash_get_status(qspi_flash_status_t *status)
{
    if (status == NULL)
    {
        return;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *status = flash_state;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

bool qspi_flash_read(uint32_t address, uint8_t *buffer, size_t length)
{
    qspi_flash_status_t status;
    qspi_flash_get_status(&status);
    if (!status.ready || buffer == NULL || length == 0U ||
        address >= QSPI_FLASH_SIZE_BYTES || length > (size_t)(QSPI_FLASH_SIZE_BYTES - address))
    {
        return false;
    }
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = (uint32_t)(length - 1U);
    QUADSPI->ABR = 0xFFU;
    QUADSPI->CCR = (1UL << QUADSPI_CCR_FMODE_Pos) |
                   (3UL << QUADSPI_CCR_DMODE_Pos) |
                   (4UL << QUADSPI_CCR_DCYC_Pos) |
                   (0UL << QUADSPI_CCR_ABSIZE_Pos) |
                   (3UL << QUADSPI_CCR_ABMODE_Pos) |
                   (2UL << QUADSPI_CCR_ADSIZE_Pos) |
                   (3UL << QUADSPI_CCR_ADMODE_Pos) |
                   (1UL << QUADSPI_CCR_IMODE_Pos) |
                   W25Q_CMD_FAST_READ_QUAD_IO;
    /* ADMODE 非零时，写 AR 启动本次间接读传输。 */
    QUADSPI->AR = address;

    volatile uint8_t *const dr_byte = (volatile uint8_t *)&QUADSPI->DR;
    for (size_t i = 0U; i < length; i++)
    {
        if (!wait_flag(QUADSPI_SR_FTF | QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
        {
            abort_qspi();
            return false;
        }
        buffer[i] = *dr_byte;
    }
    if (!wait_flag(QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    return true;
}

bool qspi_flash_erase_sector(uint32_t address)
{
    qspi_flash_status_t status;
    qspi_flash_get_status(&status);
    if (!status.ready || (address & (QSPI_FLASH_SECTOR_SIZE - 1U)) != 0U ||
        address >= QSPI_FLASH_SIZE_BYTES)
    {
        return false;
    }
    if (!send_cmd_only(W25Q_CMD_WRITE_ENABLE, 1U) ||
        !wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->CCR = (0UL << QUADSPI_CCR_FMODE_Pos) |
                   (2UL << QUADSPI_CCR_ADSIZE_Pos) |
                   (1UL << QUADSPI_CCR_ADMODE_Pos) |
                   (1UL << QUADSPI_CCR_IMODE_Pos) |
                   W25Q_CMD_SECTOR_ERASE_4K;
    QUADSPI->AR = address;

    if (!wait_flag(QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    return wait_write_complete(QSPI_SECTOR_ERASE_TIMEOUT_MS);
}

bool qspi_flash_write_page(uint32_t address, const uint8_t *data, size_t length)
{
    qspi_flash_status_t status;
    qspi_flash_get_status(&status);
    if (!status.ready || data == NULL || length == 0U || length > QSPI_FLASH_PAGE_SIZE ||
        address >= QSPI_FLASH_SIZE_BYTES ||
        ((address & (QSPI_FLASH_PAGE_SIZE - 1U)) + length) > QSPI_FLASH_PAGE_SIZE)
    {
        return false;
    }
    if (!send_cmd_only(W25Q_CMD_WRITE_ENABLE, 1U) ||
        !wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }

    QUADSPI->FCR = QUADSPI_FCR_CTCF | QUADSPI_FCR_CTEF;
    QUADSPI->DLR = (uint32_t)(length - 1U);
    QUADSPI->CCR = (0UL << QUADSPI_CCR_FMODE_Pos) |
                   (3UL << QUADSPI_CCR_DMODE_Pos) |
                   (2UL << QUADSPI_CCR_ADSIZE_Pos) |
                   (1UL << QUADSPI_CCR_ADMODE_Pos) |
                   (1UL << QUADSPI_CCR_IMODE_Pos) |
                   W25Q_CMD_QUAD_PAGE_PROGRAM;
    QUADSPI->AR = address;

    volatile uint8_t *const dr_byte = (volatile uint8_t *)&QUADSPI->DR;
    for (size_t i = 0U; i < length; i++)
    {
        if (!wait_flag(QUADSPI_SR_FTF, true, QSPI_CMD_TIMEOUT_MS))
        {
            abort_qspi();
            return false;
        }
        *dr_byte = data[i];
    }
    if (!wait_flag(QUADSPI_SR_TCF, true, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (!wait_flag(QUADSPI_SR_BUSY, false, QSPI_CMD_TIMEOUT_MS))
    {
        abort_qspi();
        return false;
    }
    return wait_write_complete(QSPI_PAGE_PROG_TIMEOUT_MS);
}
