#include "bsp/board_outputs.h"
#include "bsp/qspi_flash.h"
#include "main.h"

#include <string.h>

#define IMAGE_MAGIC 0x31514347U /* GCQ1 */
#define IMAGE_OFFSET 0x00780000U
#define IMAGE_SLOT_SIZE 0x0007F000U /* 保留末尾 4 KiB 扇区。 */
#define APP_BASE D1_AXISRAM_BASE
#define APP_STACK_TOP 0x24080000U
#define APP_MAX_IMAGE_SIZE (320U * 1024U)

typedef struct
{
    uint32_t magic;
    uint32_t size;
    uint32_t crc32;
    uint32_t reserved;
} image_header_t;

_Static_assert(sizeof(image_header_t) == 16U, "镜像头必须为 16 字节");
_Static_assert(APP_MAX_IMAGE_SIZE + sizeof(image_header_t) <= IMAGE_SLOT_SIZE,
               "QSPI 镜像分区过小");
_Static_assert(IMAGE_OFFSET + IMAGE_SLOT_SIZE <= QSPI_FLASH_SIZE_BYTES,
               "QSPI 镜像分区超出容量");

/* SWD 可读取诊断状态，镜像出错时保留现场。 */
typedef enum
{
    BOOT_STARTING = 1,
    BOOT_QSPI_ERROR,
    BOOT_BAD_HEADER,
    BOOT_READ_ERROR,
    BOOT_BAD_CRC,
    BOOT_BAD_VECTOR,
    BOOT_JUMPING,
    BOOT_SLOT_READ,
    BOOT_WRITE_ERROR,
    BOOT_VERIFY_ERROR,
    BOOT_SLOT_WRITTEN
} boot_status_t;

volatile boot_status_t boot_status;

static uint32_t image_crc32(const uint8_t *bytes, size_t length)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; i++)
    {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8U; bit++)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

static bool header_is_valid(const image_header_t *header)
{
    return header->magic == IMAGE_MAGIC && header->reserved == 0U &&
           header->size >= 1024U && header->size <= APP_MAX_IMAGE_SIZE;
}

static bool vector_is_valid(const uint32_t *vectors, uint32_t size)
{
    return vectors[0] == APP_STACK_TOP && (vectors[1] & 1U) != 0U &&
           vectors[1] >= APP_BASE && vectors[1] < APP_BASE + size;
}

#if defined(RESCUE_BOOT_SWD_STAGING)
/* 调试版在 D2 SRAM 运行，允许 SWD 用 AXI SRAM 作为分区读写缓冲。 */
#define SWD_REQUEST (*(volatile uint32_t *)0x3001FFF0U)
#define SWD_READ_SLOT 0x51535052U
#define SWD_WRITE_SLOT 0x51535057U

static boot_status_t install_image(const uint8_t *staging)
{
    image_header_t header;
    memcpy(&header, staging, sizeof(header));
    if (!header_is_valid(&header))
    {
        return BOOT_BAD_HEADER;
    }
    const uint8_t *image = staging + sizeof(header);
    if (image_crc32(image, header.size) != header.crc32)
    {
        return BOOT_BAD_CRC;
    }
    if (!vector_is_valid((const uint32_t *)image, header.size))
    {
        return BOOT_BAD_VECTOR;
    }

    const uint32_t length = sizeof(header) + header.size;
    /* 擦除时使旧头先失效。镜像回读一致后再写入新头。 */
    for (uint32_t offset = 0U; offset < length; offset += QSPI_FLASH_SECTOR_SIZE)
    {
        if (!qspi_flash_erase_sector(IMAGE_OFFSET + offset))
        {
            return BOOT_WRITE_ERROR;
        }
    }
    uint8_t check[QSPI_FLASH_PAGE_SIZE];
    for (uint32_t offset = sizeof(header); offset < length;)
    {
        uint32_t count = QSPI_FLASH_PAGE_SIZE - offset % QSPI_FLASH_PAGE_SIZE;
        if (count > length - offset)
        {
            count = length - offset;
        }
        const uint32_t address = IMAGE_OFFSET + offset;
        if (!qspi_flash_write_page(address, staging + offset, count))
        {
            return BOOT_WRITE_ERROR;
        }
        if (!qspi_flash_read(address, check, count) || memcmp(check, staging + offset, count) != 0)
        {
            return BOOT_VERIFY_ERROR;
        }
        offset += count;
    }
    if (!qspi_flash_write_page(IMAGE_OFFSET, staging, sizeof(header)))
    {
        return BOOT_WRITE_ERROR;
    }
    if (!qspi_flash_read(IMAGE_OFFSET, check, sizeof(header)) ||
        memcmp(check, staging, sizeof(header)) != 0)
    {
        return BOOT_VERIFY_ERROR;
    }
    return BOOT_SLOT_WRITTEN;
}
#endif

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* 修改 MSP 后直接跳到应用 Reset_Handler，保持启动前的 Thread 模式。 */
__attribute__((naked, noreturn))
static void branch_to_app(uint32_t stack __attribute__((unused)),
                          uint32_t reset __attribute__((unused)))
{
    __asm volatile(
        "movs r2, #0\n"
        "msr control, r2\n"
        "msr msp, r0\n"
        "isb\n"
        "cpsie i\n"
        "bx r1\n");
}

__attribute__((noreturn))
static void wait_with_outputs_off(boot_status_t result)
{
    boot_status = result;
    for (;;)
    {
        __WFI();
    }
}

int main(void)
{
    board_outputs_disable();
    boot_status = BOOT_STARTING;
    if (HAL_Init() != HAL_OK || !qspi_flash_init())
    {
        wait_with_outputs_off(BOOT_QSPI_ERROR);
    }

    uint8_t *const app = (uint8_t *)APP_BASE;
#if defined(RESCUE_BOOT_SWD_STAGING)
    const uint32_t request = SWD_REQUEST;
    SWD_REQUEST = 0U;
    if (request == SWD_READ_SLOT)
    {
        const bool ok = qspi_flash_read(IMAGE_OFFSET, app, IMAGE_SLOT_SIZE);
        wait_with_outputs_off(ok ? BOOT_SLOT_READ : BOOT_READ_ERROR);
    }
    if (request == SWD_WRITE_SLOT)
    {
        wait_with_outputs_off(install_image(app));
    }
#endif

    image_header_t header;
    if (!qspi_flash_read(IMAGE_OFFSET, (uint8_t *)&header, sizeof(header)))
    {
        wait_with_outputs_off(BOOT_READ_ERROR);
    }
    if (!header_is_valid(&header))
    {
        wait_with_outputs_off(BOOT_BAD_HEADER);
    }
    if (!qspi_flash_read(IMAGE_OFFSET + sizeof(header), app, header.size))
    {
        wait_with_outputs_off(BOOT_READ_ERROR);
    }
    if (image_crc32(app, header.size) != header.crc32)
    {
        wait_with_outputs_off(BOOT_BAD_CRC);
    }
    const uint32_t *const vectors = (const uint32_t *)app;
    if (!vector_is_valid(vectors, header.size))
    {
        wait_with_outputs_off(BOOT_BAD_VECTOR);
    }

    /* 引导只启动 SysTick。先清掉待处理中断，再启用应用向量表。 */
    __disable_irq();
    SysTick->CTRL = 0U;
    SysTick->VAL = 0U;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    SCB_InvalidateICache();
    SCB->VTOR = APP_BASE;
    boot_status = BOOT_JUMPING;
    __DSB();
    __ISB();
    branch_to_app(vectors[0], vectors[1]);
}
