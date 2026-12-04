#ifndef ROBOT_QSPI_FLASH_H
#define ROBOT_QSPI_FLASH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define QSPI_FLASH_SIZE_BYTES (8UL * 1024UL * 1024UL)
#define QSPI_FLASH_SECTOR_SIZE 4096U
#define QSPI_FLASH_PAGE_SIZE 256U

typedef struct
{
    bool ready;
    bool quad_enabled;
    uint8_t jedec_id[3];
    uint32_t capacity_bytes;
} qspi_flash_status_t;

/* 初始化 Bank1 QUADSPI（PB2/PB6/PD11/PD12/PD13/PE2），识别 W25Q64 并使能 QE 位。 */
bool qspi_flash_init(void);
/* 读取最近一次初始化状态快照，不主动发起总线传输。 */
void qspi_flash_get_status(qspi_flash_status_t *status);
/* 四线快速读取（0xEB），支持任意合法偏移与长度。 */
bool qspi_flash_read(uint32_t address, uint8_t *buffer, size_t length);
/* 擦除 4 KB 扇区（0x20），地址须按 4096 字节对齐。 */
bool qspi_flash_erase_sector(uint32_t address);
/* 四线页编程（0x32），单次写入 1..256 字节且不得跨 256 字节页边界。 */
bool qspi_flash_write_page(uint32_t address, const uint8_t *data, size_t length);

#endif
