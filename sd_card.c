// CHUNK - 4-voice WAV player for Eurorack
// https://polykit.rocks/chunk
// License: CC BY-NC-SA 4.0, see LICENSE.txt
// SD card driver (SPI) and FatFs disk I/O layer

#include <stdio.h>
#include "sd_card.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "ff.h"  // FatFs lower layer API
#include "diskio.h"  // FatFs disk I/O interface

// SPI configuration for SD card
#define SPI_PORT spi0
#define SPI_BAUDRATE 25000000  // 25 MHz for initialization, can be increased after init
#define SPI_CS_PIN 17   // SPI0 CSn position; driven as a plain GPIO
#define SPI_SCK_PIN 18
#define SPI_MOSI_PIN 19
#define SPI_MISO_PIN 16

// SD card command definitions
#define CMD0    0   // GO_IDLE_STATE
#define CMD8    8   // SEND_IF_COND
#define CMD55   55  // APP_CMD
#define CMD58   58  // READ_OCR
#define ACMD41  41  // SD_SEND_OP_COND
#define CMD17   17  // READ_SINGLE_BLOCK
#define CMD24   24  // WRITE_BLOCK
#define CMD13   13  // SEND_STATUS
#define CMD16   16  // SET_BLOCKLEN (SDSC only)

// Response types
#define R1_IDLE_STATE        0x01
#define R1_ILLEGAL_COMMAND   0x04
#define R1_READY             0x00

static bool sd_card_initialized = false;
static bool sd_block_addr = true;   // SDHC/SDXC: sector numbers; SDSC (CCS = 0): byte addresses

// Helper: SPI transfer (send and receive)
static uint8_t spi_transfer(uint8_t data) {
    uint8_t ret;
    spi_write_read_blocking(SPI_PORT, &data, &ret, 1);
    return ret;
}

// Send command to SD card
static uint8_t sd_send_cmd(uint8_t cmd, uint32_t arg) {
    uint8_t crc = 0xFF;
    
    // Wait for card to be ready
    for (int i = 0; i < 10; i++) {
        if (spi_transfer(0xFF) == 0xFF) break;
    }
    
    // Send command
    spi_transfer(0x40 | cmd);
    spi_transfer((arg >> 24) & 0xFF);
    spi_transfer((arg >> 16) & 0xFF);
    spi_transfer((arg >> 8) & 0xFF);
    spi_transfer(arg & 0xFF);
    
    // Send CRC (dummy for most commands)
    if (cmd == CMD0) crc = 0x95;
    if (cmd == CMD8) crc = 0x87;
    spi_transfer(crc);
    
    // Wait for response (up to 8 bytes)
    uint8_t response;
    for (int i = 0; i < 8; i++) {
        response = spi_transfer(0xFF);
        if ((response & 0x80) == 0) break;
    }
    
    return response;
}

void sd_card_deinit(void) {
    gpio_put(SPI_CS_PIN, 1);
    sd_card_initialized = false;
}

// Initialize SD card
bool sd_card_init(void) {
    if (sd_card_initialized) {
        return true;
    }
    
    // Initialize SPI
    spi_init(SPI_PORT, 400000);  // Start slow for initialization (400 kHz)
    gpio_set_function(SPI_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MOSI_PIN, GPIO_FUNC_SPI);
    gpio_set_function(SPI_MISO_PIN, GPIO_FUNC_SPI);
    gpio_pull_up(SPI_MISO_PIN);  // card DO floats until the card is selected
    
    // Initialize CS pin
    gpio_init(SPI_CS_PIN);
    gpio_set_dir(SPI_CS_PIN, GPIO_OUT);
    gpio_put(SPI_CS_PIN, 1);  // CS high (inactive)
    
    // Send 80+ clock cycles with CS high to wake up card
    gpio_put(SPI_CS_PIN, 1);
    for (int i = 0; i < 10; i++) {
        spi_transfer(0xFF);
    }
    
    // Select card (CS low)
    gpio_put(SPI_CS_PIN, 0);
    
    // Send CMD0 (GO_IDLE_STATE)
    uint8_t response = sd_send_cmd(CMD0, 0);
    if (response != R1_IDLE_STATE) {
        DBG("SD: CMD0 answered 0x%02x (want 0x01; 0xff = no card / no MISO)\n", response);
        gpio_put(SPI_CS_PIN, 1);
        return false;
    }
    
    // Send CMD8 (SEND_IF_COND) - check if card supports 2.7-3.6V
    // SD v2 (every SDHC/SDXC card): R1 = 0x01 + 4-byte R7 echoing 0x1AA. SD v1: illegal command (0x05).
    bool v2 = false;
    response = sd_send_cmd(CMD8, 0x1AA);
    if (response == R1_IDLE_STATE) {
        uint32_t r7 = 0;
        for (int i = 0; i < 4; i++) r7 = (r7 << 8) | spi_transfer(0xFF);
        if ((r7 & 0xFFF) != 0x1AA) {
            DBG("SD: CMD8 echo 0x%08lx, voltage not accepted\n", (unsigned long)r7);
            gpio_put(SPI_CS_PIN, 1);
            return false;
        }
        v2 = true;
    } else if (!(response & R1_ILLEGAL_COMMAND)) {
        DBG("SD: CMD8 answered 0x%02x\n", response);
        gpio_put(SPI_CS_PIN, 1);
        return false;
    }
    
    // Send ACMD41 (SD_SEND_OP_COND) until card is ready
    int timeout = 1000;
    do {
        sd_send_cmd(CMD55, 0);  // APP_CMD
        response = sd_send_cmd(ACMD41, v2 ? 0x40000000 : 0);  // HCS only for v2 cards
        if (--timeout == 0) {
            DBG("SD: ACMD41 timeout, last 0x%02x\n", response);
            gpio_put(SPI_CS_PIN, 1);
            return false;
        }
        sleep_ms(10);
    } while (response != R1_READY);
    
    // Read OCR with CMD58
    sd_send_cmd(CMD58, 0);
    uint32_t ocr = 0;
    for (int i = 0; i < 4; i++) {
        ocr = (ocr << 8) | spi_transfer(0xFF);
    }
    
    // CCS (OCR bit 30): block addressing. v1 and SDSC cards use byte addresses and need a 512-byte block length.
    sd_block_addr = v2 && (ocr & 0x40000000);
    if (!sd_block_addr) sd_send_cmd(CMD16, 512);
    DBG("SD: card ready (%s, OCR 0x%08lx)\n", sd_block_addr ? "SDHC/SDXC" : "SDSC", (unsigned long)ocr);

    // Increase SPI speed after initialization
    spi_set_baudrate(SPI_PORT, SPI_BAUDRATE);
    
    // Deselect card
    gpio_put(SPI_CS_PIN, 1);
    spi_transfer(0xFF);
    
    sd_card_initialized = true;
    return true;
}

// FatFs disk I/O functions
DSTATUS disk_initialize(BYTE pdrv) {
    if (pdrv != 0) return STA_NOINIT;
    if (!sd_card_init()) return STA_NOINIT;
    return 0;
}

DSTATUS disk_status(BYTE pdrv) {
    if (pdrv != 0) return STA_NOINIT;
    if (!sd_card_initialized) return STA_NOINIT;
    return 0;
}

DRESULT disk_read(BYTE pdrv, BYTE* buff, LBA_t sector, UINT count) {
    if (pdrv != 0) return RES_PARERR;
    if (!sd_card_initialized) return RES_NOTRDY;
    
    gpio_put(SPI_CS_PIN, 0);
    
    for (UINT i = 0; i < count; i++) {
        // Send CMD17 (READ_SINGLE_BLOCK)
        uint8_t response = sd_send_cmd(CMD17, sd_block_addr ? sector + i : (sector + i) * 512);
        if (response != R1_READY) {
            gpio_put(SPI_CS_PIN, 1);
            return RES_ERROR;
        }
        
        // Wait for data token (0xFE)
        int timeout = 10000;
        uint8_t token;
        do {
            token = spi_transfer(0xFF);
            if (--timeout == 0) {
                gpio_put(SPI_CS_PIN, 1);
                return RES_ERROR;
            }
        } while (token != 0xFE);
        
        // Read 512 bytes
        for (int j = 0; j < 512; j++) {
            buff[i * 512 + j] = spi_transfer(0xFF);
        }
        
        // Read CRC (2 bytes, ignore)
        spi_transfer(0xFF);
        spi_transfer(0xFF);
    }
    
    gpio_put(SPI_CS_PIN, 1);
    spi_transfer(0xFF);
    
    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE* buff, LBA_t sector, UINT count) {
    if (pdrv != 0) return RES_PARERR;
    if (!sd_card_initialized) return RES_NOTRDY;
    
    gpio_put(SPI_CS_PIN, 0);
    
    for (UINT i = 0; i < count; i++) {
        // Send CMD24 (WRITE_BLOCK)
        uint8_t response = sd_send_cmd(CMD24, sd_block_addr ? sector + i : (sector + i) * 512);
        if (response != R1_READY) {
            gpio_put(SPI_CS_PIN, 1);
            return RES_ERROR;
        }
        
        // Send data token
        spi_transfer(0xFE);
        
        // Write 512 bytes
        for (int j = 0; j < 512; j++) {
            spi_transfer(buff[i * 512 + j]);
        }
        
        // Send dummy CRC
        spi_transfer(0xFF);
        spi_transfer(0xFF);
        
        // Wait for data response token
        uint8_t data_response = spi_transfer(0xFF);
        if ((data_response & 0x1F) != 0x05) {
            gpio_put(SPI_CS_PIN, 1);
            return RES_ERROR;
        }
        
        // Wait for write to complete
        while (spi_transfer(0xFF) == 0x00);
    }
    
    gpio_put(SPI_CS_PIN, 1);
    spi_transfer(0xFF);
    
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void* buff) {
    if (pdrv != 0) return RES_PARERR;
    if (!sd_card_initialized) return RES_NOTRDY;
    
    switch (cmd) {
        case CTRL_SYNC:
            gpio_put(SPI_CS_PIN, 0);
            while (spi_transfer(0xFF) == 0x00);
            gpio_put(SPI_CS_PIN, 1);
            spi_transfer(0xFF);
            return RES_OK;
            
        case GET_SECTOR_COUNT: {
            // For SDHC/SDXC, use fixed sector size
            // This is a simplified version - you may need to read CSD register for exact size
            *(LBA_t*)buff = 2097152;  // 1GB card default (adjust as needed)
            return RES_OK;
        }
        
        case GET_SECTOR_SIZE:
            *(WORD*)buff = 512;
            return RES_OK;
            
        case GET_BLOCK_SIZE:
            *(DWORD*)buff = 1;
            return RES_OK;
            
        default:
            return RES_PARERR;
    }
}

// FatFS time function - returns current time in FAT timestamp format
// Since Pico doesn't have RTC, returns a fixed timestamp
// Format: bit31:25 = Year from 1980, bit24:21 = Month, bit20:16 = Day,
//         bit15:11 = Hour, bit10:5 = Minute, bit4:0 = Second/2
DWORD get_fattime(void) {
    // Return a fixed timestamp: 2025-01-01 00:00:00
    // Year: 2025 - 1980 = 45
    // Month: 1, Day: 1, Hour: 0, Minute: 0, Second: 0
    return ((DWORD)(45) << 25) |  // Year from 1980
           ((DWORD)(1) << 21) |   // Month (1-12)
           ((DWORD)(1) << 16) |   // Day (1-31)
           ((DWORD)(0) << 11) |   // Hour (0-23)
           ((DWORD)(0) << 5) |    // Minute (0-59)
           ((DWORD)(0));          // Second/2 (0-29)
}

