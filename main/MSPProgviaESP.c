#include "driver/uart.h" //
#include "driver/gpio.h" //
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "esp_log.h" //
#include "freertos/FreeRTOS.h" //
#include "freertos/task.h"//
#include <string.h> //
#include <stdlib.h> //
#include <stdio.h> //
#include <inttypes.h>
#include "esp_rom_sys.h"
#include <ctype.h> //
#include "esp_sleep.h" //

#define MSP_UART_NUM  UART_NUM_1
#define TXD_PIN   20
#define RXD_PIN   21
#define MSP_TEST_PIN  7
#define MSP_RST_PIN   6
#define BUF_SIZE      2048

//Expected results, all packets should be similar to RX (8 bytes): 00 80 02 00 3B 00 60 C4 If any packet is RX (8 bytes): 00 80 02 00 3B ->(01)<- 60 C4 or RX Timeout - transfer unsuccessful

#define BSL_MAX_DATA 240 //240(max), 192, 128, 64, 32, 16

static const char *TAG = "Dans PROGRAM MSP";

static const char fw[] =
    #include "MSPNodeGen3Final.c.txt" // Enclose firmware in : R"TXT(***firmware_here***)TXT";
;


/* Manual UART1 mapping */
static void uart_init_manual(void)
{
    uart_config_t cfg = {
        .baud_rate  = 9600,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_EVEN,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,   
    };

    ESP_ERROR_CHECK(uart_param_config(MSP_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_driver_install(MSP_UART_NUM, BUF_SIZE, 0, 0, NULL, 0));

    gpio_reset_pin(TXD_PIN);
    gpio_reset_pin(RXD_PIN);
    gpio_set_direction(TXD_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(RXD_PIN, GPIO_MODE_INPUT);
    gpio_pullup_en(RXD_PIN);

    gpio_reset_pin(MSP_TEST_PIN);
    gpio_reset_pin(MSP_RST_PIN);
    gpio_set_direction(MSP_TEST_PIN, GPIO_MODE_OUTPUT);
    gpio_set_direction(MSP_RST_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(MSP_RST_PIN, 1);

    esp_rom_gpio_connect_out_signal(TXD_PIN, U1TXD_OUT_IDX, false, false);
    esp_rom_gpio_connect_in_signal(RXD_PIN, U1RXD_IN_IDX, false);

    ESP_LOGI(TAG, "UART1 manually mapped: TX=%d RX=%d", TXD_PIN, RXD_PIN);
}

/* MSP430 BSL entry pulse */
static void msp_enter_bsl(void)
{
    const int d = 26; // ms per step
  
    gpio_set_level(MSP_RST_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(d));

    gpio_set_level(MSP_TEST_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(d));

    gpio_set_level(MSP_TEST_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(d));

    gpio_set_level(MSP_TEST_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(d));

    gpio_set_level(MSP_RST_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(d));
    gpio_set_level(MSP_TEST_PIN, 0);

    ESP_LOGI(TAG, "BSL entry sequence complete (FR2433 spec)");
}

/* MSP430 BSL RESET */
static void msp_reset(void)
{
    const int d = 26; // ms per step

    gpio_set_level(MSP_RST_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(d));
    gpio_set_level(MSP_RST_PIN, 1);


    ESP_LOGI(TAG, "RESET MSP Complete");
}

static esp_err_t bsl_get_version(void)
{
const uint8_t tx[] = {0x80, 0x01, 0x00, 0x19, 0xE8, 0x62,0xFF}; // Get Version command (CRC=0x62E8)
    uint8_t buf[64];
    int n;

    ESP_LOGI(TAG, "Sending Get Version (CRC=0x62E8)");
    uart_flush_input(MSP_UART_NUM);
    uart_write_bytes(MSP_UART_NUM, (const char *)tx, sizeof(tx));
    uart_wait_tx_done(MSP_UART_NUM, pdMS_TO_TICKS(50));

    // Optional 1-byte ACK (can be missing)
    uint8_t ack = 0xFF;
    uart_read_bytes(MSP_UART_NUM, &ack, 1, pdMS_TO_TICKS(100));

    // Read full response
    n = uart_read_bytes(MSP_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(100));
    if (n <= 0) {
        ESP_LOGE(TAG, "GetVersion: no response");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "BSL raw response (%d bytes):", n);
    for (int i = 0; i < n; i++)
        ESP_LOGI(TAG, " 0x%02X", buf[i]);

    // Search for 0x80 header
    int i = 0;
    while (i < n && buf[i] != 0x80) i++;
    if (i + 4 >= n) {
        ESP_LOGE(TAG, "GetVersion: no 0x80 header found");
        return ESP_FAIL;
    }

    uint8_t cmd = buf[i + 3];

    // Standard 0x19 Get Version frame
    if (cmd == 0x19 && i + 7 < n) {
        uint8_t ci  = buf[i + 4];
        uint8_t api = buf[i + 5];
        uint8_t pi  = buf[i + 6];
        ESP_LOGI(TAG, "Vendor:[TI] CI:[%02X] API:[%02X] PI:[%02X]", ci, api, pi);
        return ESP_OK;
    }

    // 0x3A “Message to Host” format (contains same 3 bytes)
    if (cmd == 0x3B && i + 7 < n) {
        uint8_t ci  = buf[i + 5];
        uint8_t api = buf[i + 6];
        uint8_t pi  = buf[i + 7];
        ESP_LOGI(TAG, "Vendor:[TI] CI:[%02X] API:[%02X] PI:[%02X]", ci, api, pi);

        printf("\n-\n");
        printf("BSL Version Information\n");
        printf(" Vendor : Texas Instruments\n");
        printf(" CI     : 0x%02X\n", ci);
        printf(" API    : 0x%02X\n", api);
        printf(" PI     : 0x%02X\n", pi);
        printf("-\n\n");
        return ESP_OK;
    }
    if (cmd == 0x3A && i + 7 < n) {
        uint8_t ci  = buf[i + 5];
        uint8_t api = buf[i + 6];
        uint8_t pi  = buf[i + 7];
        ESP_LOGI(TAG, "Vendor:[TI] CI:[%02X] API:[%02X] PI:[%02X]", ci, api, pi);

        printf("\n-\n");
        printf("BSL Version Information\n");
        printf(" Vendor : Texas Instruments\n");
        printf(" CI     : 0x%02X\n", ci);
        printf(" API    : 0x%02X\n", api);
        printf(" PI     : 0x%02X\n", pi);
        printf("-\n\n");
        return ESP_OK;
    }

    ESP_LOGW(TAG, "GetVersion: unexpected cmd=0x%02X", cmd);
    return ESP_FAIL;
}

static esp_err_t bsl_mass_erase(void)
{
    const uint8_t pkt[] = {0x80, 0x01, 0x00, 0x15, 0x64, 0xA3};
    uint8_t rx[64];
    int n;
    uint8_t ack = 0xFF;

    ESP_LOGI(TAG, "Sending Mass Erase command (6 bytes)");
    uart_flush_input(MSP_UART_NUM);
    uart_write_bytes(MSP_UART_NUM, (const char *)pkt, sizeof(pkt));
    uart_wait_tx_done(MSP_UART_NUM, pdMS_TO_TICKS(50));

    // Wait for ACK (0x52 or 0x00 both valid)
    if (uart_read_bytes(MSP_UART_NUM, &ack, 1, pdMS_TO_TICKS(100)) != 1) {
        ESP_LOGE(TAG, "No ACK to Mass Erase");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Mass Erase ACK=0x%02X (Command accepted)", ack);
    vTaskDelay(pdMS_TO_TICKS(100));  // typical FR2433 erase time

    // Send dummy to trigger ISR for delayed message
    uint8_t dummy = 0x00;
    uart_write_bytes(MSP_UART_NUM, (const char *)&dummy, 1);
    uart_wait_tx_done(MSP_UART_NUM, pdMS_TO_TICKS(10));

    n = uart_read_bytes(MSP_UART_NUM, rx, sizeof(rx), pdMS_TO_TICKS(100));
    if (n <= 0) {
        ESP_LOGE(TAG, "GetVersion: no response");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "BSL raw response (%d bytes):", n);
    for (int i = 0; i < n; i++)
        ESP_LOGI(TAG, " 0x%02X", rx[i]);

    if (n >= 7 && rx[0] == 0x80 && rx[3] == 0x3B && rx[4] == 0x00) {
        ESP_LOGI(TAG, "Mass Erase successful (BSL message=0x00)");
        return ESP_OK;
    }

    ESP_LOGW(TAG, "Mass Erase: no success message (n=%d)", n);
    for (int i = 0; i < n; i++)
        ESP_LOGI(TAG, " 0x%02X", rx[i]);

    if (n == 1 && rx[0] == 0x51) {
        ESP_LOGW(TAG, "Mass Erase ended with 0x51 (state reset) — treating as success");
        return ESP_OK;
    }

    return ESP_FAIL;
}

static esp_err_t bsl_send_password_default(void)
{
    uint8_t rx[64];
    uint8_t ack = 0xFF;
    bool unlocked = false;
    int tries = 0;

    while (!unlocked && tries < 3)
    {
        tries++;
        ESP_LOGI(TAG, "[%d] Sending RX_PASSWORD (CRC=0xE69E)", tries);

        // Known-good RX_PASSWORD (all 0xFF) packet for FR2433
        const uint8_t pkt[] = {
            0x80, 0x21, 0x00, 0x11,
            // 32 bytes of 0xFF
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
            0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
            0x9E, 0xE6  // CRC (LSB, MSB)
        };

        uart_flush(MSP_UART_NUM);
        for (int i = 0; i < sizeof(pkt); i++) {
            uart_write_bytes(MSP_UART_NUM, (const char *)&pkt[i], 1);
            esp_rom_delay_us(400);
        }
        uart_wait_tx_done(MSP_UART_NUM, pdMS_TO_TICKS(50));
        vTaskDelay(pdMS_TO_TICKS(3));

        // Read ACK
        if (uart_read_bytes(MSP_UART_NUM, &ack, 1, pdMS_TO_TICKS(100)) != 1) {
            ESP_LOGW(TAG, "No ACK to RX_PASSWORD, retrying...");
            continue;
        }
        ESP_LOGI(TAG, "RX_PASSWORD ACK=0x%02X", ack);

        // Read message frame (80 02 00 3B <msg> CRC)
        int n = uart_read_bytes(MSP_UART_NUM, rx, sizeof(rx), pdMS_TO_TICKS(100));
        if (n > 0) {
            ESP_LOGI(TAG, "Received %d bytes:", n);
            for (int i = 0; i < n; i++) {
                printf("%02X ", rx[i]);
            }
            printf("\n");

            if (n >= 7 && rx[0] == 0x80 && rx[3] == 0x3B) {
                
                uint8_t msg = rx[4];
                ESP_LOGI(TAG, "BSL message=0x%02X (%s)",
                        msg, msg==0x00?"Success":
                            msg==0x04?"Locked":
                            msg==0x05?"Password Error":"Other");

                if (msg == 0x00) {
                    unlocked = true;
                    ESP_LOGI(TAG, "BSL unlocked successfully.");
                    break;
                } else if (msg == 0x05 || msg == 0x04) {
                    ESP_LOGW(TAG, "BSL still locked; waiting for auto mass erase...");
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }

            } else {
                ESP_LOGW(TAG, "Unexpected message or header (n=%d)", n);
            }
        } else {
            ESP_LOGW(TAG, "No response received (n=%d)", n);
        }
    }

    if (unlocked) {
        return ESP_OK;
    } else {
        ESP_LOGE(TAG, "Failed to unlock after %d tries.", tries);
        return ESP_FAIL;
    }
}

static uint16_t bsl_crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc; // Return 16-bit CRC (MSB: high byte, LSB: low byte)
}

//  helper for visualising and counting the data 
static void dump_and_count_bytes(const uint8_t *buf, size_t len)
{
    printf("BYTE COUNT = %zu\n", len);
    printf("DATA BYTES →\n");
    for (size_t i = 0; i < len; ++i) {
        printf("%02X ", buf[i]);
        if ((i + 1) % 16 == 0) printf("\n");
    }
    if (len % 16) printf("\n");
}

static void bsl_send_block_once(uint32_t addr, const uint8_t *data, size_t len)
{
    //  Address bytes 
    uint8_t AL = (uint8_t)(addr & 0xFF);
    uint8_t AH = (uint8_t)((addr >> 8) & 0xFF);

    //  NUM = data length, even-aligned 
    uint8_t NUM = len; // must be even

    //  Payload = AL + AH + NUM + data 
    uint16_t payload_len = 3 + NUM;

    //  Frame length 
    size_t frame_len = 1 + 2 + 1 + payload_len + 2;
    uint8_t *frame = malloc(frame_len);
    if (!frame) return;

    size_t pos = 0;

    //  Header 
    frame[pos++] = 0x80;                        // Header
    frame[pos++] = (uint8_t)((payload_len +1) & 0xFF);
    frame[pos++] = (uint8_t)(payload_len >> 8);
    frame[pos++] = 0x10;                        // CMD

    //  Payload 
    frame[pos++] = AL;
    frame[pos++] = AH;
    frame[pos++] = NUM;
    memcpy(&frame[pos], data, len);
    pos += len;
           
    //  Debug Compute CRC (exclude padding) 
    //printf("\nLength sent to bsl_crc16_ccitt_false() = %u\n", (unsigned)(pos - 3));
    uint16_t crc = bsl_crc16_ccitt_false(&frame[3], pos - 3);
    
    //  Add CRC 
    frame[pos++] = (uint8_t)(crc & 0xFF);
    frame[pos++] = (uint8_t)(crc >> 8);

    //  Transmit 
    uart_flush_input(MSP_UART_NUM);
    uart_write_bytes(MSP_UART_NUM, (const char*)frame, pos);
    uart_wait_tx_done(MSP_UART_NUM, pdMS_TO_TICKS(100));

    uint8_t rx[32];
    int n = uart_read_bytes(MSP_UART_NUM, rx, sizeof(rx), pdMS_TO_TICKS(100));
    if (n > 0) {
        printf("RX (%d bytes): ", n);
        for (int i = 0; i < n; ++i) printf("%02X ", rx[i]);
        printf("\n");
        
    } else {
        printf("RX timeout\n");
    }
    //vTaskDelay(pdMS_TO_TICKS(20));  // 20 ms safety margin
    free(frame);
}

static void bsl_send_block(uint32_t addr, const uint8_t *data, size_t len)
{
    while (len > 0) {

        size_t  chunk = len;

        bsl_send_block_once(addr, data, chunk);

        addr += chunk;
        data += chunk;
        len  -= chunk;
    }
}

static size_t pad_block_if_needed(uint32_t addr, uint8_t *data, size_t len, size_t max_len)
{

    // Don't pad if already full
    if (len >= max_len) {
        return len;
    }

    // Pad to next multiple of 16
    size_t pad = len % 16;
    if (pad > 0) {
        pad = 16 - pad;
        if (len + pad <= max_len) {
            memset(&data[len], 0xFF, pad);
            len += pad;
        }
    }
    return len;
}

static void bsl_upload_txt_firmware(FILE *fw_file)
{
    char line[BSL_MAX_DATA]; 
    uint8_t data[BSL_MAX_DATA];
    size_t len = 0;
    uint32_t addr = 0;

    ESP_LOGI(TAG, "Starting TI-TXT upload (debug mode)");

    while (fgets(line, sizeof(line), fw_file)) {
        char *p = line;
        while (isspace((unsigned char)*p)) p++;
        if (*p == '\0') continue;

        //  End marker 
       if (*p == 'q' || *p == 'Q') {
            if (len > 0) {
                len = pad_block_if_needed(addr, data, len, sizeof(data));
                ESP_LOGI(TAG, "\n\nCALL bsl_send_block @EOF addr=0x%06lX len=%zu",
                        (unsigned long)addr, len);
                
                dump_and_count_bytes(data, len);
                bsl_send_block(addr, data, len);
            }
            len = 0;
            memset(data, 0, sizeof(data));  // <— add this line
            ESP_LOGI(TAG, "End of TI-TXT reached.");
            break;
        }

        //  New address marker 
        if (*p == '@') {
            if (len > 0) {
                len = pad_block_if_needed(addr, data, len, sizeof(data));
                ESP_LOGI(TAG, "\n\nCALL bsl_send_block @ADDR-CHANGE addr=0x%06lX len=%zu",
                         (unsigned long)addr, len);
                
                dump_and_count_bytes(data, len);
                bsl_send_block(addr, data, len);
                len = 0;
            }

            addr = (uint32_t)strtol(p + 1, NULL, 16);
            if (addr & 1) {
                ESP_LOGW(TAG, "Realigning odd address 0x%06lX → 0x%06lX",
                         (unsigned long)addr, (unsigned long)(addr & ~1U));
                addr &= ~1U;
            }
            ESP_LOGI(TAG, "Set address to 0x%06lX", (unsigned long)addr);
            continue;
        }

        //  Parse data bytes 
        while (*p) {
            while (isspace((unsigned char)*p)) p++;
            if (!isxdigit((unsigned char)p[0]) || !isxdigit((unsigned char)p[1])) break;

            char b2[3] = { p[0], p[1], 0 };
            data[len++] = (uint8_t)strtol(b2, NULL, 16);
            p += 2;

            // Flush when buffer nearly full
            if (len >= sizeof(data)) {
                if (addr & 1) addr &= ~1U;
                len = pad_block_if_needed(addr, data, len, sizeof(data));
                ESP_LOGI(TAG, "\n\nCALL bsl_send_block @BUF-FULL addr=0x%06lX len=%zu",
                         (unsigned long)addr, len);
                
                dump_and_count_bytes(data, len);
                bsl_send_block(addr, data, len);
                addr += (len & ~1U);
                len = 0;
            }
        }
    }

    //  Flush remainder 
    if (len > 0) {
        if (addr & 1) addr &= ~1U;
        len = pad_block_if_needed(addr, data, len, sizeof(data));
        ESP_LOGI(TAG, "\n\nCALL bsl_send_block @REMAINDER addr=0x%06lX len=%zu",
                 (unsigned long)addr, len);
        
        dump_and_count_bytes(data, len);
        bsl_send_block(addr, data, len);
    }

    ESP_LOGI(TAG, "Firmware upload complete.");
}

void app_main(void)
{
    
    uart_init_manual();

    ESP_LOGI(TAG, "Entering BSL...");
    msp_enter_bsl();                      // Enters BSL Mode

    bsl_send_password_default();
    bsl_get_version();
    vTaskDelay(pdMS_TO_TICKS(200));
    
    ESP_LOGI(TAG, "Performing mass erase...");
    bsl_mass_erase();                     // will trigger 0x52 -> 3B 00
    vTaskDelay(pdMS_TO_TICKS(200));
    
    ESP_LOGI(TAG, "Uploading firmware...");
    
    // Wrap the embedded string in an in-memory FILE stream
    FILE *fw_file = fmemopen((void*)fw, strlen(fw), "r");
    if (!fw_file) {
        ESP_LOGE(TAG, "Failed to open in-memory firmware stream");
        return;
    }

    bsl_upload_txt_firmware(fw_file);  //Upload Firmware also pads file as required.
    msp_reset(); //resets the board, and runs the MSP program
    ESP_LOGI(TAG, "MSP Reset - ready to use.");

}
