#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_check.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_task_wdt.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"

#include "esp_spiffs.h"

// ----------------- User config -----------------
#define I2C_SDA_GPIO        41
#define I2C_SCL_GPIO        42
#define I2C_FREQ_HZ         400000

#define SAMPLE_DELAY_MS     10
#define FLUSH_EVERY_N       200

// Dump trigger pin: short GPIO4 to GND during reset/power-on to dump
#define DUMP_GPIO           4

static const char *TAG = "LSM6DSO";

// Paths
#define LOG_PATH            "/spiffs/imu_log.csv"
#define BACKUP_PATH         "/spiffs/imu_log_last.csv"

// ----------------- LSM6DSO registers -----------------
#define REG_WHO_AM_I        0x0F
#define WHO_AM_I_LSM6DSO    0x6C

#define REG_CTRL1_XL        0x10
#define REG_CTRL2_G         0x11
#define REG_CTRL3_C         0x12

#define REG_OUTX_L_G        0x12
#define REG_OUTX_L_XL       0x28

#define CTRL1_XL_104HZ_2G   0x40
#define CTRL2_G_104HZ_245D  0x40

#define ACC_G_PER_LSB       0.000061f
#define GYRO_DPS_PER_LSB    0.00875f

static i2c_master_bus_handle_t g_bus = NULL;
static i2c_master_dev_handle_t g_dev = NULL;
static uint8_t g_imu_addr = 0;

// ----------------- GPIO dump trigger -----------------
static void dump_gpio_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << DUMP_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
}

static bool dump_requested(void)
{
    return gpio_get_level(DUMP_GPIO) == 0; // LOW = dump
}

// ----------------- SPIFFS -----------------
static esp_err_t spiffs_init(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/spiffs",
        .partition_label = NULL,
        .max_files = 5,
        .format_if_mount_failed = true,
    };

    ESP_RETURN_ON_ERROR(esp_vfs_spiffs_register(&conf), TAG, "SPIFFS register failed");

    size_t total = 0, used = 0;
    ESP_RETURN_ON_ERROR(esp_spiffs_info(NULL, &total, &used), TAG, "spiffs_info failed");

    ESP_LOGI(TAG, "SPIFFS mounted: total=%u bytes, used=%u bytes",
             (unsigned)total, (unsigned)used);

    return ESP_OK;
}

// ----------------- CSV dump (safe) -----------------
// Returns true only if dump finished with no read errors.
static bool dump_file_csv_clean_block(const char *path)
{
    FILE *rf = fopen(path, "r");
    if (!rf) {
        ESP_LOGE(TAG, "Failed to open %s", path);
        return false;
    }

    // Silence logs during the CSV so nothing sneaks into the data
    esp_log_level_set("*", ESP_LOG_NONE);

    // Stop task watchdog so a long print can't trigger it
    (void)esp_task_wdt_deinit();

    // Make stdout unbuffered for immediate output
    setvbuf(stdout, NULL, _IONBF, 0);

    printf("CSV_BEGIN %s\n", path);

    char line[256];
    int line_count = 0;
    bool ok = true;

    while (fgets(line, sizeof(line), rf)) {
        // Skip comment lines like "# session_start..."
        if (line[0] == '#') continue;

        fputs(line, stdout);

        // Yield occasionally so UART/USB stays happy
        line_count++;
        if ((line_count % 50) == 0) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }

    if (ferror(rf)) {
        ok = false; // a read error happened
    }

    printf("\nCSV_END %s\n", path);

    fclose(rf);

    // Bring logs back (after the CSV)
    esp_log_level_set("*", ESP_LOG_INFO);

    return ok;
}

// Move log to backup only after a successful dump.
// This is safer than delete: you still have the file if you need it.
static void archive_log_after_dump(void)
{
    // Remove previous backup if it exists, so rename can succeed
    remove(BACKUP_PATH);

    if (rename(LOG_PATH, BACKUP_PATH) == 0) {
        ESP_LOGW(TAG, "Archived %s -> %s", LOG_PATH, BACKUP_PATH);
    } else {
        // If rename fails for some reason, do NOT delete the original.
        ESP_LOGE(TAG, "Archive failed (rename). Keeping original: %s", LOG_PATH);
    }
}

// ----------------- I2C -----------------
static esp_err_t i2c_init_bus(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &g_bus), TAG, "i2c_new_master_bus failed");
    return ESP_OK;
}

static esp_err_t i2c_add_device(uint8_t addr)
{
    i2c_device_config_t dev_cfg = {
        .device_address = addr,
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    if (g_dev) {
        i2c_master_bus_rm_device(g_dev);
        g_dev = NULL;
    }

    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(g_bus, &dev_cfg, &g_dev),
                        TAG, "add_device failed");
    return ESP_OK;
}

static esp_err_t i2c_write_u8(uint8_t reg, uint8_t val)
{
    uint8_t data[2] = { reg, val };
    return i2c_master_transmit(g_dev, data, sizeof(data), pdMS_TO_TICKS(100));
}

static esp_err_t i2c_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(g_dev, &reg, 1, buf, len, pdMS_TO_TICKS(100));
}

static esp_err_t i2c_read_u8(uint8_t reg, uint8_t *val)
{
    return i2c_read(reg, val, 1);
}

// ----------------- IMU detection -----------------
static uint8_t find_lsm6dso_addr(void)
{
    const uint8_t candidates[] = { 0x6A, 0x6B };

    for (int i = 0; i < 2; i++) {
        uint8_t addr = candidates[i];
        if (i2c_add_device(addr) != ESP_OK) continue;

        uint8_t who = 0;
        if (i2c_read_u8(REG_WHO_AM_I, &who) == ESP_OK) {
            ESP_LOGI(TAG, "Candidate 0x%02X WHO_AM_I=0x%02X", addr, who);
            if (who == WHO_AM_I_LSM6DSO) return addr;
        }
    }
    return 0;
}

static esp_err_t lsm6dso_init(void)
{
    ESP_RETURN_ON_ERROR(i2c_write_u8(REG_CTRL3_C, 0x44), TAG, "CTRL3_C failed");
    ESP_RETURN_ON_ERROR(i2c_write_u8(REG_CTRL1_XL, 0x40), TAG, "CTRL1_XL failed");
    ESP_RETURN_ON_ERROR(i2c_write_u8(REG_CTRL2_G,  0x40), TAG, "CTRL2_G failed");

    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t who = 0;
    ESP_RETURN_ON_ERROR(i2c_read_u8(REG_WHO_AM_I, &who), TAG, "WHO_AM_I read failed");
    if (who != WHO_AM_I_LSM6DSO) {
        ESP_LOGE(TAG, "Unexpected WHO_AM_I: 0x%02X", who);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "LSM6DSO initialized at 0x%02X", g_imu_addr);
    return ESP_OK;
}

static esp_err_t lsm6dso_read_ag(float *ax, float *ay, float *az,
                                 float *gx, float *gy, float *gz)
{
    uint8_t graw[6] = {0};
    uint8_t araw[6] = {0};

    ESP_RETURN_ON_ERROR(i2c_read(REG_OUTX_L_G, graw, 6), TAG, "gyro read");
    ESP_RETURN_ON_ERROR(i2c_read(REG_OUTX_L_XL, araw, 6), TAG, "accel read");

    int16_t gx_i = (int16_t)((graw[1] << 8) | graw[0]);
    int16_t gy_i = (int16_t)((graw[3] << 8) | graw[2]);
    int16_t gz_i = (int16_t)((graw[5] << 8) | graw[4]);

    int16_t ax_i = (int16_t)((araw[1] << 8) | araw[0]);
    int16_t ay_i = (int16_t)((araw[3] << 8) | araw[2]);
    int16_t az_i = (int16_t)((araw[5] << 8) | araw[4]);

    *gx = (float)gx_i * GYRO_DPS_PER_LSB;
    *gy = (float)gy_i * GYRO_DPS_PER_LSB;
    *gz = (float)gz_i * GYRO_DPS_PER_LSB;

    *ax = (float)ax_i * ACC_G_PER_LSB;
    *ay = (float)ay_i * ACC_G_PER_LSB;
    *az = (float)az_i * ACC_G_PER_LSB;

    return ESP_OK;
}

// ----------------- app_main -----------------
void app_main(void)
{
    dump_gpio_init();
    ESP_ERROR_CHECK(spiffs_init());

    // If GPIO4 is low at boot -> dump and stop
    if (dump_requested()) {
        ESP_LOGW(TAG, "GPIO4 LOW -> dumping CSV");

        bool ok = dump_file_csv_clean_block(LOG_PATH);

        if (ok) {
            ESP_LOGW(TAG, "Dump finished OK -> archiving log");
            archive_log_after_dump();
            ESP_LOGW(TAG, "Done. Reset without GPIO4 to start a NEW recording.");
        } else {
            ESP_LOGE(TAG, "Dump had an error -> NOT clearing/archiving. Keeping original.");
        }

        while (1) vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // Normal logging mode
    ESP_ERROR_CHECK(i2c_init_bus());

    g_imu_addr = find_lsm6dso_addr();
    if (g_imu_addr == 0) {
        ESP_LOGE(TAG, "LSM6DSO not found at 0x6A/0x6B.");
        return;
    }

    ESP_ERROR_CHECK(i2c_add_device(g_imu_addr));
    ESP_ERROR_CHECK(lsm6dso_init());

    // Append so it will create if missing; since we archive after dump,
    // LOG_PATH won't exist and you'll start fresh automatically.
    FILE *f = fopen(LOG_PATH, "a");
    if (!f) {
        ESP_LOGE(TAG, "Failed to open %s for append", LOG_PATH);
        return;
    }

    uint32_t start_ms = (uint32_t)esp_log_timestamp();
    fprintf(f, "\n# session_start_ms=%" PRIu32 "\n", start_ms);
    fprintf(f, "t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps\n");
    fflush(f);

    ESP_LOGI(TAG, "Logging forever. To dump: short GPIO4 to GND and press RESET.");

    uint32_t count = 0;

    while (1) {
        float ax, ay, az, gx, gy, gz;

        if (lsm6dso_read_ag(&ax, &ay, &az, &gx, &gy, &gz) == ESP_OK) {
            uint32_t t_ms = (uint32_t)esp_log_timestamp();

            fprintf(f, "%" PRIu32 ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                    t_ms, ax, ay, az, gx, gy, gz);

            count++;
            if ((count % FLUSH_EVERY_N) == 0) {
                fflush(f);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
    }
}
