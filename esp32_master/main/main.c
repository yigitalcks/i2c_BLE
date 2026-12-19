#include <stdlib.h>
#include <stdio.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"


#define SCL_IO_PIN CONFIG_I2C_MASTER_SCL
#define SDA_IO_PIN CONFIG_I2C_MASTER_SDA
#define MASTER_FREQUENCY CONFIG_I2C_MASTER_FREQUENCY
#define SLAVE_ADDRESS_TEMPERATURE 0x55

#define MPU6050_ADDR 0x68            // MPU6050 I2C address
#define MPU6050_PWR_MGMT_1 0x6B      // Power management register
#define MPU6050_ACCEL_XOUT_H 0x3B    // First accelerometer data register (ACCEL_XOUT_H)

#define WINDOW_SIZE 3

static const char *TAG = "i2c_ble";

typedef struct {
    int16_t acc_x;
    int16_t acc_y;
    int16_t acc_z;

    //int16_t gyro_x;
    //int16_t gyro_y;
    //int16_t gyro_z;
} Mpu6050;

typedef struct {
    uint16_t temperature;
    Mpu6050 imu;
} Board_package;

// Context for the sensor read task
typedef struct {
    i2c_master_dev_handle_t dev_handle_temperature;
    i2c_master_dev_handle_t dev_handle_imu;
    QueueHandle_t rawDataQueue;
} SensorContext;

// Context for the filter task
typedef struct {
    QueueHandle_t filteredDataQueue;
    QueueHandle_t rawDataQueue;
} FilterContext;


static int compare_u16(const void *a, const void *b) {
    uint16_t x = *(const uint16_t*)a;
    uint16_t y = *(const uint16_t*)b;
    return (x > y) - (x < y);
}

void debug_i2c(Board_package board) {
    printf("Temperature: %hu\n", board.temperature);
    printf("IMU:\n\tacc_x = %d\n\tacc_y = %d\n\tacc_z = %d\n", board.imu.acc_x, board.imu.acc_y, board.imu.acc_z);
}


//////////////////////////////////////////////////
// I2C slave devices: init and read
//////////////////////////////////////////////////

/**
 * @brief Wakes up the MPU6050 (it starts in sleep mode).
 */
void mpu_init(SensorContext* ctx) {
    uint8_t reg_data[] = {MPU6050_PWR_MGMT_1, 0x00};

    ESP_ERROR_CHECK(i2c_master_transmit(ctx->dev_handle_imu, reg_data, sizeof(reg_data), -1));
}

/**
 * @brief Reads the I2C slaves (Arduino and MPU6050) and sends the data to rawDataQueue.
 */
void read_sensor_data(void* pvParameters) {
    SensorContext* s_context = (SensorContext*) pvParameters;

    uint8_t reg_addr = MPU6050_ACCEL_XOUT_H;
    while(1) {
        uint8_t temperature_buffer[2] = {0};
        uint8_t imu_buffer[6] = {0}; // acc_x, acc_y, acc_z = 6 bytes

        // Read temperature (Arduino)
        esp_err_t err = i2c_master_receive(s_context->dev_handle_temperature, temperature_buffer, sizeof(temperature_buffer), 1000);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Temperature read failed: %s", esp_err_to_name(err));
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }
        uint16_t temperature = temperature_buffer[0] << 8 | temperature_buffer[1];

        // Read accelerometer (MPU6050: acc_x, acc_y, acc_z)
        err = i2c_master_transmit_receive(s_context->dev_handle_imu, &reg_addr, 1, imu_buffer, sizeof(imu_buffer), 1000);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "IMU read failed: %s", esp_err_to_name(err));
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }

        int16_t acc_x = (int16_t)((imu_buffer[0] << 8) | imu_buffer[1]);
        int16_t acc_y = (int16_t)((imu_buffer[2] << 8) | imu_buffer[3]);
        int16_t acc_z = (int16_t)((imu_buffer[4] << 8) | imu_buffer[5]);

        // Pack the readings into the struct
        Board_package board = {
            .temperature = temperature,
            .imu = {
                .acc_x = acc_x,
                .acc_y = acc_y,
                .acc_z = acc_z
            }
        };

        xQueueSend(s_context->rawDataQueue, &board, portMAX_DELAY);

        // Sampling period
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}

//////////////////////////////////////////////////
// Filtering
//////////////////////////////////////////////////

/**
 * @brief Returns the median of the temperature values in the window.
 */
int temperature_median(uint16_t window[3]) {
    uint16_t temperature[] = {window[0], window[1], window[2]};
    qsort(temperature, sizeof(temperature) / sizeof(uint16_t), sizeof(uint16_t), compare_u16);
    return temperature[1];
}

/**
 * @brief Takes samples from rawDataQueue, applies a median filter to the temperature
 *        over a sliding window and sends the result to filteredDataQueue.
 *        IMU values are passed through unfiltered.
 */
void filter_data(void* pvParameters) {
    FilterContext* f_context = (FilterContext*) pvParameters;

    Board_package window[WINDOW_SIZE] = {0};
    Board_package rawData = {0};
    Board_package filteredData = {0};
    uint32_t count = 0;

    while (1) {
        if (xQueueReceive(f_context->rawDataQueue, &rawData, portMAX_DELAY) == pdTRUE) {
            window[count % WINDOW_SIZE] = rawData;
            count++;

            // Wait until the window is full
            if (count < WINDOW_SIZE) {
                continue;
            }

            uint16_t temperature_window[WINDOW_SIZE] = {window[0].temperature, window[1].temperature, window[2].temperature};
            filteredData.imu = rawData.imu;
            filteredData.temperature = temperature_median(temperature_window);

            xQueueSend(f_context->filteredDataQueue, &filteredData, portMAX_DELAY);
            debug_i2c(filteredData);
        }
    }
}


void app_main(void)
{
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = -1,
        .scl_io_num = SCL_IO_PIN,
        .sda_io_num = SDA_IO_PIN,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false
    };

    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &bus_handle));

    // I2C slave: Arduino
    i2c_device_config_t dev_cfg_temperature = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = SLAVE_ADDRESS_TEMPERATURE,
        .scl_speed_hz = MASTER_FREQUENCY
    };

    static i2c_master_dev_handle_t dev_handle_temperature;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg_temperature, &dev_handle_temperature));

    // I2C slave: MPU6050
    i2c_device_config_t dev_cfg_imu = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = MASTER_FREQUENCY
    };

    static i2c_master_dev_handle_t dev_handle_imu;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_cfg_imu, &dev_handle_imu));

    // Queues
    static QueueHandle_t rawDataQueue;
    static QueueHandle_t filteredDataQueue;

    rawDataQueue = xQueueCreate(10, sizeof(Board_package));
    filteredDataQueue = xQueueCreate(10, sizeof(Board_package));

    static SensorContext s_context = {0};
    s_context.dev_handle_temperature = dev_handle_temperature;
    s_context.dev_handle_imu = dev_handle_imu;
    s_context.rawDataQueue = rawDataQueue;

    static FilterContext f_context = {0};
    f_context.filteredDataQueue = filteredDataQueue;
    f_context.rawDataQueue = rawDataQueue;

    mpu_init(&s_context);


    xTaskCreate(read_sensor_data, "get_sensor_data", 4096, (void*) &s_context, tskIDLE_PRIORITY, NULL);
    xTaskCreate(filter_data, "filter_data", 4096, (void*) &f_context, tskIDLE_PRIORITY, NULL);
    // TODO: create the BLE broadcast task
}

