## I2C_BLE
ESP32 acts as an I2C master and reads data from two slaves: an MPU6050 (accelerometer) and an Arduino that simulates a temperature sensor. The readings are passed through FreeRTOS queues and filtered (median filter for temperature). Sending the data over BLE is planned.

### Structure
- `esp32_master/` - ESP-IDF project (I2C master, sensor read task, filter task)
- `arduino/i2c_slave/` - Arduino sketch that answers with a fake temperature value (address `0x55`)

### Flowchart
![Scheme](borda.drawio.png)

### MPU6050 Registers
![Reset register](0x6B.webp)
![Acc registers](0x3B.webp)

### I2C Addresses
| Device | Address |
|---|---|
| MPU6050 | `0x68` |
| Arduino (fake temperature) | `0x55` |

### Wiring
All devices share the same bus (SDA, SCL, GND). Defaults, changeable in `menuconfig`: SDA = GPIO21, SCL = GPIO22, 100 kHz. Internal pull-ups are disabled in the code, so external pull-ups are needed. The ESP32 is 3.3 V and the Arduino is 5 V, so use a level shifter on SDA/SCL.

### Other Useful MPU6050 Registers
| Register | Name | Note |
|---|---|---|
| `0x1C` | ACCEL_CONFIG | Range select: 2g / 4g / 8g / 16g (2g = 16384 LSB/g) |
| `0x75` | WHO_AM_I | Returns `0x68` |
