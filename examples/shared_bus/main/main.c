/*
 * Sharing one I2C bus between i2cdev and a component that talks to the bus by
 * itself.
 *
 * Many ESP-IDF components do not use i2cdev: they take an `i2c_master_bus_handle_t`
 * and create their own devices on it (esp_lcd panels are the best known example,
 * but also sensors ported from other projects). i2cdev creates the bus itself and
 * keeps it private, so such a component cannot guess the handle: it has to be
 * asked for with i2cdev_get_shared_handle().
 *
 * The sequence is:
 *
 *   1. i2cdev_init();
 *   2. describe a device and perform at least one operation on it - the bus is
 *      created lazily, on the first operation on the port;
 *   3. i2cdev_get_shared_handle(port, &bus) - now the handle is available;
 *   4. hand the handle to the other component;
 *   5. remove the other component's devices and only then call i2cdev_done():
 *      the bus is deleted with it, and i2cdev does not know about devices that
 *      it did not create.
 *
 * What is serialized and what is not: the ESP-IDF driver takes the bus lock
 * around every transfer, so transactions of i2cdev devices and of the other
 * component never overlap on the wire. That is the only guarantee. Per-device
 * access is still the caller's job: an i2c_dev_t must be used under its own
 * mutex (I2C_DEV_TAKE_MUTEX/I2C_DEV_GIVE_MUTEX), and the other component
 * serializes access to its own device handle.
 *
 * This only works with the new i2c_master driver. The legacy `driver/i2c.h`
 * driver owns the port through i2c_driver_install() and provides no bus handle
 * to share, so i2cdev_get_shared_handle() returns ESP_ERR_NOT_SUPPORTED there,
 * and the legacy driver cannot coexist with i2c_master on the same port anyway.
 */

#include <stdio.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <driver/i2c_master.h>
#include <esp_log.h>

#include <i2cdev.h>

static const char *TAG = "shared_bus";

/* The device that i2cdev talks to. The pins and the speed describe the bus:
 * they are read when the bus is created, on the first operation. */
static i2c_dev_t sensor =
{
    .port = I2C_NUM_0,
    .addr = 0x48, /* the third-party device below uses the same address here,
                     a real project would use a different one */
    .cfg =
    {
        .sda_io_num = CONFIG_EXAMPLE_I2C_MASTER_SDA,
        .scl_io_num = CONFIG_EXAMPLE_I2C_MASTER_SCL,
        .master.clk_speed = CONFIG_EXAMPLE_I2C_CLOCK_HZ,
    },
};

/* ------------------------------------------------------------------------- *
 * A stand-in for the other component: it knows nothing about i2cdev, it only
 * takes a bus handle and a device address, exactly like esp_lcd or a ported
 * sensor driver.
 * ------------------------------------------------------------------------- */
typedef struct
{
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    uint8_t addr;
} other_driver_t;

static esp_err_t other_driver_init(other_driver_t *drv, i2c_master_bus_handle_t bus, uint8_t addr, uint32_t speed_hz)
{
    drv->bus = bus;
    drv->addr = addr;

    const i2c_device_config_t cfg =
    {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = speed_hz,
    };

    return i2c_master_bus_add_device(bus, &cfg, &drv->dev);
}

static esp_err_t other_driver_read_reg(const other_driver_t *drv, uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(drv->dev, &reg, 1, value, 1, CONFIG_I2CDEV_TIMEOUT);
}

/* The other component must remove its own devices before the bus goes away. */
static esp_err_t other_driver_free(other_driver_t *drv)
{
    return i2c_master_bus_rm_device(drv->dev);
}

void app_main(void)
{
    /* 1. The subsystem: mutexes, port bookkeeping. No bus yet. */
    ESP_ERROR_CHECK(i2cdev_init());

    /* 2. The first operation on the port creates the bus. Whether the device
     * answers is irrelevant here: the bus exists after the call either way. */
    ESP_ERROR_CHECK(i2c_dev_create_mutex(&sensor));
    const esp_err_t probe_err = i2c_dev_probe(&sensor, I2C_DEV_READ);
    ESP_LOGI(TAG, "i2cdev device 0x%02x on port %d: %s", sensor.addr, sensor.port,
             esp_err_to_name(probe_err));

    /* 3. The handle to share. It belongs to i2cdev: do not delete it yourself. */
    i2c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(i2cdev_get_shared_handle(I2C_NUM_0, (void **)&bus));
    ESP_LOGI(TAG, "shared bus handle: %p", bus);

    /* 4. The other component joins the bus. */
    other_driver_t other = { 0 };
    ESP_ERROR_CHECK(other_driver_init(&other, bus, CONFIG_EXAMPLE_OTHER_ADDR, CONFIG_EXAMPLE_I2C_CLOCK_HZ));
    const esp_err_t joined_err = i2c_master_probe(bus, other.addr, CONFIG_I2CDEV_TIMEOUT);
    ESP_LOGI(TAG, "other driver 0x%02x joined: %s", other.addr, esp_err_to_name(joined_err));

    /* Both sides of the bus, one after another. The bus lock serializes them,
     * so this loop cannot garble a transfer. */
    for (int i = 0; i < CONFIG_EXAMPLE_ROUNDS; i++)
    {
        uint8_t value = 0;
        const esp_err_t other_err = other_driver_read_reg(&other, CONFIG_EXAMPLE_OTHER_REG, &value);
        const esp_err_t dev_err = i2c_dev_probe(&sensor, I2C_DEV_READ);

        ESP_LOGI(TAG, "%d: i2cdev probe %s, other driver read 0x%02x: %s (0x%02x)",
                 i, esp_err_to_name(dev_err), CONFIG_EXAMPLE_OTHER_REG,
                 esp_err_to_name(other_err), value);

        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    /* 5. Cleanup, in this order: the external device, then the i2cdev devices,
     * then the subsystem that owns the bus. */
    ESP_ERROR_CHECK(other_driver_free(&other));
    i2c_dev_delete_mutex(&sensor);
    i2cdev_done();

    ESP_LOGI(TAG, "done");
}
