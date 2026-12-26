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
 *      the bus is deleted with it (unless the application installed it, see
 *      below), and i2cdev does not know about devices that it did not create.
 *
 * What is serialized and what is not: the ESP-IDF driver takes the bus lock
 * around every transfer, so transactions of i2cdev devices and of the other
 * component never overlap on the wire. That is the only guarantee. Per-device
 * access is still the caller's job: an i2c_dev_t must be used under its own
 * mutex (I2C_DEV_TAKE_MUTEX/I2C_DEV_GIVE_MUTEX), and the other component
 * serializes access to its own device handle.
 *
 * The other direction is supported as well: when CONFIG_EXAMPLE_APP_INSTALLS_BUS
 * is set, the application calls i2c_new_master_bus() first. i2cdev finds the
 * bus already installed on the port (i2c_master_get_bus_handle(), ESP-IDF 5.3.2
 * and newer), adopts it, and never deletes it: the application does that after
 * i2cdev_done(). The pins and pullups of the adopted bus stay the ones of the
 * application, the ones in the i2c_dev_t are ignored.
 *
 * This only works with the new i2c_master driver. The legacy `driver/i2c.h`
 * driver owns the port through i2c_driver_install() and provides no bus handle
 * to share, so i2cdev_get_shared_handle() returns ESP_ERR_NOT_SUPPORTED there,
 * and the legacy driver cannot coexist with i2c_master on the same port anyway.
 */

#include <stdio.h>
#include <stdlib.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <driver/i2c_master.h>
#include <esp_idf_version.h>
#include <esp_log.h>

#include <i2cdev.h>

#if CONFIG_EXAMPLE_APP_INSTALLS_BUS && ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 3, 2)
#error "EXAMPLE_APP_INSTALLS_BUS needs ESP-IDF 5.3.2 or newer (i2c_master_get_bus_handle())"
#endif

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
#if CONFIG_EXAMPLE_APP_INSTALLS_BUS
    /* 0. The application installs the bus before i2cdev touches the port. It
     * owns the bus and deletes it at the end, after i2cdev_done(). */
    const i2c_master_bus_config_t app_bus_cfg =
    {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_EXAMPLE_I2C_MASTER_SDA,
        .scl_io_num = CONFIG_EXAMPLE_I2C_MASTER_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t app_bus = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&app_bus_cfg, &app_bus));
#endif

    /* 1. The subsystem: mutexes, port bookkeeping. No bus yet. */
    ESP_ERROR_CHECK(i2cdev_init());

    /* 2. The first operation on the port creates the bus, or adopts the
     * application's one. Whether the device answers is irrelevant here: the
     * bus is in place after the call either way. */
    ESP_ERROR_CHECK(i2c_dev_create_mutex(&sensor));
    const esp_err_t probe_err = i2c_dev_probe(&sensor, I2C_DEV_READ);
    ESP_LOGI(TAG, "i2cdev device 0x%02x on port %d: %s", sensor.addr, sensor.port,
             esp_err_to_name(probe_err));

    /* 3. The handle to share. If i2cdev created the bus, it belongs to i2cdev:
     * do not delete it yourself. An adopted bus belongs to the application. */
    i2c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(i2cdev_get_shared_handle(I2C_NUM_0, (void **)&bus));
    ESP_LOGI(TAG, "shared bus handle: %p", bus);
#if CONFIG_EXAMPLE_APP_INSTALLS_BUS
    /* i2cdev adopted the application's bus instead of creating its own. */
    if (bus != app_bus)
    {
        ESP_LOGE(TAG, "i2cdev did not adopt the application bus (%p != %p)", bus, app_bus);
        abort();
    }
#endif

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
     * then the subsystem (which deletes the bus only if it created it). */
    ESP_ERROR_CHECK(other_driver_free(&other));
    i2c_dev_delete_mutex(&sensor);
    i2cdev_done();

#if CONFIG_EXAMPLE_APP_INSTALLS_BUS
    /* An adopted bus is not deleted by i2cdev_done(): its owner does it. */
    ESP_ERROR_CHECK(i2c_del_master_bus(app_bus));
#endif

    ESP_LOGI(TAG, "done");
}
