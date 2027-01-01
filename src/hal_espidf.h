#pragma once

#include "../include/framework.h"

#if LORAWAN_FRAMEWORK_ESPIDF

/**
 * @brief Prepare the SPI device used by LMIC. Does nothing if *handler already has a device.
 * @param handler Handle of the radio. NULL inside it makes this function start the bus and create the device.
 * @param miso MISO pin.
 * @param mosi MOSI pin.
 * @param sck Clock pin.
 * @return true if the device is ready, false otherwise.
 */
bool beginRadioSpi(spi_device_handle_t* handler, int miso, int mosi, int sck);

#endif
