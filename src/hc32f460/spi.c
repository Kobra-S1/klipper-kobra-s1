// HC32F460 hardware SPI: not implemented. The Kobra 2 Pro drives its sensors
// with software SPI, which needs SPI support to be built in.
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "command.h" // shutdown
#include "gpio.h" // spi_setup
#include "sched.h" // sched_shutdown

struct spi_config
spi_setup(uint32_t bus, uint8_t mode, uint32_t rate)
{
    shutdown("Hardware SPI is not supported, use spi_software pins");
}

void
spi_prepare(struct spi_config config)
{
}

void
spi_transfer(struct spi_config config, uint8_t receive_data,
             uint8_t len, uint8_t *data)
{
}
