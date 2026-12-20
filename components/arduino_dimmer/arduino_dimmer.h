#pragma once

#include "esphome/core/component.h"
#include "esphome/components/output/float_output.h"
#include "esphome/components/uart/uart.h"

namespace esphome
{
namespace arduino_dimmer
{

// Drives a Makerfabs AC dimmer board, which takes "AT D<percent>" commands over UART.
class ArduinoDimmer : public Component, public output::FloatOutput, public uart::UARTDevice
{
  public:
    void dump_config() override;

  protected:
    void write_state(float state) override;
};

}  // namespace arduino_dimmer
}  // namespace esphome
