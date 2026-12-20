#include "arduino_dimmer.h"

#include <cmath>
#include <cstdio>

#include "esphome/core/log.h"

namespace esphome
{
namespace arduino_dimmer
{

static const char *const TAG = "arduino_dimmer";

void
ArduinoDimmer::dump_config()
{
    ESP_LOGCONFIG(TAG, "Arduino Dimmer");
    LOG_FLOAT_OUTPUT(this);
}

void
ArduinoDimmer::write_state(float state)
{
    // Round, so a fan speed of 29/100 sends 29 rather than 28.
    int percent = static_cast<int>(lroundf(state * 100.0f));
    char command[16];
    int len = snprintf(command, sizeof(command), "AT D%d\r\n", percent);

    ESP_LOGV(TAG, "Sending: AT D%d", percent);
    this->write_array(reinterpret_cast<const uint8_t *>(command), len);
}

}  // namespace arduino_dimmer
}  // namespace esphome
