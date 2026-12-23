// Replacement STM32 firmware for the Makerfabs "AC Dimmer for Home Assistant".
//
// Based on https://github.com/Makerfabs/Home-Assistant-AC-Dimmer
// firmware/stm32_dimmer/stm32_dimmer.ino at 434781a397ba0038407c720829c2ffc932a69cdc
//
// Makerfabs' version waits out the firing delay inside the zero-cross interrupt, which starves the serial port and, in
// the factory build on 60 Hz mains, stops the main loop completely. Here TIM14 does the waiting:
//   zero cross     -> gate off, restart TIM14
//   TIM14 compare  -> gate on
//   TIM14 overflow -> no zero cross seen, gate off

#include <Arduino.h>
#include <HardwareTimer.h>

static constexpr uint32_t GATE_PIN = PA7;
static constexpr uint32_t RELAY_PIN = PC15;
static constexpr uint32_t LED_PIN = PA6;  // active low
static constexpr uint32_t ZERO_CROSS_PIN = PA0;

// A half-cycle is 8333 us at 60 Hz and 10000 us at 50 Hz.
static constexpr uint32_t DEFAULT_HALF_CYCLE_US = 8333;
static constexpr uint32_t MIN_HALF_CYCLE_US = 6000;    // an earlier edge is noise
static constexpr uint32_t ZERO_CROSS_LOST_US = 12000;  // no edge for this long means no mains

// Firing delay in 1/10000 of a half-cycle, 90% at level 0 falling to 10% at level 100, as in Makerfabs' version.
static constexpr uint32_t DELAY_AT_ZERO = 9000;
static constexpr uint32_t DELAY_PER_LEVEL = 80;

static constexpr int LEVEL_FULL = 100;
static constexpr uint32_t RELAY_SETTLE_MS = 20;
static constexpr uint32_t LED_TOGGLE_MS = 1000;
static constexpr size_t LINE_SIZE = 32;

static HardwareTimer timer(TIM14);
static HardwareSerial esp_serial(PB7, PB6);

static volatile uint8_t gate_level = 0;  // 0: gate stays off, LEVEL_FULL: gate stays on
static volatile bool synced = false;
static uint32_t half_cycle_us = DEFAULT_HALF_CYCLE_US;  // used only in on_zero_cross()

static void
on_zero_cross()
{
    uint32_t elapsed = TIM14->CNT;
    if (synced && elapsed < MIN_HALF_CYCLE_US)
    {
        return;
    }
    TIM14->CNT = 0;

    if (synced)
    {
        half_cycle_us = (half_cycle_us * 7 + elapsed + 4) / 8;
    }
    synced = true;

    uint32_t level = gate_level;
    if (level >= LEVEL_FULL)
    {
        digitalWrite(GATE_PIN, HIGH);
        return;
    }

    digitalWrite(GATE_PIN, LOW);
    TIM14->CCR1 = half_cycle_us * (DELAY_AT_ZERO - DELAY_PER_LEVEL * level) / 10000;
}

static void
on_firing_delay()
{
    // The count check drops a compare that was already pending when a zero cross restarted the timer.
    if (synced && gate_level > 0 && TIM14->CNT >= TIM14->CCR1)
    {
        digitalWrite(GATE_PIN, HIGH);
    }
}

static void
on_zero_cross_lost()
{
    synced = false;
    digitalWrite(GATE_PIN, LOW);
}

static void
set_level(int level)
{
    static bool relay_on = false;

    if (level > 0)
    {
        if (!relay_on)
        {
            // Let the contacts close before the triac conducts.
            digitalWrite(RELAY_PIN, HIGH);
            delay(RELAY_SETTLE_MS);
            relay_on = true;
        }
        gate_level = level;
        return;
    }

    gate_level = 0;
    digitalWrite(GATE_PIN, LOW);
    if (relay_on)
    {
        // The triac conducts until the next zero cross. Open the contacts after that.
        delay(RELAY_SETTLE_MS);
        digitalWrite(RELAY_PIN, LOW);
        relay_on = false;
    }
}

// Handles "AT D<0-100>". The replies match Makerfabs' version.
static void
handle_line(const char *line)
{
    esp_serial.println("Get line:");
    esp_serial.println(line);

    int level;
    if (sscanf(line, "AT D%d", &level) != 1)
    {
        return;
    }
    level = constrain(level, 0, LEVEL_FULL);
    esp_serial.println(level);
    set_level(level);
}

static void
read_serial()
{
    static char line[LINE_SIZE];
    static size_t length = 0;
    static bool too_long = false;

    while (esp_serial.available() > 0)
    {
        char c = esp_serial.read();
        if (c == '\n')
        {
            line[length] = '\0';
            if (!too_long && length > 0)
            {
                handle_line(line);
            }
            length = 0;
            too_long = false;
        }
        else if (c == '\r')
        {
            continue;
        }
        else if (length < LINE_SIZE - 1)
        {
            line[length++] = c;
        }
        else
        {
            too_long = true;
        }
    }
}

void
setup()
{
    digitalWrite(GATE_PIN, LOW);
    digitalWrite(RELAY_PIN, LOW);
    pinMode(GATE_PIN, OUTPUT);
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(LED_PIN, OUTPUT);
    pinMode(ZERO_CROSS_PIN, INPUT);

    esp_serial.begin(115200);
    esp_serial.println("Start");

    timer.setPrescaleFactor(timer.getTimerClkFreq() / 1000000);  // 1 us per count
    timer.setOverflow(ZERO_CROSS_LOST_US, TICK_FORMAT);
    timer.setMode(1, TIMER_OUTPUT_COMPARE);
    TIM14->CCMR1 &= ~TIM_CCMR1_OC1PE;  // CCR1 writes take effect at once
    timer.attachInterrupt(1, on_firing_delay);
    timer.attachInterrupt(on_zero_cross_lost);
    timer.resume();

    attachInterrupt(digitalPinToInterrupt(ZERO_CROSS_PIN), on_zero_cross, RISING);
}

void
loop()
{
    static uint32_t last_toggle_ms = 0;
    static bool led_on = false;

    read_serial();

    if (millis() - last_toggle_ms >= LED_TOGGLE_MS)
    {
        last_toggle_ms = millis();
        led_on = !led_on;
        digitalWrite(LED_PIN, led_on ? LOW : HIGH);
    }
}
