#include <Arduino.h>

static constexpr int PIN_LED_STATUS = 33;
static constexpr int PIN_LED_FLASH  = 4;

void setup()
{
    pinMode(PIN_LED_FLASH, OUTPUT);
    digitalWrite(PIN_LED_FLASH, LOW);

    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, HIGH);

    Serial.begin(115200);
    Serial.printf("ALIVE %lu\n", (unsigned long)millis());
}

void loop()
{
    static uint32_t last_blink_ms = 0U;
    static uint32_t last_print_ms = 0U;
    static bool     led_on        = false;

    uint32_t now = millis();
    if ((now - last_blink_ms) >= 500U) {
        last_blink_ms = now;
        led_on        = !led_on;
        digitalWrite(PIN_LED_STATUS, led_on ? LOW : HIGH);
    }
    if ((now - last_print_ms) >= 1000U) {
        last_print_ms = now;
        Serial.printf("ALIVE %lu\n", (unsigned long)now);
    }
    delay(10);
}
