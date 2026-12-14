#include <RadioHead.h>
#include <RH_RF95.h>

// The frame the flight controller sends, shared with pilot2.0.
#include "../shared/telemetry_frame.h"

// Serial debug
#define SERIAL_DEBUG

#ifdef SERIAL_DEBUG
#define PLN(x) (Serial.println(x))
#define P(x) (Serial.print(x))
#define PFLOAT(x, y) (Serial.print(x, y))
#endif

#ifndef SERIAL_DEBUG
#define PLN(x)
#define P(x)
#define PFLOAT(x, y)
#endif

#define RFM95_CS 10
#define RFM95_RST 9
#define RFM95_INT 2

// Change to 434.0 or other frequency, must match RX's freq!
#define RF95_FREQ 434.0

// Singleton instance of the radio driver
RH_RF95 rf95(RFM95_CS, RFM95_INT);

// Blinky on receipt
#define LED 13

union TelemetryPacket
{
    TelemetryWire frame;
    uint8_t bytes[TELEMETRY_WIRE_SIZE];
};

void setup()
{
    pinMode(LED, OUTPUT);
    pinMode(RFM95_RST, OUTPUT);
    digitalWrite(RFM95_RST, HIGH);

    while (!Serial);
    Serial.begin(115200);
    delay(100);

    while (!rf95.init()) {
        Serial.println("LoRa radio init failed");
        while (1);
    }
    Serial.println("LoRa radio init OK!");

    // Defaults after init are 434.0MHz, modulation GFSK_Rb250Fd250, +13dbM
    if (!rf95.setFrequency(RF95_FREQ)) {
        Serial.println("setFrequency failed");
        while (1);
    }
    Serial.print("Set Freq to: "); Serial.println(RF95_FREQ);

    // Defaults after init are 434.0MHz, 13dBm, Bw = 125 kHz, Cr = 4/5, Sf = 128chips/symbol, CRC on

    // The default transmitter power is 13dBm, using PA_BOOST.
    // If you are using RFM95/96/97/98 modules which uses the PA_BOOST transmitter pin, then
    // you can set transmitter powers from 5 to 23 dBm:
    rf95.setTxPower(23, false);

    // Same columns as the flight controller's serial log
    PLN("");
    P("t");
    for (int i = 0; i < TELEMETRY_FIELD_COUNT; i++) {
        P(","); P(TELEMETRY_FIELD_NAMES[i]);
    }
    PLN("");
}

void loop()
{
    if (rf95.available())
    {
        // Should be a message for us now
        TelemetryPacket buf;
        uint8_t len = sizeof(buf);
        memset(buf.bytes, 0, sizeof buf);

        if (rf95.recv(buf.bytes, &len) && len == TELEMETRY_WIRE_SIZE)
        {
            digitalWrite(LED, HIGH);

            P(buf.frame.elapsedMs);
            for (int i = 0; i < TELEMETRY_FIELD_COUNT; i++) {
                P(","); PFLOAT(buf.frame.values[i], TELEMETRY_FIELD_DECIMALS[i]);
            }
            PLN("");
        }
        else
        {
            Serial.println("Receive failed or wrong frame size");
        }
    }
}