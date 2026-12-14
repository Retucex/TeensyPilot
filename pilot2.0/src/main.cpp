#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#ifdef ENABLE_MOTORS
#include <Servo.h>
#endif
#ifdef ENABLE_RADIO
#include <RH_RF95.h>
#endif
#ifdef ENABLE_GPS
#include <Adafruit_GPS.h>
#endif

#include "config.h"
#include "flight_controller.h"

// ── Serial Debug ────────────────────────────────────────────────────────────
#define SERIAL_DEBUG

#ifdef SERIAL_DEBUG
#define PLN(x) (Serial.println(x))
#define P(x) (Serial.print(x))
#define PFLOAT(x, y) (Serial.print(x, y))
#else
#define PLN(x)
#define P(x)
#define PFLOAT(x, y)
#endif

// ── Configuration ───────────────────────────────────────────────────────────
// Pins, gains, mixer bias and clamps are in config.h.
#define SERIAL_BAUD 115200
#define PULSE_TIMEOUT 20000

#define THROTTLE_AVG_SIZE 5
#define CHANNEL_ROUND_ROBIN 5
#define RADIO_TRANSMIT_INTERVAL 10

// ── Data Types ──────────────────────────────────────────────────────────────
// Radio frame layout, as the base radio decodes it.
struct Orientation {
    float pitch;
    float roll;
    float yaw;
    float pitchRate;
    float rollRate;
    float yawRate;
};

struct Data {
    int elapsed;
    float flOutput;
    float frOutput;
    float blOutput;
    float brOutput;
    Orientation orientation;
    float pPitch, iPitch, dPitch;
    float pRoll, iRoll, dRoll;
    float pYaw, iYaw, dYaw;
    float ch1, ch2, ch3, ch4, ch5, ch6;
    float flCommand, frCommand, blCommand, brCommand; // after the arm check
};
// The base radio decodes this layout: change both together.
static_assert(sizeof(Data) == 120, "radio frame size changed: update the base radio's decoder");

union RadioPacket {
    Data dat;
    uint8_t bytes[sizeof(Data)];
};

// ── Global State ────────────────────────────────────────────────────────────
Adafruit_BNO055 bno = Adafruit_BNO055(55);
#ifdef ENABLE_MOTORS
Servo escFL, escFR, escBL, escBR;
#endif
#ifdef ENABLE_RADIO
RH_RF95 rf95(RFM95_CS, RFM95_INT);
#endif
#ifdef ENABLE_GPS
Adafruit_GPS GPS(&Serial1);
#endif

unsigned int loopIndex = 0;
int channelValues[6] = {};        // ch1–ch6
int throttleHistory[THROTTLE_AVG_SIZE] = {};

FlightController controller;

bool headerPrinted = false;
unsigned long lastLoopMicros = 0;

// ── Helpers ─────────────────────────────────────────────────────────────────

Orientation getOrientation() {
    sensors_event_t event;
    bno.getEvent(&event);
    imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    return { event.orientation.y, event.orientation.z, event.orientation.x,
             (float)gyro.y(), (float)gyro.z(), (float)gyro.x() };
}

// ── Radio ───────────────────────────────────────────────────────────────────
#ifdef ENABLE_RADIO

void initRadio() {
    while (!rf95.init()) {
        PLN(F("LoRa radio init failed"));
        while (1);
    }
    PLN(F("LoRa radio init OK"));

    if (!rf95.setFrequency(RF95_FREQ)) {
        PLN(F("setFrequency failed"));
        while (1);
    }
    P(F("Set Freq to: "));
    PLN(RF95_FREQ);

    rf95.setTxPower(23);
}

void transmit(uint8_t *packet, int size) {
    if (!rf95.send(packet, size)) {
        PLN(F("Failure, CAD timeout"));
    }
}

#endif // ENABLE_RADIO

// ── RC Input ────────────────────────────────────────────────────────────────
#ifdef ENABLE_RC

void readChannelInputs() {
    // Throttle (ch3) is read every loop and averaged
    int rawThrottle = pulseIn(CHANNEL3_SIGNAL, HIGH, PULSE_TIMEOUT);
    throttleHistory[loopIndex % THROTTLE_AVG_SIZE] = rawThrottle;

    int sum = 0;
    for (int i = 0; i < THROTTLE_AVG_SIZE; i++) {
        sum += throttleHistory[i];
    }
    channelValues[2] = sum / THROTTLE_AVG_SIZE;

    // Other channels round-robin one per loop
    static const int channelPins[] = {
        CHANNEL1_SIGNAL, CHANNEL2_SIGNAL,
        CHANNEL4_SIGNAL, CHANNEL5_SIGNAL, CHANNEL6_SIGNAL
    };
    static const int channelIdx[] = { 0, 1, 3, 4, 5 };

    int slot = loopIndex % CHANNEL_ROUND_ROBIN;
    channelValues[channelIdx[slot]] = pulseIn(channelPins[slot], HIGH, PULSE_TIMEOUT);
}

#endif // ENABLE_RC

// ── Motor Output ────────────────────────────────────────────────────────────
#ifdef ENABLE_MOTORS

// Sends each motor its command. The arm check is the flight core's job.
void writeMotors(float fl, float fr, float bl, float br) {
    escFL.writeMicroseconds(fl);
    escFR.writeMicroseconds(fr);
    escBL.writeMicroseconds(bl);
    escBR.writeMicroseconds(br);
}

#endif // ENABLE_MOTORS

// ── Telemetry ───────────────────────────────────────────────────────────────

#ifdef ENABLE_RADIO
void transmitTelemetry(const TelemetryFrame &frame) {
    const Mix &mix = frame.mix;
    const PidResult &pitch = frame.pitch;
    const PidResult &roll = frame.roll;
    const PidResult &yaw = frame.yaw;
    RadioPacket pack;
    pack.dat.elapsed = millis();
    pack.dat.flOutput = mix.fl;
    pack.dat.frOutput = mix.fr;
    pack.dat.blOutput = mix.bl;
    pack.dat.brOutput = mix.br;
    pack.dat.orientation = { frame.attitude.pitch, frame.attitude.roll, frame.attitude.yaw,
                             frame.rates.pitch, frame.rates.roll, frame.rates.yaw };
    pack.dat.pPitch = pitch.p;
    pack.dat.iPitch = pitch.i;
    pack.dat.dPitch = pitch.d;
    pack.dat.pRoll = roll.p;
    pack.dat.iRoll = roll.i;
    pack.dat.dRoll = roll.d;
    pack.dat.pYaw = yaw.p;
    pack.dat.iYaw = yaw.i;
    pack.dat.dYaw = yaw.d;
    pack.dat.ch1 = frame.pilot.roll;
    pack.dat.ch2 = frame.pilot.pitch;
    pack.dat.ch3 = frame.pilot.throttle;
    pack.dat.ch4 = frame.pilot.yaw;
    pack.dat.ch5 = frame.pilot.mode;
    pack.dat.ch6 = frame.pilot.arm;
    pack.dat.flCommand = frame.motors.fl;
    pack.dat.frCommand = frame.motors.fr;
    pack.dat.blCommand = frame.motors.bl;
    pack.dat.brCommand = frame.motors.br;

    transmit(pack.bytes, sizeof(pack.bytes));
}
#endif // ENABLE_RADIO

void printSerialDebug(const TelemetryFrame &frame) {
    const Mix &mix = frame.mix;
    const Attitude &ori = frame.attitude;
    const PidResult &pitch = frame.pitch;
    const PidResult &roll = frame.roll;
    const PidResult &yaw = frame.yaw;
    if (!headerPrinted) {
        headerPrinted = true;
        PLN("");
        PLN("t,fr,fl,br,bl,pitch,roll,yaw,pp,pi,pd,rp,ri,rd,yp,yi,yd,ch1,ch2,ch3,ch4,ch5,ch6,mfl,mfr,mbl,mbr");
    }

    P(millis()); P(",");
    PFLOAT(mix.fr, 4); P(",");
    PFLOAT(mix.fl, 4); P(",");
    PFLOAT(mix.br, 4); P(",");
    PFLOAT(mix.bl, 4); P(",");
    PFLOAT(ori.pitch, 4); P(",");
    PFLOAT(ori.roll, 4); P(",");
    PFLOAT(ori.yaw, 4); P(",");
    PFLOAT(pitch.p, 4); P(",");
    PFLOAT(pitch.i, 4); P(",");
    PFLOAT(pitch.d, 4); P(",");
    PFLOAT(roll.p, 4); P(",");
    PFLOAT(roll.i, 4); P(",");
    PFLOAT(roll.d, 4); P(",");
    PFLOAT(yaw.p, 4); P(",");
    PFLOAT(yaw.i, 4); P(",");
    PFLOAT(yaw.d, 4); P(",");
    P(frame.pilot.roll); P(",");
    P(frame.pilot.pitch); P(",");
    P(frame.pilot.throttle); P(",");
    P(frame.pilot.yaw); P(",");
    P(frame.pilot.mode); P(",");
    P(frame.pilot.arm); P(",");
    PFLOAT(frame.motors.fl, 4); P(",");
    PFLOAT(frame.motors.fr, 4); P(",");
    PFLOAT(frame.motors.bl, 4); P(",");
    PFLOAT(frame.motors.br, 4); PLN("");
}

// ── Arduino Entry Points ────────────────────────────────────────────────────

void setup() {
    delay(100);

#ifdef SERIAL_DEBUG
    Serial.begin(SERIAL_BAUD);
#endif

#ifdef ENABLE_MOTORS
    escFL.attach(FRONT_LEFT_MOTOR_SIGNAL);
    escFR.attach(FRONT_RIGHT_MOTOR_SIGNAL);
    escBL.attach(BACK_LEFT_MOTOR_SIGNAL);
    escBR.attach(BACK_RIGHT_MOTOR_SIGNAL);
    // attach() starts each output at Servo's 1500 µs default: send stop at once.
    writeMotors(ESC_STOP_US, ESC_STOP_US, ESC_STOP_US, ESC_STOP_US);
#endif

#ifdef ENABLE_RC
    pinMode(CHANNEL1_SIGNAL, INPUT);
    pinMode(CHANNEL2_SIGNAL, INPUT);
    pinMode(CHANNEL3_SIGNAL, INPUT);
    pinMode(CHANNEL4_SIGNAL, INPUT);
    pinMode(CHANNEL5_SIGNAL, INPUT);
    pinMode(CHANNEL6_SIGNAL, INPUT);
#endif

    if (!bno.begin()) {
        PLN(F("Unable to start IMU"));
        while (1);
    }

#ifdef ENABLE_RADIO
    initRadio();
#endif

    delay(1000);
    bno.setExtCrystalUse(true);

    // Give the ESCs time to see the stop pulse and arm. The delay stays in
    // every build so startup timing matches.
    delay(2000);

#ifdef ENABLE_GPS
    GPS.begin(9600);
    GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
    GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
#endif
}

void loop() {
    Orientation orientation = getOrientation();

#ifdef ENABLE_RC
    readChannelInputs();
#else
    // No RC receiver: hold the sticks at safe defaults
    channelValues[0] = 1500; // Roll mid-stick
    channelValues[1] = 1500; // Pitch mid-stick
    channelValues[2] = 1000; // Throttle minimum
    channelValues[3] = 1500; // Yaw mid-stick
#endif

    unsigned long nowMicros = micros();
    float dt = (nowMicros - lastLoopMicros) / 1000000.0f;
    lastLoopMicros = nowMicros;

    PilotInput pilot = { channelValues[0], channelValues[1], channelValues[2],
                         channelValues[3], channelValues[4], channelValues[5] };
    StepResult out = controller.step(pilot,
                                     { orientation.pitch, orientation.roll, orientation.yaw },
                                     { orientation.pitchRate, orientation.rollRate, orientation.yawRate },
                                     dt);

#ifdef ENABLE_MOTORS
    writeMotors(out.motors.fl, out.motors.fr, out.motors.bl, out.motors.br);
#endif

    loopIndex++;

#ifdef ENABLE_RADIO
    if (loopIndex % RADIO_TRANSMIT_INTERVAL == 0) {
        transmitTelemetry(out.telemetry);
    }
#endif

    printSerialDebug(out.telemetry);

#ifdef ENABLE_GPS
    // Read and print GPS data
    while (Serial1.available()) {
        char c = GPS.read();
        P(c); // raw NMEA dump for debugging
        if (GPS.newNMEAreceived()) {
            GPS.parse(GPS.lastNMEA());
            P(F("GPS: Fix=")); P((int)GPS.fix);
            P(F(" Sats=")); P((int)GPS.satellites);
            if (GPS.fix) {
                P(F(" Lat=")); PFLOAT(GPS.latitudeDegrees, 6);
                P(F(" Lon=")); PFLOAT(GPS.longitudeDegrees, 6);
                P(F(" Alt=")); PFLOAT(GPS.altitude, 1);
            }
            PLN("");
        }
    }
#endif
}
