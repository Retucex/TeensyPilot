#include <Servo.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <RH_RF95.h>
#include <Adafruit_GPS.h>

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

// ── Pin Assignments ─────────────────────────────────────────────────────────
// Motors
#define BACK_LEFT_MOTOR_SIGNAL  36
#define BACK_RIGHT_MOTOR_SIGNAL 37
#define FRONT_LEFT_MOTOR_SIGNAL 28
#define FRONT_RIGHT_MOTOR_SIGNAL 29

// RC Channels
#define CHANNEL1_SIGNAL 9  // Roll
#define CHANNEL2_SIGNAL 8  // Pitch
#define CHANNEL3_SIGNAL 7  // Speed
#define CHANNEL4_SIGNAL 6  // Yaw
#define CHANNEL5_SIGNAL 5  // Mode
#define CHANNEL6_SIGNAL 4  // Arm

// Radio
#define RFM95_CS  24
#define RFM95_RST 25
#define RFM95_INT 26

// ── Configuration ───────────────────────────────────────────────────────────
#define RF95_FREQ 434.0
#define SERIAL_BAUD 115200
#define PULSE_TIMEOUT 20000
#define ARM_THRESHOLD 1900

#define PID_HISTORY_SIZE 10
#define THROTTLE_AVG_SIZE 5
#define CHANNEL_ROUND_ROBIN 5
#define RADIO_TRANSMIT_INTERVAL 10

const float MOTOR_BIAS[] = { 1.0, 1.0, 1.0, 1.0 }; // FL, FR, BL, BR
enum MotorIndex { FL = 0, FR, BL, BR };

const float KP = 0.5;
const float KI = 0.1;
const float KD = 0.05;
const float THROTTLE_OFFSET = 0;
const float CLAMP_MIN = 1000;
const float CLAMP_MAX = 2000;
const float I_CLAMP = 50.0;
const float YAW_RATE_MAX = 180.0; // deg/s at full stick deflection

// ── Data Types ──────────────────────────────────────────────────────────────
struct Orientation {
    float pitch;
    float roll;
    float yaw;
    float pitchRate;
    float rollRate;
    float yawRate;
};

struct PidState {
    float errors[PID_HISTORY_SIZE];
    float target;
};

struct PidResult {
    float p;
    float i;
    float d;
    float output;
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
};

union RadioPacket {
    Data dat;
    uint8_t bytes[sizeof(Data)];
};

// ── Global State ────────────────────────────────────────────────────────────
Servo escFL, escFR, escBL, escBR;
Adafruit_BNO055 bno = Adafruit_BNO055(55);
RH_RF95 rf95(RFM95_CS, RFM95_INT);
Adafruit_GPS GPS(&Serial1);

unsigned int loopIndex = 0;
int channelValues[6] = {};        // ch1–ch6
int throttleHistory[THROTTLE_AVG_SIZE] = {};

PidState pitchPid = {};
PidState rollPid = {};
PidState yawPid = {};

bool wasArmed = false;
bool headerPrinted = false;
unsigned long lastLoopMicros = 0;

// ── Helpers ─────────────────────────────────────────────────────────────────

float clamp(float in, float min, float max) {
    if (in < min) return min;
    if (in > max) return max;
    return in;
}

Orientation getOrientation() {
    sensors_event_t event;
    bno.getEvent(&event);
    imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    return { event.orientation.y, event.orientation.z, event.orientation.x,
             (float)gyro.y(), (float)gyro.z(), (float)gyro.x() };
}

// ── PID ─────────────────────────────────────────────────────────────────────

PidResult computePid(PidState &state, float current, float gyroRate, unsigned int idx) {
    float error = state.target - current;

    float errorSum = 0;
    for (int i = 0; i < PID_HISTORY_SIZE; i++) {
        errorSum += state.errors[i];
    }
    errorSum = clamp(errorSum, -I_CLAMP, I_CLAMP);

    PidResult result;
    result.p = KP * error;
    result.i = KI * errorSum;
    result.d = -KD * gyroRate;
    result.output = result.p + result.i + result.d;

    state.errors[idx % PID_HISTORY_SIZE] = error;
    return result;
}

// ── Radio ───────────────────────────────────────────────────────────────────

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

// ── RC Input ────────────────────────────────────────────────────────────────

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

// ── Motor Output ────────────────────────────────────────────────────────────

void writeMotors(float fl, float fr, float bl, float br) {
    if (channelValues[5] >= ARM_THRESHOLD) {
        escFL.writeMicroseconds(fl);
        escFR.writeMicroseconds(fr);
        escBL.writeMicroseconds(bl);
        escBR.writeMicroseconds(br);
    } else {
        escFL.writeMicroseconds(0);
        escFR.writeMicroseconds(0);
        escBL.writeMicroseconds(0);
        escBR.writeMicroseconds(0);
    }
}

// ── Telemetry ───────────────────────────────────────────────────────────────

void transmitTelemetry(float fl, float fr, float bl, float br,
                       const Orientation &ori,
                       const PidResult &pitch, const PidResult &roll, const PidResult &yaw) {
    RadioPacket pack;
    pack.dat.elapsed = millis();
    pack.dat.flOutput = fl;
    pack.dat.frOutput = fr;
    pack.dat.blOutput = bl;
    pack.dat.brOutput = br;
    pack.dat.orientation = ori;
    pack.dat.pPitch = pitch.p;
    pack.dat.iPitch = pitch.i;
    pack.dat.dPitch = pitch.d;
    pack.dat.pRoll = roll.p;
    pack.dat.iRoll = roll.i;
    pack.dat.dRoll = roll.d;
    pack.dat.pYaw = yaw.p;
    pack.dat.iYaw = yaw.i;
    pack.dat.dYaw = yaw.d;
    pack.dat.ch1 = channelValues[0];
    pack.dat.ch2 = channelValues[1];
    pack.dat.ch3 = channelValues[2];
    pack.dat.ch4 = channelValues[3];
    pack.dat.ch5 = channelValues[4];
    pack.dat.ch6 = channelValues[5];

    transmit(pack.bytes, sizeof(pack.bytes));
}

void printSerialDebug(float fl, float fr, float bl, float br,
                      const Orientation &ori,
                      const PidResult &pitch, const PidResult &roll, const PidResult &yaw) {
    if (!headerPrinted) {
        headerPrinted = true;
        PLN("");
        PLN("t,fr,fl,br,bl,pitch,roll,yaw,pp,pi,pd,rp,ri,rd,yp,yi,yd,ch1,ch2,ch3,ch4,ch5,ch6");
    }

    P(millis()); P(",");
    PFLOAT(fr, 4); P(",");
    PFLOAT(fl, 4); P(",");
    PFLOAT(br, 4); P(",");
    PFLOAT(bl, 4); P(",");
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
    P(channelValues[0]); P(",");
    P(channelValues[1]); P(",");
    P(channelValues[2]); P(",");
    P(channelValues[3]); P(",");
    P(channelValues[4]); P(",");
    P(channelValues[5]); PLN("");
}

// ── Arduino Entry Points ────────────────────────────────────────────────────

void setup() {
    delay(100);

#ifdef SERIAL_DEBUG
    Serial.begin(SERIAL_BAUD);
#endif

    escFL.attach(FRONT_LEFT_MOTOR_SIGNAL);
    escFR.attach(FRONT_RIGHT_MOTOR_SIGNAL);
    escBL.attach(BACK_LEFT_MOTOR_SIGNAL);
    escBR.attach(BACK_RIGHT_MOTOR_SIGNAL);

    pinMode(CHANNEL1_SIGNAL, INPUT);
    pinMode(CHANNEL2_SIGNAL, INPUT);
    pinMode(CHANNEL3_SIGNAL, INPUT);
    pinMode(CHANNEL4_SIGNAL, INPUT);
    pinMode(CHANNEL5_SIGNAL, INPUT);
    pinMode(CHANNEL6_SIGNAL, INPUT);

    if (!bno.begin()) {
        PLN(F("Unable to start IMU"));
        while (1);
    }

    // No radio for now
    //initRadio();

    delay(1000);
    bno.setExtCrystalUse(true);

    // Arm ESCs at zero
    writeMotors(0, 0, 0, 0);
    delay(2000);

    // GPS init
    GPS.begin(9600);
    GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
    GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
}

void loop() {
    Orientation orientation = getOrientation();

    // No Channel input for now — use safe defaults
    // readChannelInputs();
    channelValues[0] = 1500; // Roll mid-stick
    channelValues[1] = 1500; // Pitch mid-stick
    channelValues[2] = 1000; // Throttle minimum
    channelValues[3] = 1500; // Yaw mid-stick

    // Detect arm transition and reset PID state
    bool isArmed = channelValues[5] >= ARM_THRESHOLD;
    if (isArmed && !wasArmed) {
        memset(pitchPid.errors, 0, sizeof(pitchPid.errors));
        memset(rollPid.errors, 0, sizeof(rollPid.errors));
        memset(yawPid.errors, 0, sizeof(yawPid.errors));
        yawPid.target = orientation.yaw;
    }
    wasArmed = isArmed;

    // Map RC stick inputs to target angles
    rollPid.target  = -map(channelValues[0], 1000, 2000, -45, 45);
    pitchPid.target = -map(channelValues[1], 1000, 2000, -45, 45);

    // Yaw stick controls rotation rate, integrated into heading target
    unsigned long nowMicros = micros();
    float dt = (nowMicros - lastLoopMicros) / 1000000.0f;
    lastLoopMicros = nowMicros;
    if (dt > 0 && dt < 0.1f) { // sanity check
        float yawStickRate = map(channelValues[3], 1000, 2000, -YAW_RATE_MAX, YAW_RATE_MAX);
        yawPid.target += yawStickRate * dt;
        // Keep target in [0, 360)
        if (yawPid.target >= 360) yawPid.target -= 360;
        if (yawPid.target < 0)    yawPid.target += 360;
    }

    // Compute PID for each axis
    PidResult pitch = computePid(pitchPid, orientation.pitch, orientation.pitchRate, loopIndex);
    PidResult roll  = computePid(rollPid,  orientation.roll,  orientation.rollRate, loopIndex);

    // Wrap yaw error to [-180, 180]
    float rawYawError = yawPid.target - orientation.yaw;
    if (rawYawError > 180)  rawYawError -= 360;
    if (rawYawError < -180) rawYawError += 360;
    // Temporarily set target so computePid sees the wrapped error
    float savedYawTarget = yawPid.target;
    yawPid.target = orientation.yaw + rawYawError;
    PidResult yaw = computePid(yawPid, orientation.yaw, orientation.yawRate, loopIndex);
    yawPid.target = savedYawTarget;

    // Mix PID outputs into motor commands
    float throttle = channelValues[2] + THROTTLE_OFFSET;
    float fl = clamp((throttle + pitch.output - roll.output - yaw.output) * MOTOR_BIAS[FL], CLAMP_MIN, CLAMP_MAX);
    float fr = clamp((throttle + pitch.output + roll.output + yaw.output) * MOTOR_BIAS[FR], CLAMP_MIN, CLAMP_MAX);
    float bl = clamp((throttle - pitch.output - roll.output + yaw.output) * MOTOR_BIAS[BL], CLAMP_MIN, CLAMP_MAX);
    float br = clamp((throttle - pitch.output + roll.output - yaw.output) * MOTOR_BIAS[BR], CLAMP_MIN, CLAMP_MAX);

    // No motor output for now
    //writeMotors(fl, fr, bl, br);

    loopIndex++;

    // Radio telemetry every N loops
    // No radio for now
    // if (loopIndex % RADIO_TRANSMIT_INTERVAL == 0) {
    //     transmitTelemetry(fl, fr, bl, br, orientation, pitch, roll, yaw);
    // }

    printSerialDebug(fl, fr, bl, br, orientation, pitch, roll, yaw);

    // Read and print GPS data
    // while (Serial1.available()) {
    //     char c = GPS.read();
    //     P(c); // raw NMEA dump for debugging
    //     if (GPS.newNMEAreceived()) {
    //         GPS.parse(GPS.lastNMEA());
    //         P(F("GPS: Fix=")); P((int)GPS.fix);
    //         P(F(" Sats=")); P((int)GPS.satellites);
    //         if (GPS.fix) {
    //             P(F(" Lat=")); PFLOAT(GPS.latitudeDegrees, 6);
    //             P(F(" Lon=")); PFLOAT(GPS.longitudeDegrees, 6);
    //             P(F(" Alt=")); PFLOAT(GPS.altitude, 1);
    //         }
    //         PLN("");
    //     }
    // }
}
