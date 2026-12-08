#include <Arduino.h>
#include <AccelStepper.h>
#include <esp_timer.h>
#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

constexpr int SIDE_RX = 16;
constexpr int SIDE_TX = 17;
constexpr int TOP_RX = 25;
constexpr int TOP_TX = 26;

constexpr int IN1 = 13;
constexpr int IN2 = 14;
constexpr int IN3 = 18;
constexpr int IN4 = 19;

constexpr unsigned long HOST_BAUD = 230400;
constexpr unsigned long LIDAR_BAUD = 9600;
constexpr float ACCELERATION = 250.0f;
constexpr long MAX_TRAVEL = 20000;

HardwareSerial sideSerial(1);
HardwareSerial topSerial(2);
AccelStepper motor(AccelStepper::HALF4WIRE, IN1, IN3, IN2, IN4);

enum Mode {
    HELLO,
    IDLE,
    CAPTURE,
    SCAN,
    JOG
};

const char* const modeNames[] = {
    "HELLO", "IDLE", "CAPTURE", "SCAN", "JOG"
};

Mode mode = HELLO;
uint64_t captureEnd = 0;

uint64_t nowUs() {
    return esp_timer_get_time();
}

struct Lidar {
    HardwareSerial& uart;
    const char* name;
    uint8_t frame[9] = {};
    int length = 0;

    Lidar(HardwareSerial& port, const char* label)
        : uart(port), name(label) {}

    void feed(uint8_t byte) {
        if (length < 2 && byte != 0x59) {
            length = 0;
            return;
        }

        frame[length++] = byte;

        if (length < 9) {
            return;
        }

        length = 0;
        uint8_t checksum = 0;

        for (int i = 0; i < 8; i++) {
            checksum += frame[i];
        }

        if (checksum != frame[8]) {
            return;
        }

        if (mode != CAPTURE && mode != SCAN) {
            return;
        }

        unsigned distance = frame[2] | (frame[3] << 8);
        unsigned strength = frame[4] | (frame[5] << 8);

        Serial.printf("D,%s,%llu,%ld,%u,%u\n",
            name,
            (unsigned long long)nowUs(),
            motor.currentPosition(),
            distance,
            strength
        );
    }

    void poll() {
        for (int i = 0; i < 32 && uart.available(); i++) {
            feed(uart.read());
        }
    }
};

Lidar side(sideSerial, "side");
Lidar top(topSerial, "top");

void start(Mode newMode) {
    mode = newMode;
    Serial.printf("START,%s\n", modeNames[mode]);
}

void finish(const char* reason) {
    motor.setCurrentPosition(motor.currentPosition());
    motor.disableOutputs();

    Serial.printf("DONE,%s,%s,%ld\n",
        modeNames[mode], reason, motor.currentPosition());

    mode = IDLE;
}

void error(const char* reason) {
    Serial.printf("ERR,%s\n", reason);
}

bool parseNumber(const char* text, long& value) {
    if (!text || !*text) {
        return false;
    }

    char* end;
    errno = 0;
    value = strtol(text, &end, 10);

    return errno == 0 && *end == '\0';
}

void command(char* line) {
    const char* cmd = strtok(line, " \t");
    const char* arg1 = strtok(nullptr, " \t");
    const char* arg2 = strtok(nullptr, " \t");
    const char* extra = strtok(nullptr, " \t");

    if (!cmd) {
        return;
    }

    if (strcmp(cmd, "HELLO") == 0 && !arg1) {
        Serial.println("HELLO");
        return;
    }

    if (strcmp(cmd, "STATUS") == 0 && !arg1) {
        Serial.printf("STATE,%s,%ld\n",
            modeNames[mode], motor.currentPosition());
        return;
    }

    if (strcmp(cmd, "STOP") == 0 && !arg1) {
        if (mode != IDLE) {
            finish("STOPPED");
        }

        Serial.println("OK, STOP");
        return;
    }

    if (mode != IDLE) {
        error("BUSY");
        return;
    }

    if (strcmp(cmd, "CAPTURE") == 0) {
        long duration;

        if (arg2 || !parseNumber(arg1, duration) ||
            duration < 100 || duration > 120000) {
            error("INVALID_DURATION");
            return;
        }

        captureEnd = nowUs() + duration * 1000ULL;
        start(CAPTURE);
        return;
    }

    bool isScan = strcmp(cmd, "SCAN") == 0;
    bool isJog = strcmp(cmd, "JOG") == 0;

    if (isScan || isJog) {
        long steps;
        long speed;

        if (extra || !parseNumber(arg1, steps) ||
            !parseNumber(arg2, speed)) {
            error("INVALID_ARGUMENTS");
            return;
        }

        if (steps == 0 || steps < -MAX_TRAVEL || steps > MAX_TRAVEL ||
            speed < 50 || speed > 600) {
            error("INVALID_RANGE");
            return;
        }

        long position = motor.currentPosition();

        if ((steps > 0 && position > LONG_MAX - steps) ||
            (steps < 0 && position < LONG_MIN - steps)) {
            error("POSITION_LIMIT");
            return;
        }

        motor.setMaxSpeed(speed);
        motor.enableOutputs();
        motor.move(steps);

        start(isScan ? SCAN : JOG);
        return;
    }

    error("UNKNOWN_COMMAND");
}

void pollHost() {
    static char line[64];
    static size_t length = 0;
    static bool overflow = false;

    for (int i = 0; i < 64 && Serial.available(); i++) {
        char ch = Serial.read();

        if (ch == '\r') {
            continue;
        }

        if (ch == '\n') {
            if (overflow) {
                error("LINE_TOO_LONG");
            } else {
                line[length] = '\0';
                command(line);
            }

            length = 0;
            overflow = false;
        } else if (length < sizeof(line) - 1) {
            line[length++] = ch;
        } else {
            overflow = true;
        }
    }
}

void setup() {
    Serial.begin(HOST_BAUD);

    sideSerial.setRxBufferSize(2048);
    topSerial.setRxBufferSize(2048);

    sideSerial.begin(LIDAR_BAUD, SERIAL_8N1, SIDE_RX, SIDE_TX);
    topSerial.begin(LIDAR_BAUD, SERIAL_8N1, TOP_RX, TOP_TX);

    motor.setAcceleration(ACCELERATION);
    motor.setMaxSpeed(250);
    motor.disableOutputs();

    Serial.println("HELLO");
    mode = IDLE;
}

void loop() {
    pollHost();

    motor.run();
    side.poll();

    motor.run();
    top.poll();

    if ((mode == SCAN || mode == JOG) && motor.distanceToGo() == 0) {
        finish("COMPLETE");
    }

    if (mode == CAPTURE && nowUs() >= captureEnd) {
        finish("COMPLETE");
    }
}
