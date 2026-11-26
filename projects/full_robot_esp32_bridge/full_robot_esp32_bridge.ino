/*
  SpotMicro full-robot ESP32/PCA9685 serial firmware.

  PCA9685 channel mapping:
    0  RF_3 / right-front knee
    1  RF_2 / right-front hip
    2  RF_1 / right-front shoulder
    3  RB_3 / right-back knee
    4  RB_2 / right-back hip
    5  RB_1 / right-back shoulder
    6  LB_3 / left-back knee
    7  LB_2 / left-back hip
    8  LB_1 / left-back shoulder
    9  LF_3 / left-front knee
    10 LF_2 / left-front hip
    11 LF_1 / left-front shoulder

  Serial commands at 115200 baud:
    set <channel> <microseconds>
    center <channel>
    off <channel>
    offall
    channels
    help

  All outputs are OFF at boot. The 500..2500 us range is a broad commissioning
  envelope, not a verified safe range for any particular servo or leg.
*/

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <errno.h>
#include <stdlib.h>
#include <string.h>

Adafruit_PWMServoDriver pca9685(0x40);

constexpr uint8_t I2C_SDA = 21;
constexpr uint8_t I2C_SCL = 22;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint16_t PWM_FREQUENCY_HZ = 50;
constexpr uint16_t COMMISSIONING_MIN_US = 500;
constexpr uint16_t CENTER_US = 1500;
constexpr uint16_t COMMISSIONING_MAX_US = 2500;
constexpr size_t CHANNEL_COUNT = 12;
constexpr size_t INPUT_BUFFER_SIZE = 64;

struct ServoChannel {
  uint8_t channel;
  const char* name;
};

const ServoChannel SERVO_CHANNELS[CHANNEL_COUNT] = {
  {0,  "RF_3/right-front knee"},
  {1,  "RF_2/right-front hip"},
  {2,  "RF_1/right-front shoulder"},
  {3,  "RB_3/right-back knee"},
  {4,  "RB_2/right-back hip"},
  {5,  "RB_1/right-back shoulder"},
  {6,  "LB_3/left-back knee"},
  {7,  "LB_2/left-back hip"},
  {8,  "LB_1/left-back shoulder"},
  {9,  "LF_3/left-front knee"},
  {10, "LF_2/left-front hip"},
  {11, "LF_1/left-front shoulder"}
};

char inputLine[INPUT_BUFFER_SIZE];
size_t inputLength = 0;
bool inputOverflow = false;

bool parseInteger(const char* text, long& value) {
  if (text == nullptr || *text == '\0') {
    return false;
  }

  errno = 0;
  char* end = nullptr;
  const long parsed = strtol(text, &end, 10);
  if (errno == ERANGE || end == text || *end != '\0') {
    return false;
  }

  value = parsed;
  return true;
}

bool parseChannel(const char* text, uint8_t& channel) {
  long parsed = 0;
  if (!parseInteger(text, parsed) || parsed < 0 ||
      parsed >= static_cast<long>(CHANNEL_COUNT)) {
    return false;
  }

  channel = static_cast<uint8_t>(parsed);
  return true;
}

void disableChannel(uint8_t channel) {
  pca9685.setPWM(channel, 0, 0);
}

void disableAllChannels() {
  for (const ServoChannel& servo : SERVO_CHANNELS) {
    disableChannel(servo.channel);
  }
}

void printChannels() {
  Serial.println("PCA9685 channel map:");
  for (const ServoChannel& servo : SERVO_CHANNELS) {
    Serial.printf("  ch%u: %s\n",
                  static_cast<unsigned>(servo.channel), servo.name);
  }
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  set <channel> <usec>  set one channel (500..2500 us)");
  Serial.println("  center <channel>      command 1500 us on one channel");
  Serial.println("  off <channel>         turn off pulses on one channel");
  Serial.println("  offall                turn off pulses on all 12 channels");
  Serial.println("  channels              print the channel map");
  Serial.println("  help                  print this help");
  Serial.println("WARNING: pulse bounds are commissioning limits, not verified servo limits.");
}

void processCommand(char* line) {
  char* savePointer = nullptr;
  char* verb = strtok_r(line, " \t", &savePointer);
  if (verb == nullptr) {
    return;
  }

  if (strcmp(verb, "help") == 0) {
    if (strtok_r(nullptr, " \t", &savePointer) != nullptr) {
      Serial.println("ERR help takes no arguments");
      return;
    }
    printHelp();
    return;
  }

  if (strcmp(verb, "channels") == 0) {
    if (strtok_r(nullptr, " \t", &savePointer) != nullptr) {
      Serial.println("ERR channels takes no arguments");
      return;
    }
    printChannels();
    return;
  }

  if (strcmp(verb, "offall") == 0) {
    if (strtok_r(nullptr, " \t", &savePointer) != nullptr) {
      Serial.println("ERR offall takes no arguments");
      return;
    }
    disableAllChannels();
    Serial.println("All 12 channels OFF");
    return;
  }

  char* channelText = strtok_r(nullptr, " \t", &savePointer);
  uint8_t channel = 0;
  if (!parseChannel(channelText, channel)) {
    Serial.println("ERR channel must be an integer from 0 to 11");
    return;
  }

  if (strcmp(verb, "off") == 0) {
    if (strtok_r(nullptr, " \t", &savePointer) != nullptr) {
      Serial.println("ERR usage: off <channel>");
      return;
    }
    disableChannel(channel);
    Serial.printf("ch%u %s OFF\n",
                  static_cast<unsigned>(channel), SERVO_CHANNELS[channel].name);
    return;
  }

  if (strcmp(verb, "center") == 0) {
    if (strtok_r(nullptr, " \t", &savePointer) != nullptr) {
      Serial.println("ERR usage: center <channel>");
      return;
    }
    pca9685.writeMicroseconds(channel, CENTER_US);
    Serial.printf("ch%u %s = %u us\n",
                  static_cast<unsigned>(channel),
                  SERVO_CHANNELS[channel].name,
                  static_cast<unsigned>(CENTER_US));
    return;
  }

  if (strcmp(verb, "set") == 0) {
    char* pulseText = strtok_r(nullptr, " \t", &savePointer);
    if (pulseText == nullptr ||
        strtok_r(nullptr, " \t", &savePointer) != nullptr) {
      Serial.println("ERR usage: set <channel> <usec>");
      return;
    }

    long pulseUs = 0;
    if (!parseInteger(pulseText, pulseUs) ||
        pulseUs < COMMISSIONING_MIN_US ||
        pulseUs > COMMISSIONING_MAX_US) {
      Serial.printf("ERR pulse must be an integer from %u to %u us\n",
                    static_cast<unsigned>(COMMISSIONING_MIN_US),
                    static_cast<unsigned>(COMMISSIONING_MAX_US));
      return;
    }

    pca9685.writeMicroseconds(channel, static_cast<uint16_t>(pulseUs));
    Serial.printf("ch%u %s = %ld us\n",
                  static_cast<unsigned>(channel),
                  SERVO_CHANNELS[channel].name,
                  pulseUs);
    return;
  }

  Serial.println("ERR unknown command; enter help");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire.begin(I2C_SDA, I2C_SCL);

  if (!pca9685.begin()) {
    Serial.println("ERROR: PCA9685 at 0x40 did not respond");
    while (true) {
      delay(1000);
    }
  }

  pca9685.setPWMFreq(PWM_FREQUENCY_HZ);
  delay(10);
  disableAllChannels();

  Serial.println("SpotMicro 12-channel ESP32 bridge ready; all outputs are OFF.");
  printChannels();
  printHelp();
}

void loop() {
  while (Serial.available() > 0) {
    const char input = static_cast<char>(Serial.read());

    if (input == '\r') {
      continue;
    }

    if (input == '\n') {
      if (inputOverflow) {
        Serial.println("ERR command line too long");
      } else if (inputLength > 0) {
        inputLine[inputLength] = '\0';
        processCommand(inputLine);
      }
      inputLength = 0;
      inputOverflow = false;
      continue;
    }

    if (!inputOverflow) {
      if (inputLength < INPUT_BUFFER_SIZE - 1) {
        inputLine[inputLength++] = input;
      } else {
        inputOverflow = true;
      }
    }
  }
}
