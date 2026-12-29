#include <Arduino.h>
#include <Preferences.h>
#include "settings.h"

const uint32_t VERSION = 1;              // change it when the structure changes: old values are ignored
const float MAX_SPEED_LIMIT = 1.7f;      // half of the limit of the angle loop [km/h]
const uint32_t SAVE_DELAY = 1000;        // after the last change [ms]

struct Settings {
  uint32_t version = VERSION;
  Gains base = {6, 16, 0.2f, 0.4f, 0.15f, 1.5f};   // the robot balances and recovers from a push with these
  float max_speed = 1;
  bool custom[ZERO_COUNT] = {};
  Gains at[ZERO_COUNT] = {};
};
static Settings settings;
static bool unsaved = false;
static uint32_t last_change = 0;         // millis()

static const char *const NAMES[GAIN_COUNT] = {"AP", "AI", "AD", "VP", "VI", "HS"};
static const float MINIMUMS[GAIN_COUNT] = {0, 0, 0, 0, 0, 1};
// Hip stiffness: measured on the robot, the hip motors are calm at 2, start to vibrate at 2.5 (60 Hz), and
// at 3.5 the vibration grows until the gyroscope makes the wheels shake too
static const float MAXIMUMS[GAIN_COUNT] = {30, 60, 1, 3, 3, 2};

static float *numbers(Gains &gains) {
  return reinterpret_cast<float *>(&gains);
}

static bool valid(Settings &read) {
  read.base.HS = min(read.base.HS, MAXIMUMS[GAIN_COUNT - 1]);   // saved before this limit existed
  for (Gains &gains : read.at)
    gains.HS = min(gains.HS, MAXIMUMS[GAIN_COUNT - 1]);
  if (read.version != VERSION || !(read.max_speed >= 0 && read.max_speed <= MAX_SPEED_LIMIT))
    return false;
  for (int i = -1; i < ZERO_COUNT; i++) {
    if (i >= 0 && !read.custom[i])
      continue;
    const float *gains = numbers(i < 0 ? read.base : read.at[i]);
    for (int j = 0; j < GAIN_COUNT; j++)
      if (!(gains[j] >= MINIMUMS[j] && gains[j] <= MAXIMUMS[j]))
        return false;
  }
  return true;
}

void settings_load() {
  Preferences memory;
  Settings read;
  memory.begin("robot", true);
  if (memory.getBytesLength("settings") == sizeof(read) &&
      memory.getBytes("settings", &read, sizeof(read)) == sizeof(read) && valid(read))
    settings = read;
  memory.end();
}

void settings_save() {
  if (!unsaved || millis() - last_change < SAVE_DELAY)
    return;
  Preferences memory;
  memory.begin("robot", false);
  if (memory.putBytes("settings", &settings, sizeof(settings)) == sizeof(settings))
    unsaved = false;
  memory.end();
}

bool settings_unsaved() {
  return unsaved;
}

static void set_number(float &number, const char *text, float minimum, float maximum) {
  float value = atof(text);
  if (text[0] == '+' || text[0] == '-')   // relative change
    value += number;
  value = roundf(value * 1000) / 1000;
  number = constrain(value, minimum, maximum);
  unsaved = true;
  last_change = millis();
}

bool settings_command(const char *command) {
  if (strncmp(command, "KM", 2) == 0 && command[2]) {
    set_number(settings.max_speed, command + 2, 0, MAX_SPEED_LIMIT);
    return true;
  }

  int index = -1;   // base gains
  if (command[0] == 'G' && command[1] >= '0' && command[1] < '0' + ZERO_COUNT && command[2] == ':') {
    index = command[1] - '0';
    command += 3;
    if (strcmp(command, "BASE") == 0) {
      settings.custom[index] = false;
      unsaved = true;
      last_change = millis();
      return true;
    }
  }

  for (int i = 0; i < GAIN_COUNT; i++) {
    if (strncmp(command, NAMES[i], 2) != 0 || !command[2])
      continue;
    if (index >= 0 && !settings.custom[index]) {
      settings.at[index] = settings.base;
      settings.custom[index] = true;
    }
    float *gains = numbers(index < 0 ? settings.base : settings.at[index]);
    set_number(gains[i], command + 2, MINIMUMS[i], MAXIMUMS[i]);
    return true;
  }
  return false;
}

Gains settings_gains(float height) {
  float position = isnan(height) ? 0 : constrain(height / ZERO_STEP, 0.0f, (float)(ZERO_COUNT - 1));
  int below = min((int)position, ZERO_COUNT - 2);
  float ratio = position - below;
  Gains low = settings.custom[below] ? settings.at[below] : settings.base;
  Gains high = settings.custom[below + 1] ? settings.at[below + 1] : settings.base;
  for (int i = 0; i < GAIN_COUNT; i++)
    numbers(low)[i] += ratio * (numbers(high)[i] - numbers(low)[i]);
  return low;
}

const Gains &settings_base() {
  return settings.base;
}

const Gains *settings_custom(int index) {
  return settings.custom[index] ? &settings.at[index] : nullptr;
}

float settings_max_speed() {
  return settings.max_speed;
}
