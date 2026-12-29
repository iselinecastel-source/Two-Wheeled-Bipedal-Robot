#include <Arduino.h>
#include "black_box.h"

const uint32_t AFTER_EVENT = 5000;     // [ms]
const int FAST_LINES = 480;            // 24 s of movement
const int SLOW_LINES = 120;            // 2 min
const int EVENT_LINES = 64;
const int FIRST_EVENTS = 24;           // the ones of the startup are never replaced

// 16-bit numbers (3 digits, like float16 in Python) take half the memory
template <typename Values>
struct Line {
  static const int COUNT = sizeof(Values) / sizeof(float);
  uint32_t time;                       // since the startup [ms]
  uint16_t values[COUNT];
} __attribute__((packed));

struct Event {
  uint32_t time;
  char text[100];
} __attribute__((packed));

// The oldest line is replaced when the memory is full
template <typename Item>
struct Ring {
  Item *items = nullptr;
  int size = 0, count = 0, next = 0;

  void init(int wanted) {
    while (!items && wanted >= 16) {
      items = static_cast<Item *>(malloc(wanted * sizeof(Item)));
      size = items ? wanted : 0;
      wanted /= 2;                     // not enough memory: keeps less
    }
  }
  Item *add() {
    if (!items)
      return nullptr;
    Item *item = &items[next];
    next = (next + 1) % size;
    count = min(count + 1, size);
    return item;
  }
  Item &oldest(int i) { return items[(next - count + i + size) % size]; }
  void clear() { count = next = 0; }
};

static Ring<Line<LogFast>> fast;
static Ring<Line<LogSlow>> slow;
static Ring<Event> first_events, last_events;
static uint32_t last_event = 0;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static uint16_t to_half(float value) {
  uint32_t bits;
  memcpy(&bits, &value, 4);
  uint16_t sign = bits >> 16 & 0x8000;
  if (isnan(value))
    return 0x7E00;
  value = fabsf(value);
  if (value >= 65504)
    return sign | 0x7BFF;              // highest number possible
  if (value < 6.104e-5f)
    return sign | (uint16_t)lroundf(value * 16777216.0f);
  bits = (bits & 0x7FFFFFFF) + 0x1000;   // rounded
  return sign | (uint16_t)((bits >> 13) - (112 << 10));
}

template <typename Values>
static void add_line(Ring<Line<Values>> &ring, const Values &values) {
  Line<Values> *line = ring.add();
  if (!line)
    return;
  line->time = millis();
  const float *numbers = reinterpret_cast<const float *>(&values);
  for (int i = 0; i < Line<Values>::COUNT; i++)
    line->values[i] = to_half(numbers[i]);
}

void black_box_init() {
  first_events.init(FIRST_EVENTS);
  last_events.init(EVENT_LINES - FIRST_EVENTS);
  slow.init(SLOW_LINES);
  fast.init(FAST_LINES);
}

void black_box_event(const char *text) {
  if (!text[0])
    return;
  portENTER_CRITICAL(&lock);
  Event *event = first_events.count < first_events.size ? first_events.add() : last_events.add();
  if (event) {
    event->time = millis();
    strlcpy(event->text, text, sizeof(event->text));
  }
  last_event = millis();
  portEXIT_CRITICAL(&lock);
}

bool black_box_wanted(bool moving) {
  static int calls = 0;
  if (!moving && millis() - last_event > AFTER_EVENT)
    return false;
  return ++calls % 5 == 0;
}

void black_box_fast(const LogFast &values) {
  add_line(fast, values);
}

void black_box_slow(const LogSlow &values) {
  add_line(slow, values);
}

void black_box_send(bool (*send)(uint8_t type, const void *data, uint16_t length)) {
  for (auto *events : {&first_events, &last_events})
    for (int i = 0; i < events->count; i++) {
      Event &event = events->oldest(i);
      if (!send(BEFORE_EVENT, &event, 4 + strlen(event.text)))
        return;
    }
  for (int i = 0; i < slow.count; i++)
    if (!send(BEFORE_SLOW, &slow.oldest(i), sizeof(Line<LogSlow>)))
      return;
  for (int i = 0; i < fast.count; i++)
    if (!send(BEFORE_FAST, &fast.oldest(i), sizeof(Line<LogFast>)))
      return;
  uint32_t now = millis();
  if (!send(BEFORE_END, &now, 4))
    return;

  portENTER_CRITICAL(&lock);
  first_events.clear();
  last_events.clear();
  portEXIT_CRITICAL(&lock);
  slow.clear();
  fast.clear();
}
