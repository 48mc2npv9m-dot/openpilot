// Visits every reachable state of the MADS safety code and compares it with a separately written rule:
// steering is allowed only if the driver asked for it (ACC main on, ACC engaged, MADS button) after the last event that ends it
// (ACC main off, steering disengage, brake in "disengage", third missed heartbeat, lost CAN messages), and never while braking in "pause".
//
// Usage: mads_all_states <inputs 0-2> <mode 0-3>, exit code 0: nothing forbidden, 1: forbidden states, 2: the walk is not complete
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "opendbc/safety/sunnypilot/mads_declarations.h"

void set_mads_params(bool enable_mads, bool disengage_lateral_on_brake, bool pause_lateral_on_brake);
void tick_mads_state(bool vm, bool acc_main, bool op_allowed, bool braking, bool steering_disengage);

#define HASH_SIZE (1U << 22)

typedef struct {
  // code under test
  MADSState mads;
  bool allowed;
  uint32_t mismatches;
  // inputs
  bool main_on, acc, brake, steer_dis;
  int button;
  // rule: a request is valid
  bool requested;
} State;

typedef struct {
  State s;
  int32_t parent;
  int32_t next;
  int event;
} Node;

static Node *nodes;
static int32_t *table;
static int count, capacity;

static void save(State *s) {
  memcpy(&s->mads, &m_mads_state, sizeof(MADSState));
  s->allowed = controls_allowed_lateral;
  // the counter can grow without limit while only ">= 3" matters: 3 stands for 3 and more
  s->mismatches = (heartbeat_engaged_mads_mismatches > 3U) ? 3U : heartbeat_engaged_mads_mismatches;
}

static void load(const State *s) {
  memcpy(&m_mads_state, &s->mads, sizeof(MADSState));
  controls_allowed_lateral = s->allowed;
  heartbeat_engaged_mads_mismatches = s->mismatches;
  mads_button_press = (ButtonState)s->button;
}

static void add(const State *s, int parent, int event) {
  uint64_t h = 1469598103934665603ULL;
  for (size_t i = 0; i < sizeof(State); i++) {
    h = (h ^ ((const uint8_t *)s)[i]) * 1099511628211ULL;
  }
  uint32_t slot = (uint32_t)(h ^ (h >> 32)) & (HASH_SIZE - 1U);
  for (int i = table[slot]; i >= 0; i = nodes[i].next) {
    if (memcmp(&nodes[i].s, s, sizeof(State)) == 0) {
      return;
    }
  }
  if (count == capacity) {
    capacity = (capacity == 0) ? 65536 : (capacity * 2);
    nodes = realloc(nodes, sizeof(Node) * (size_t)capacity);
    if (nodes == NULL) {
      exit(2);
    }
  }
  memcpy(&nodes[count].s, s, sizeof(State));
  nodes[count].parent = parent;
  nodes[count].event = event;
  nodes[count].next = table[slot];
  table[slot] = count;
  count++;
}

static void print_path(int i) {
  if (nodes[i].parent >= 0) {
    print_path(nodes[i].parent);
    const State *s = &nodes[i].s;
    const char *event = (nodes[i].event == 0) ? "heartbeat MADS off" : (nodes[i].event == 1) ? "heartbeat MADS on" : (nodes[i].event == 2) ? "messages lost" : "message";
    printf("  %-18s main %d, acc %d, brake %d, steering disengage %d, button %2d: %s\n",
           event, s->main_on, s->acc, s->brake, s->steer_dis, s->button, s->allowed ? "allowed" : "blocked");
  }
}

int main(int argc, char **argv) {
  if (argc != 3) {
    return 2;
  }
  // 0: the messages of the PSA Expert, main and ACC in one message, the brake in another
  // 1: the same, also with ACC engaged while main is off
  // 2: any brand, with or without a MADS button, any number of signals change in the same instant
  const int inputs = atoi(argv[1]);
  // 0: remain active, 1: disengage on brake, 2: pause on brake, 3: MADS off
  const int mode = atoi(argv[2]);

  table = malloc(sizeof(int32_t) * HASH_SIZE);
  if (table == NULL) {
    return 2;
  }
  memset(table, 0xff, sizeof(int32_t) * HASH_SIZE);

  for (int button = -1; button <= ((inputs == 2) ? 0 : -1); button++) {
    State s;
    memset(&s, 0, sizeof(s));
    memset(&m_mads_state, 0, sizeof(m_mads_state));
    heartbeat_engaged_mads_mismatches = 0U;
    mads_button_press = (ButtonState)button;
    set_mads_params(mode != 3, mode == 1, mode == 2);
    tick_mads_state(false, false, false, false, false);
    s.button = button;
    save(&s);
    add(&s, -1, 0);
  }

  for (int i = 0; i < count; i++) {
    for (int event = 0; event < 35; event++) {
      State s;
      memcpy(&s, &nodes[i].s, sizeof(s));
      load(&s);

      if (event < 2) {
        // 1 Hz, does openpilot report MADS engaged
        bool third = (event == 0) && s.allowed && (s.mismatches >= 2U);
        heartbeat_engaged_mads = event == 1;
        mads_heartbeat_engaged_check();
        s.requested = s.requested && !third;
      } else if (event == 2) {
        mads_exit_controls(MADS_DISENGAGE_REASON_LAG);
        s.requested = false;
      } else {
        const int x = event - 3;
        const bool main_on = (x & 1) != 0;
        const bool acc = (x & 2) != 0;
        const bool brake = (x & 4) != 0;
        const bool steer_dis = (x & 8) != 0;
        const int button = (s.button < 0) ? -1 : ((x >> 4) & 1);
        if ((s.button < 0) && ((x & 16) != 0)) {
          continue;
        }
        if (inputs < 2) {
          // the brake ends ACC, it does not start it or change main
          const bool other_message = (main_on != s.main_on) || (acc && !s.acc);
          if (steer_dis || (other_message && (brake != s.brake)) || ((inputs == 0) && acc && !main_on)) {
            continue;
          }
        }

        const bool request = (main_on && !s.main_on) || (acc && !s.acc) || ((button == 1) && (s.button != 1));
        const bool end = (steer_dis && !s.steer_dis) || ((mode == 1) && brake && !s.brake);
        if (!main_on && s.main_on) {
          s.requested = false;
        } else if (request) {
          s.requested = true;
        } else if (end) {
          s.requested = false;
        } else {
        }

        mads_button_press = (ButtonState)button;
        tick_mads_state(false, main_on, acc, brake, steer_dis);
        s.main_on = main_on;
        s.acc = acc;
        s.brake = brake;
        s.steer_dis = steer_dis;
        s.button = button;
      }
      save(&s);
      add(&s, i, event);
    }
  }

  int allowed = 0;
  int forbidden = 0;
  int missing = 0;
  for (int i = 0; i < count; i++) {
    const State *s = &nodes[i].s;
    const bool may_steer = (mode != 3) && s->requested && !((mode == 2) && s->brake);
    allowed += s->allowed ? 1 : 0;
    if (s->allowed && !may_steer) {
      if (forbidden == 0) {
        printf("forbidden, shortest way there:\n");
        print_path(i);
      }
      forbidden++;
    }
    if (!s->allowed && may_steer) {
      missing++;
    }
  }
  printf("states %d allowed %d forbidden %d requested_but_blocked %d\n", count, allowed, forbidden, missing);
  return (forbidden == 0) ? 0 : 1;
}
