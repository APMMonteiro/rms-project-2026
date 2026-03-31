#include <Servo.h>

// tune
const float LIFT_SAFE_HEIGHT = 20.0;
const float LIFT_PICKUP_HEIGHT = 50.0;
const float LIFT_DROP_HEIGHT = 50.0;
const float POS_SCREW_DROP = 0;
const float POS_SCREWS[] = {
    45.0f,
    60.0f,
    75.0f,
    90.0f,
    100.0f,
    110.0f,
};


// #define DEBUG true
#define DEBUG false
#define BAUD_RATE 115200
#define MAX_WORDS 5
#define MAX_WORD_LENGTH 10

#define EXTRA_GND_0 9
#define EXTRA_GND_1 6
#define EXTRA_GND_2 4

// servo stuff
#define PIN_SW 5
Servo sw_press;
const int POS_SW_CCW = 30;
const int POS_SW_NEUT = 90;
const int POS_SW_CW = 160;
const unsigned long SW_DELAY_US = 2000000;
int sw_curr_pos = POS_SW_NEUT;
unsigned long sw_return_time = 0;

// consts
const int TOTAL_SCREWS = 6;
const float LIFT_SCREW_HEIGHT = LIFT_DROP_HEIGHT + 1;

// linear stuff
float current_lift_pos_mm = 0.0;
const float MIN_LIMIT = 20.0;
const float MAX_LIMIT = 250.0;
const float MM_TO_DEG_RATIO = 45.0;

struct StepperState {
  int pin_dir;
  int pin_pulse;
  unsigned long step_interval;
  int microstep_multiplier;

  unsigned long steps_remaining;
  bool dir;
  bool active;

  unsigned long next_step_time;
  unsigned long pulse_end_time;
  bool pulse_high;
  float current_pos;
  float temp_add;
};

StepperState steppers[] = {
  // 360 interval seems to be minimum
  // pin dir, pin pulse, interval (us), microstep mult, rest dont touch
  { 12, 13, 4000, 2, 0, false, false, 0, 0, false },  // lead screw stepper
  { 11, 10, 4000, 2, 0, false, false, 0, 0, false },  // tower turn
  { 8, 7, 4000, 2, 0, false, false, 0, 0, false },    // turntable
};

enum StepperIndex {
  LIFT = 0,
  TOWER = 1,
  TURNTABLE = 2
};

const int NUM_STEPPERS = sizeof(steppers) / sizeof(steppers[0]);

enum ErrorCode {
  Ok = 0,
  InvalidInput,
  StepperAlreadyActive,
  ServoAlreadyActive
};

// state machine
enum MachineState {
  STOPPED,
  IDLE,
  MOVE_TO_PICKUP,
  LOWER_TO_PICKUP,
  RAISE_FROM_PICKUP,
  MOVE_TO_DROP,
  LOWER_TO_DROP,
  SCREW_IN,
  RAISE_FROM_DROP,
  INCREMENT_COUNT
};
MachineState current_state = STOPPED;
int screws_done = 0;

// serial stuff
const int SERIAL_BUFFER_SIZE = (MAX_WORD_LENGTH + 1) * MAX_WORDS;

void init_steppers() {
  for (int i = 0; i < NUM_STEPPERS; i++) {
    StepperState &s = steppers[i];

    pinMode(s.pin_dir, OUTPUT);
    pinMode(s.pin_pulse, OUTPUT);

    digitalWrite(s.pin_pulse, LOW);

    if (s.microstep_multiplier < 1) { s.microstep_multiplier = 1; }

    s.active = false;
    s.pulse_high = false;
    s.current_pos = 0;
  }
}

const char *get_error_name(ErrorCode code) {
  switch (code) {
    case Ok: return "Ok";
    case InvalidInput: return "InvalidInput";
    case StepperAlreadyActive: return "StepperAlreadyActive";
    case ServoAlreadyActive: return "ServoAlreadyActive";
    default: return "UnknownError";
  }
}

const char *get_stepper_name(StepperIndex index) {
  switch (index) {
    case LIFT: return "LIFT";
    case TOWER: return "TOWER";
    case TURNTABLE: return "TURNTABLE";
    default: return "UNKNOWN";
  }
}

const char *get_state_name(MachineState state) {
  switch (state) {
    case STOPPED: return "STOPPED";
    case IDLE: return "IDLE";
    case MOVE_TO_PICKUP: return "MOVE_TO_PICKUP";
    case LOWER_TO_PICKUP: return "LOWER_TO_PICKUP";
    case RAISE_FROM_PICKUP: return "RAISE_FROM_PICKUP";
    case MOVE_TO_DROP: return "MOVE_TO_DROP";
    case LOWER_TO_DROP: return "LOWER_TO_DROP";
    case SCREW_IN: return "SCREW_IN";
    case RAISE_FROM_DROP: return "RAISE_FROM_DROP";
    case INCREMENT_COUNT: return "INCREMENT_COUNT";
    default: return "UNKNOWN";
  }
}

bool floats_are_equal(float a, float b, float epsilon = 0.001f) {
  return fabs(a - b) < epsilon;
}

long degrees_to_steps(long degrees) {
  return (degrees * 5) / 9;
}

ErrorCode start_stepper(StepperIndex stepper_num, long degrees, int dir) {
  if (stepper_num < 0 || stepper_num >= NUM_STEPPERS) {
    Serial.println("Invalid stepper number");
    return InvalidInput;
  }

  StepperState &s = steppers[stepper_num];

  if (s.active == true) {
    Serial.println("Stepper already active");
    return StepperAlreadyActive;
  }

  if (dir == 1) {
    s.temp_add += (float)degrees;
  } else {
    s.temp_add -= (float)degrees;
  }

  unsigned long steps = degrees_to_steps(degrees) * s.microstep_multiplier;

  s.steps_remaining = steps;
  s.dir = dir;
  s.active = true;
  s.pulse_high = false;

  digitalWrite(s.pin_dir, dir ? HIGH : LOW);

  s.next_step_time = micros();

  char buffer[50];
  snprintf(buffer, sizeof(buffer),
           "Started stepper n=%s steps=%d dir=",
           get_stepper_name(stepper_num), steps);

  Serial.print(buffer);
  Serial.println(dir);  // idk why but have to print this separate
  return Ok;
}

ErrorCode goto_angle(StepperIndex stepper_num, float target_deg) {
  if (stepper_num < 1 || stepper_num >= NUM_STEPPERS) return InvalidInput;

  StepperState &s = steppers[stepper_num];

  float delta = target_deg - s.current_pos;
  if (abs(delta) < 0.01) return Ok;

  int direction = (delta >= 0);
  long degrees_to_move = (long)abs(delta);

  return start_stepper(stepper_num, degrees_to_move, direction);
}

void abort_stepper(StepperIndex stepper_num) {
  if (stepper_num < 0 || stepper_num >= NUM_STEPPERS) return;

  StepperState &s = steppers[stepper_num];

  s.active = false;
  s.steps_remaining = 0;
  s.pulse_high = false;

  digitalWrite(s.pin_pulse, LOW);

  char buffer[50];
  snprintf(buffer, sizeof(buffer),
           "Stopped stepper n=%d",
           stepper_num);
  Serial.println(buffer);
}

void handle_steppers(unsigned long now) {
  for (int i = 0; i < NUM_STEPPERS; i++) {
    StepperState &s = steppers[i];

    if (!s.active) continue;

    if (s.pulse_high && (long)(now - s.pulse_end_time) >= 0) {
      digitalWrite(s.pin_pulse, LOW);
      s.pulse_high = false;
      if (s.steps_remaining == 0) {
        s.active = false;
        s.current_pos += s.temp_add;
        Serial.println("Step done");
      }
      if (DEBUG) {
        char buffer[50];
        snprintf(buffer, sizeof(buffer),
                 "Stepped n=%d",
                 i);
        Serial.println(buffer);
      }
    }

    if (!s.pulse_high && s.steps_remaining > 0 && (long)(now - s.next_step_time) >= 0) {

      // Rising edge
      digitalWrite(s.pin_pulse, HIGH);
      s.pulse_high = true;

      s.pulse_end_time = now + (s.step_interval >> 1);
      s.next_step_time = now + s.step_interval;

      s.steps_remaining--;
    }
  }
}

ErrorCode linear_lift(float mm) {
  const float MM_TO_DEG_RATIO = 45;
  int direction = (mm >= 0);
  float distance = (mm < 0) ? -mm : mm;

  long degrees = (long)(distance * MM_TO_DEG_RATIO);
  if (degrees > 0) {
    ErrorCode err = start_stepper(LIFT, degrees, direction);
    if (err != Ok) {
      return err;
    } else {
      current_lift_pos_mm += mm;
      return Ok;
    }
  }
  return Ok;
}

ErrorCode goto_height(float target_mm) {
  if (target_mm < MIN_LIMIT) target_mm = MIN_LIMIT;
  if (target_mm > MAX_LIMIT) target_mm = MAX_LIMIT;

  float delta_mm = target_mm - current_lift_pos_mm;

  if (delta_mm == 0) return Ok;

  int direction = (delta_mm >= 0);
  float distance = (delta_mm < 0) ? -delta_mm : delta_mm;

  long degrees = (long)(distance * MM_TO_DEG_RATIO);

  if (degrees > 0) {
    ErrorCode err = start_stepper(LIFT, degrees, direction);
    if (err != Ok) {
      Serial.println("Didn't set height goal, stepper already active");
      return err;
    }
    current_lift_pos_mm = target_mm;
    return err;
  }
}

void done_setup() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(100);
    digitalWrite(LED_BUILTIN, LOW);
    delay(100);
  }

  Serial.println("RMS Ready");
}

void handle_serial_in() {
  char str[SERIAL_BUFFER_SIZE];
  int bytesRead = Serial.readBytesUntil('\n', str, SERIAL_BUFFER_SIZE - 1);
  str[bytesRead] = '\0';

  byte wordCount = 0;
  byte index = 0;
  byte wordIndex = 0;
  char words[MAX_WORDS][MAX_WORD_LENGTH];

  while (str[index] != '\0' && wordCount < MAX_WORDS) {
    if (str[index] != ' ') {
      if (wordIndex < MAX_WORD_LENGTH - 1) {
        words[wordCount][wordIndex++] = str[index];
      }
    } else {
      if (wordIndex > 0) {
        words[wordCount][wordIndex] = '\0';
        wordCount++;
        wordIndex = 0;
      }
    }
    index++;
  }

  if (wordIndex > 0 && wordCount < MAX_WORDS) {
    words[wordCount][wordIndex] = '\0';
    wordCount++;
  }

  decision(words);
  Serial.flush();
}

ErrorCode servo_goto(int pos) {
  if (sw_return_time != 0) {
    sw_curr_pos = pos;
    sw_press.write(pos);
    sw_return_time = micros() + SW_DELAY_US;
    return Ok;
  }
  return ServoAlreadyActive;
}

void handle_servo(unsigned long now) {
  if (sw_curr_pos != POS_SW_NEUT && (now >= sw_return_time)) {
    sw_curr_pos = POS_SW_NEUT;
    sw_press.write(POS_SW_NEUT);
    sw_return_time = 0;
  }
}

void run_state_machine() {
  static MachineState prev_state = current_state;

  if (current_state != prev_state) {
    Serial.print("State: ");
    Serial.print(get_state_name(prev_state));
    Serial.print(" -> ");
    Serial.println(get_state_name(current_state));

    prev_state = current_state;
  }

  bool lift_busy = steppers[LIFT].active;
  bool tower_busy = steppers[TOWER].active;
  bool either_busy = tower_busy || lift_busy;
  // bool turntable_busy = steppers[2].active;

  switch (current_state) {
    case STOPPED: return;

    case IDLE:
      if (!lift_busy && !floats_are_equal(current_lift_pos_mm, LIFT_SAFE_HEIGHT)) {
        print_err_if_not_ok(goto_height(LIFT_SAFE_HEIGHT));
      }
      if (!tower_busy && !floats_are_equal(steppers[TOWER].current_pos, POS_SCREW_DROP)) {
        print_err_if_not_ok(goto_angle(TOWER, POS_SCREW_DROP));
      }
      break;

    case MOVE_TO_PICKUP:
      if (either_busy) { break; }

      if (!floats_are_equal(steppers[TOWER].current_pos, POS_SCREWS[screws_done])) {
        print_err_if_not_ok(goto_angle(TOWER, POS_SCREWS[screws_done]));
      } else {
        current_state = LOWER_TO_PICKUP;
      }
      break;

    case LOWER_TO_PICKUP:
      if (either_busy) { break; }

      if (!floats_are_equal(current_lift_pos_mm, LIFT_PICKUP_HEIGHT)) {
        print_err_if_not_ok(goto_height(LIFT_PICKUP_HEIGHT));
      } else {
        current_state = RAISE_FROM_PICKUP;
      }
      break;

    case RAISE_FROM_PICKUP:
      if (either_busy) { break; }

      if (!floats_are_equal(current_lift_pos_mm, LIFT_SAFE_HEIGHT)) {
        print_err_if_not_ok(goto_height(LIFT_SAFE_HEIGHT));
      } else {
        current_state = MOVE_TO_DROP;
      }
      break;

    case MOVE_TO_DROP:
      if (either_busy) { break; }

      if (!floats_are_equal(steppers[TOWER].current_pos, POS_SCREW_DROP)) {
        print_err_if_not_ok(goto_angle(TOWER, POS_SCREW_DROP));
      } else {
        current_state = LOWER_TO_DROP;
      }
      break;

    case LOWER_TO_DROP:
      if (either_busy) { break; }

      if (!floats_are_equal(current_lift_pos_mm, LIFT_DROP_HEIGHT)) {
        print_err_if_not_ok(goto_height(LIFT_DROP_HEIGHT));
      } else {
        current_state = RAISE_FROM_DROP;
      }
      break;

    case SCREW_IN:
      if (either_busy) { break; }

      if (!floats_are_equal(current_lift_pos_mm, LIFT_SCREW_HEIGHT)) {
        servo_goto(POS_SW_CW);
        // should lower this slower but alas
        print_err_if_not_ok(goto_height(LIFT_SCREW_HEIGHT));
      } else {
        current_state = RAISE_FROM_DROP;
      }
      break;

    case RAISE_FROM_DROP:
      if (either_busy) { break; }

      if (!floats_are_equal(current_lift_pos_mm, LIFT_SAFE_HEIGHT)) {
        print_err_if_not_ok(goto_height(LIFT_SAFE_HEIGHT));
      } else {
        current_state = INCREMENT_COUNT;
      }
      break;

    case INCREMENT_COUNT:
      screws_done += 1;
      if (screws_done == TOTAL_SCREWS) {
        Serial.println("Done!");
        current_state = IDLE;
      }
      float next_pos = screws_done * 60;
      print_err_if_not_ok(goto_angle(TURNTABLE, next_pos));  // no need to wait for this one
      current_state = MOVE_TO_PICKUP;
      break;
  }
}

void setup() {
  Serial.begin(BAUD_RATE);

  pinMode(EXTRA_GND_0, OUTPUT);
  pinMode(EXTRA_GND_1, OUTPUT);
  pinMode(EXTRA_GND_2, OUTPUT);
  digitalWrite(EXTRA_GND_0, LOW);
  digitalWrite(EXTRA_GND_1, LOW);
  digitalWrite(EXTRA_GND_2, LOW);

  sw_press.attach(PIN_SW);

  init_steppers();
  done_setup();
}

void loop() {
  static unsigned long loops = 0;
  static unsigned long next1000 = 0;

  unsigned long now = micros();

  handle_steppers(now);
  handle_servo(now);
  run_state_machine();
  if (Serial.available() > 0) {
    handle_serial_in();
  }

  loops++;
  if (now >= next1000) {
    Serial.print("Loops/s: ");
    Serial.print(loops);
    Serial.print(", ActSteps: ");
    Serial.print(steppers[0].active);
    Serial.print(steppers[1].active);
    Serial.print(steppers[2].active);
    Serial.print(", LiftPos: ");
    Serial.print(current_lift_pos_mm);
    Serial.print(", Tower: ");
    Serial.print(steppers[TOWER].current_pos);
    Serial.print(", State: ");
    Serial.println(current_state);

    loops = 0;
    next1000 += 1000000;
  }
}

bool print_err_if_not_ok(ErrorCode err) {
  if (err != Ok) {
    Serial.print("Error: ");
    Serial.println(get_error_name(err));
    return false;
  }
  return true;
}

void decision(char input[][MAX_WORD_LENGTH]) {
  String msg;
  if (!strcmp(input[0], "step")) {
    int stepper = atoi(input[1]);
    int deg = atoi(input[2]);
    int dir = atoi(input[3]);
    ErrorCode err = start_stepper(stepper, deg, dir);
    print_err_if_not_ok(err);
  }

  else if (!strcmp(input[0], "stop")) {
    current_state = STOPPED;
    int stepper = atoi(input[1]);
    for (int i = 0; i < NUM_STEPPERS; i++) {
      abort_stepper(stepper);
    }
    sw_press.write(90);
    Serial.println("Stopping all");
  }

  else if (!strcmp(input[0], "idle")) {
    current_state = IDLE;
  }

  else if (!strcmp(input[0], "start")) {
    if (current_state == IDLE) {
      current_state = MOVE_TO_PICKUP;
      Serial.println("Starting state machine");
    } else if (current_state == STOPPED) {
      Serial.println("Run 'idle' first to home the machine");
    } else {
      Serial.println("Already running");
    }
  }

  else if (!strcmp(input[0], "servo")) {
    int pos = atoi(input[1]);
    ErrorCode err = servo_goto(pos);
    if (print_err_if_not_ok(err)) {
      Serial.print("Servo to ");
      Serial.println(pos);
    }
  }

  else if (!strcmp(input[0], "linearrel")) {
    int dist_mm = atoi(input[1]);
    ErrorCode err = linear_lift(dist_mm);
    if (print_err_if_not_ok(err)) {
      Serial.print("Moving linear by ");
      Serial.println(dist_mm);
    }
  }

  else if (!strcmp(input[0], "linear")) {
    int goal = atoi(input[1]);
    ErrorCode err = goto_height(goal);
    if (print_err_if_not_ok(err)) {
      Serial.print("Moving linear to ");
      Serial.println(goal);
    }
  }

  else if (!strcmp(input[0], "gotoangle")) {
    int stepper = atoi(input[1]);
    int deg = atoi(input[2]);
    ErrorCode err = goto_angle(stepper, deg);
    if (print_err_if_not_ok(err)) {
      Serial.print("Moving to ");
      Serial.println(deg);
    }
  }

  else {
    Serial.println("Usage: 'stop' - stops everything");
    Serial.println("Usage: 'idle' - homes the motors");
    Serial.println("Usage: 'start' - starts the state machine");
    Serial.println("==================================");
    Serial.println("Usage: 'servo <angle>' - moves servo to angle for 2s");
    Serial.println("Usage: 'step <idx> <deg> <dir>' - manual movement of stepper");
    Serial.println("Usage: 'gotoangle <idx> <deg>' - absolute angle");
    Serial.println("Usage: 'linearrel <mm>' - relative motion");
    Serial.println("Usage: 'linear <mm>' - absolute position");
    Serial.println("dir: 0-cw 1-ccw");
  }
}