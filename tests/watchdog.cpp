#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <string>

#define F(x) x
struct {
  std::string input;
  bool available() { return !input.empty(); }
  char read() { char c = input.front(); input.erase(0, 1); return c; }
  template<class... T> void print(T...) {}
  template<class... T> void println(T...) {}
} Serial;

unsigned long now_ms, last_cmd_time, last_control_time, last_telemetry_time;
unsigned long millis() { return now_ms; }
const unsigned long CMD_TIMEOUT_MS = 2000, CONTROL_PERIOD_MS = 20, TELEMETRY_PERIOD_MS = 100;
const float SPEED_MAX = 1, STEERING_MAX = 0.5;
char buf[64];
int buf_idx;
float cmd_speed, cmd_steering, filtered_speed_mps, last_signed_pwm, measured_speed_mps;
float heading_rad, target_heading_rad;
bool heading_locked;
long encoder_ticks, prev_encoder_ticks;
void interrupts() {}
void noInterrupts() {}
void publishTelemetry() {}
void updateHeading(float) {}
void updateMeasuredSpeed(float) {}
void applyMotorClosedLoop() {}
void applySteering() {}
void parseCommand(const char*);
void loop();

void tick(unsigned long ms, std::string input) {
  now_ms += ms;
  Serial.input = input;
  loop();
}

int main() {
  tick(10, "SPD:0.500,STR:-0.250\r\n");
  assert(cmd_speed == 0.5 && cmd_steering == -0.25);
  tick(1900, "SPD:-0.25,STR:0\n");
  tick(200, "");
  assert(cmd_speed == -0.25 && cmd_steering == 0);
  tick(1801, "");
  assert(cmd_speed == 0);

  for (std::string bad : {"other\n", "STR:0\n", "SPD:0.7\n", "R\n",
                          "SPD:1.1,STR:0\n", "SPD:0,STR:0.6\n",
                          "SPD:,STR:0\n", "SPD:1,STR:\n", "SPD:nan,STR:0\n",
                          "SPD:1,STR:inf\n", "SPD:0,STR:0x\n", "SPD:1,STR:0,STR:1\n"}) {
    tick(10, "SPD:0.5,STR:0.25\n");
    tick(1900, bad);
    assert(cmd_speed == 0.5 && cmd_steering == 0.25);
    tick(101, "");
    assert(cmd_speed == 0 && cmd_steering == 0);
  }
  tick(10, "SPD:1,STR:" + std::string(60, '0') + "\n");
  assert(cmd_speed == 0);
  tick(10, std::string("SPD:1,STR:0") + '\0' + "junk\n");
  assert(cmd_speed == 0);
  tick(10, "SPD:1,STR:0");
  assert(cmd_speed == 0);
  tick(10, "\n");
  assert(cmd_speed == 1);
}
