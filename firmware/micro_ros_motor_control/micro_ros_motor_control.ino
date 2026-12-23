/* micro-ROS dual motor speed controller - ESP32 38-pin, Arduino core 3.x
   Transport: USB serial, 115200 baud.   Node: /motor_controller
   SUB /wheel_cmd    std_msgs/Float32MultiArray  data: [left, right] in rad/s
   PUB /wheel_states sensor_msgs/JointState      position [rad], velocity [rad/s], 50 Hz, best effort
   Motors stop if no command arrives for 500 ms or the agent is lost.
   Gains come from motor_pid_tuner (measured with the wheels off the ground). */
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <sensor_msgs/msg/joint_state.h>
#include "driver/pulse_cnt.h"
// clock_fix.cpp (second tab) is required: it repairs the micro-ROS clock on core 3.x

// ---- Board ----
#define L_IN1 27
#define L_IN2 14
#define R_IN1 25
#define R_IN2 26
#define L_A 34
#define L_B 35
#define R_A 39
#define R_B 36
#define L_MOTOR_INV 1
#define R_MOTOR_INV 1
#define L_ENC_INV   0
#define R_ENC_INV   1

#define COUNTS_PER_REV 1496.0f                      // 374 PPR (gearbox included) x 4
#define RAD_PER_COUNT  (6.2831853f / COUNTS_PER_REV)
#define CMD_TIMEOUT_MS 500
#define PWM_HZ   20000
#define PWM_BITS 10
#define PWM_MAX  1023
#define TS       0.005f                             // 200 Hz control loop
#define TREF     0.04f
#define WIN      4
const float VREF = 5729.0f;                         // counts/s, normalises the gains and caps the speed

struct Motor {
  int in1, in2, a, b; bool minv, einv;
  float kp, ki, kd, ks, kv, tau;
  pcnt_unit_handle_t pcnt;
  long hist[WIN]; int hi; float integ, prevN, r, rd1, rd2;
  volatile float target, speed; volatile long pos;  // counts/s, counts/s, counts
};
Motor M[2] = {
  //                                                    kp     ki      kd   ks       kv           tau
  {L_IN1, L_IN2, L_A, L_B, L_MOTOR_INV, L_ENC_INV, /*L*/0.407f, 17.44f, 0.0f, 0.0992f, 0.00013189f, 0.035f},
  {R_IN1, R_IN2, R_A, R_B, R_MOTOR_INV, R_ENC_INV, /*R*/0.668f, 19.32f, 0.0f, 0.0887f, 0.00014027f, 0.030f}};
volatile uint32_t lastCmd = 0; volatile bool linkUp = false;

void drive(Motor &m, float u) {
  u = constrain(u, -1.0f, 1.0f); if (m.minv) u = -u;
  int d = (int)(fabsf(u) * PWM_MAX + 0.5f);
  if (u >= 0) { ledcWrite(m.in2, 0); ledcWrite(m.in1, d); }
  else        { ledcWrite(m.in1, 0); ledcWrite(m.in2, d); }
}
long counts(Motor &m) { int c = 0; pcnt_unit_get_count(m.pcnt, &c); return m.einv ? -c : c; }

void setupEnc(Motor &m) {
  pinMode(m.a, INPUT); pinMode(m.b, INPUT);
  pcnt_unit_config_t uc = {}; uc.low_limit = -32000; uc.high_limit = 32000; uc.flags.accum_count = 1;
  ESP_ERROR_CHECK(pcnt_new_unit(&uc, &m.pcnt));
  pcnt_glitch_filter_config_t f = {}; f.max_glitch_ns = 1000;
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(m.pcnt, &f));
  pcnt_channel_handle_t ca, cb;
  pcnt_chan_config_t c1 = {}; c1.edge_gpio_num = m.a; c1.level_gpio_num = m.b;
  pcnt_chan_config_t c2 = {}; c2.edge_gpio_num = m.b; c2.level_gpio_num = m.a;
  ESP_ERROR_CHECK(pcnt_new_channel(m.pcnt, &c1, &ca));
  ESP_ERROR_CHECK(pcnt_new_channel(m.pcnt, &c2, &cb));
  pcnt_channel_set_edge_action(ca, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(ca, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(cb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(cb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_unit_add_watch_point(m.pcnt, 32000); pcnt_unit_add_watch_point(m.pcnt, -32000);
  pcnt_unit_enable(m.pcnt); pcnt_unit_clear_count(m.pcnt); pcnt_unit_start(m.pcnt);
}

float pidStep(Motor &m, float ref) {
  float dr = (ref - m.r) / TREF; m.r += dr * TS;
  float rd = m.rd2; m.rd2 = m.rd1; m.rd1 = m.r;
  float n = m.speed / VREF;
  if (ref == 0 && fabsf(m.r) < 100) {               // stopped: motor off, clean state
    m.integ = 0; m.r = m.rd1 = m.rd2 = 0; m.prevN = n; return 0;
  }
  float e = rd / VREF - n;
  float u = (m.r > 0 ? m.ks : -m.ks) + m.kv * (m.r + m.tau * dr) + m.kp * e - m.kd * (n - m.prevN) / TS;
  m.prevN = n;
  float ni = m.integ + m.ki * e * TS, us = u + ni;
  if (!((us > 1 && e > 0) || (us < -1 && e < 0))) m.integ = ni;
  return constrain(u + m.integ, -1.0f, 1.0f);
}
void controlTask(void *) {                          // core 0, 200 Hz, independent of ROS traffic
  TickType_t t = xTaskGetTickCount();
  for (;;) {
    bool alive = linkUp && (millis() - lastCmd < CMD_TIMEOUT_MS);
    for (auto &m : M) {
      long c = counts(m);
      m.speed = (c - m.hist[m.hi]) / (WIN * TS); m.hist[m.hi] = c; m.hi = (m.hi + 1) % WIN; m.pos = c;
      drive(m, pidStep(m, alive ? m.target : 0));
    }
    vTaskDelayUntil(&t, pdMS_TO_TICKS(5));
  }
}

// ---- micro-ROS ----
// The library's serial read waits for a full buffer or the whole timeout.
// This one returns as soon as bytes are available.
size_t fastRead(struct uxrCustomTransport *t, uint8_t *buf, size_t len, int timeout, uint8_t *err) {
  (void)t; (void)err; uint32_t t0 = millis();
  while (!Serial.available()) { if ((int)(millis() - t0) >= timeout) return 0; delay(1); }
  size_t n = 0; while (n < len && Serial.available()) buf[n++] = (uint8_t)Serial.read();
  return n;
}
rcl_allocator_t allocator; rclc_support_t support; rcl_node_t node;
rcl_publisher_t pub; rcl_subscription_t sub; rclc_executor_t executor;
std_msgs__msg__Float32MultiArray cmdMsg; float cmdBuf[4];
sensor_msgs__msg__JointState js; double jsPos[2], jsVel[2];
rosidl_runtime_c__String jsNames[2]; char nL[] = "left_wheel_joint", nR[] = "right_wheel_joint", frame[] = "";

void onCmd(const void *in) {
  auto *msg = (const std_msgs__msg__Float32MultiArray *)in;
  if (msg->data.size != 2) return;
  float t[2];
  for (int i = 0; i < 2; i++) { t[i] = msg->data.data[i] / RAD_PER_COUNT; if (!isfinite(t[i])) return; }
  for (int i = 0; i < 2; i++) M[i].target = constrain(t[i], -VREF, VREF);
  lastCmd = millis();
}
#define OK(x) if ((x) != RCL_RET_OK) return false
bool createEntities() {
  allocator = rcl_get_default_allocator();
  OK(rclc_support_init(&support, 0, NULL, &allocator));
  OK(rclc_node_init_default(&node, "motor_controller", "", &support));
  OK(rclc_publisher_init_best_effort(&pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "wheel_states"));
  OK(rclc_subscription_init_default(&sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_cmd"));
  executor = rclc_executor_get_zero_initialized_executor();
  OK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  OK(rclc_executor_add_subscription(&executor, &sub, &cmdMsg, &onCmd, ON_NEW_DATA));
  rmw_uros_sync_session(200);
  return true;
}
void destroyEntities() {
  rmw_context_t *ctx = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
  (void)rcl_publisher_fini(&pub, &node); (void)rcl_subscription_fini(&sub, &node);
  rclc_executor_fini(&executor); (void)rcl_node_fini(&node); rclc_support_fini(&support);
}
void publishState() {
  int64_t ns = rmw_uros_epoch_nanos();
  js.header.stamp.sec = ns / 1000000000LL; js.header.stamp.nanosec = ns % 1000000000LL;
  for (int i = 0; i < 2; i++) { jsPos[i] = M[i].pos * RAD_PER_COUNT; jsVel[i] = M[i].speed * RAD_PER_COUNT; }
  (void)rcl_publish(&pub, &js, NULL);
}
void setup() {
  for (auto &m : M) { ledcAttach(m.in1, PWM_HZ, PWM_BITS); ledcAttach(m.in2, PWM_HZ, PWM_BITS); ledcWrite(m.in1, 0); ledcWrite(m.in2, 0); }
  for (auto &m : M) setupEnc(m);
  // USB serial, 115200, with our own read function
  rmw_uros_set_custom_transport(true, NULL, arduino_transport_open, arduino_transport_close, arduino_transport_write, fastRead);
  cmdMsg.data.data = cmdBuf; cmdMsg.data.capacity = 4; cmdMsg.data.size = 0;
  static std_msgs__msg__MultiArrayDimension dims[2]; static char lab[2][16];
  for (int i = 0; i < 2; i++) { dims[i].label.data = lab[i]; dims[i].label.capacity = 16; dims[i].label.size = 0; }
  cmdMsg.layout.dim.data = dims; cmdMsg.layout.dim.capacity = 2; cmdMsg.layout.dim.size = 0;
  jsNames[0] = {nL, strlen(nL), sizeof(nL)}; jsNames[1] = {nR, strlen(nR), sizeof(nR)};
  js.header.frame_id = {frame, 0, 1};
  js.name.data = jsNames; js.name.size = js.name.capacity = 2;
  js.position.data = jsPos; js.position.size = js.position.capacity = 2;
  js.velocity.data = jsVel; js.velocity.size = js.velocity.capacity = 2;
  xTaskCreatePinnedToCore(controlTask, "ctrl", 4096, NULL, 10, NULL, 0);
}
void loop() {
  static enum { WAIT, UP } st = WAIT; static uint32_t tPing = 0, tPub = 0; static int miss = 0;
  uint32_t now = millis();
  if (st == WAIT) {
    if (now - tPing < 500) { delay(10); return; }
    tPing = now;
    if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) return;
    if (createEntities()) { M[0].target = M[1].target = 0; miss = 0; linkUp = true; st = UP; } else destroyEntities();
    return;
  }
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));
  if (now - tPub >= 20) { tPub = (now - tPub > 100) ? now : tPub + 20; publishState(); }
  if (now - tPing >= 1000) {
    tPing = now; miss = rmw_uros_ping_agent(100, 1) == RMW_RET_OK ? 0 : miss + 1;
    if (miss >= 3) { linkUp = false; destroyEntities(); st = WAIT; }
  }
}
