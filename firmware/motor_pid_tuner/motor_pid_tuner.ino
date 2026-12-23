/* Dual DC motor PID tuner - ESP32 38-pin, Arduino core 3.x, 115200 baud
   Boots with motors OFF; nothing moves until a command arrives.
   KEEP WHEELS OFF THE GROUND.  Any 'x' received during a run = emergency stop.

   V              direction/encoder check (short, 35% PWM)
   C              zero counters, then print counts for 20 s (turn wheels by hand)
   I              identify both motors (deadband, max speed, time constant)
   A              auto-tune both motors (needs I first)
   R              report: final gains tested at low/medium/max, both directions
   T m pct        one step test, m=0 left 1 right, pct=-100..100 of common max
   G m kp ki kd   set gains (duty per normalised speed)
   P              print gains/parameters
*/
#include "driver/pulse_cnt.h"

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

#define PWM_HZ   20000
#define PWM_BITS 10
#define PWM_MAX  1023
#define TS_US    5000      // 200 Hz control loop
#define TS       0.005f
#define TREF     0.04f     // reference smoothing time constant (s)
#define DIST     0.08f     // simulated load: 8% duty removed from 1.2 s onwards
#define WIN      4         // speed = counts over the last 4 samples (20 ms)

struct Motor {
  const char *name; int in1, in2, a, b; bool minv, einv;
  pcnt_unit_handle_t pcnt;
  long hist[WIN]; int hi; float speed;               // counts/s
  float vmaxF, vmaxR, ks, kv, tau; bool ident;       // identified model
  float kp, ki, kd, integ, prevN;
  float r, rd1, rd2;                                 // shaped reference and its delayed copies
};
struct Result { bool ok; float rise, over, settle, sse, ripple, dip, recov, cost; };

Motor M[2] = {
  {"LEFT",  L_IN1, L_IN2, L_A, L_B, L_MOTOR_INV, L_ENC_INV},
  {"RIGHT", R_IN1, R_IN2, R_A, R_B, R_MOTOR_INV, R_ENC_INV}};
float Vref = 0;            // common max speed (counts/s) used to normalise
bool estop = false;
#define NLOG 400
float logv[NLOG], logu[NLOG];

void drive(Motor &m, float u) {                      // u = -1..1
  u = constrain(u, -1.0f, 1.0f);
  if (m.minv) u = -u;
  int d = (int)(fabsf(u) * PWM_MAX + 0.5f);
  if (u >= 0) { ledcWrite(m.in2, 0); ledcWrite(m.in1, d); }
  else        { ledcWrite(m.in1, 0); ledcWrite(m.in2, d); }
}
void stopAll() { drive(M[0], 0); drive(M[1], 0); }
long counts(Motor &m) { int c = 0; pcnt_unit_get_count(m.pcnt, &c); return m.einv ? -c : c; }
void resetSpeed(Motor &m) { long c = counts(m); for (int i = 0; i < WIN; i++) m.hist[i] = c; m.hi = 0; m.speed = 0; }
void sample(Motor &m) {
  long c = counts(m);
  m.speed = (c - m.hist[m.hi]) / (WIN * TS);
  m.hist[m.hi] = c; m.hi = (m.hi + 1) % WIN;
}
bool checkStop() {
  while (Serial.available()) { char c = Serial.read(); if (c == 'x' || c == 'X') estop = true; }
  if (estop) stopAll();
  return estop;
}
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
void coast() { stopAll(); for (int i = 0; i < 60 && !checkStop(); i++) delay(10); }

// open loop for ms; returns mean speed over the last 40%, fills logv
float openRun(Motor &m, float u, int ms) {
  int n = min(ms * 1000 / TS_US, NLOG); double sum = 0; int k = 0;
  resetSpeed(m); drive(m, u); uint32_t t = micros();
  for (int i = 0; i < n; i++) {
    t += TS_US; while ((int32_t)(micros() - t) < 0) {}
    sample(m); logv[i] = m.speed;
    if (i >= n * 6 / 10) { sum += m.speed; k++; }
    if (checkStop()) return 0;
  }
  return k ? sum / k : 0;
}

void cmdVerify() {
  Serial.println("VERIFY: counts seen by BOTH encoders while one motor runs");
  for (int i = 0; i < 2; i++) for (int s = 1; s >= -1; s -= 2) {
    long l0 = counts(M[0]), r0 = counts(M[1]);
    drive(M[i], 0.35f * s); uint32_t t = millis();
    while (millis() - t < 600 && !checkStop()) delay(2);
    drive(M[i], 0); delay(300);
    if (estop) return;
    long dl = counts(M[0]) - l0, dr = counts(M[1]) - r0, own = i ? dr : dl, oth = i ? dl : dr;
    const char *v = labs(own) < 10 ? (labs(oth) > 10 ? "ENCODERS SWAPPED" : "NO COUNTS") : (own * s > 0 ? "OK" : "SIGN WRONG");
    Serial.printf("  %-5s %+d%%  dL=%ld dR=%ld  %s\n", M[i].name, 35 * s, dl, dr, v);
  }
}
void cmdCounts() {
  pcnt_unit_clear_count(M[0].pcnt); pcnt_unit_clear_count(M[1].pcnt);
  for (int i = 0; i < 40 && !checkStop(); i++) { Serial.printf("L=%ld R=%ld\n", counts(M[0]), counts(M[1])); delay(500); }
}
void cmdIdent() {
  for (int i = 0; i < 2 && !estop; i++) {
    Motor &m = M[i]; m.ident = false;
    double sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
    float vm[2] = {0, 0}, minMove[2] = {1, 1}, tau = 0; bool bad = false;
    Serial.printf("IDENT %s (duty%%: speed counts/s)\n", m.name);
    for (int d = 0; d < 2 && !bad; d++) {
      int s = d ? -1 : 1; Serial.printf("  %s:", d ? "REV" : "FWD");
      for (int p = 10; p <= 100; p += 10) {
        float v = openRun(m, s * p / 100.0f, p == 10 ? 900 : 600) * s;
        if (estop) { Serial.println(" STOPPED"); return; }
        Serial.printf(" %d:%.0f", p, v);
        if (v < -50) { Serial.print(" WRONG SIGN"); bad = true; break; }
        if (p >= 60 && v < 50) { Serial.print(" NO MOTION"); bad = true; break; }
        if (v > 50) {
          if (p / 100.0f < minMove[d]) minMove[d] = p / 100.0f;
          if (p <= 90) { sx += v; sy += p / 100.0; sxx += (double)v * v; sxy += v * p / 100.0; n++; }
          vm[d] = max(vm[d], v);
        }
      }
      Serial.println(); coast();
    }
    if (bad || n < 4) { Serial.println("  FAILED - not tuning this motor"); stopAll(); continue; }
    for (int d = 0; d < 2; d++) {                    // time constant: 0 -> 60% step
      int s = d ? -1 : 1; float vss = openRun(m, 0.6f * s, 1000); if (estop) return;
      int k = 0; while (k < 199 && fabsf(logv[k]) < 0.632f * fabsf(vss)) k++;
      tau += 0.5f * max(TS, (k + 1) * TS - WIN * TS / 2); coast();
    }
    m.kv = (n * sxy - sx * sy) / (n * sxx - sx * sx); m.ks = max(0.0, (sy - m.kv * sx) / n);
    m.vmaxF = vm[0]; m.vmaxR = vm[1]; m.tau = tau; m.ident = true;
    Serial.printf("  MODEL %s vmaxF=%.0f vmaxR=%.0f ks=%.4f kv=%.8f tau=%.0fms starts at F%.0f%% R%.0f%%\n",
      m.name, m.vmaxF, m.vmaxR, m.ks, m.kv, tau * 1000, minMove[0] * 100, minMove[1] * 100);
  }
  if (M[0].ident && M[1].ident) {
    Vref = 0.90f * min(min(M[0].vmaxF, M[0].vmaxR), min(M[1].vmaxF, M[1].vmaxR));
    Serial.printf("COMMON MAX (90%% of slowest) = %.0f counts/s\n", Vref);
  }
}

void pidReset(Motor &m) { m.integ = 0; m.prevN = 0; m.r = m.rd1 = m.rd2 = 0; }
float pidStep(Motor &m, float ref) {                 // ref counts/s
  float dr = (ref - m.r) / TREF; m.r += dr * TS;     // smooth the target
  float rd = m.rd2; m.rd2 = m.rd1; m.rd1 = m.r;      // match the 10 ms speed-measurement delay
  float n = m.speed / Vref, e = rd / Vref - n;
  float u = (ref > 0 ? m.ks : ref < 0 ? -m.ks : 0) + m.kv * (m.r + m.tau * dr) + m.kp * e - m.kd * (n - m.prevN) / TS;
  m.prevN = n;
  float ni = m.integ + m.ki * e * TS, us = u + ni;
  if (!((us > 1 && e > 0) || (us < -1 && e < 0))) m.integ = ni;
  return constrain(u + m.integ, -1.0f, 1.0f);
}
// 0-1.2 s: speed step.  1.2-2.0 s: same target with a simulated load.
Result stepTest(Motor &m, float ref) {
  Result r = {}; const int n = NLOG, nd = 240; int s = ref > 0 ? 1 : -1, stall = 0, wrong = 0;
  float iae = 0, iaeD = 0; resetSpeed(m); pidReset(m); uint32_t t = micros();
  for (int i = 0; i < n; i++) {
    t += TS_US; while ((int32_t)(micros() - t) < 0) {}
    sample(m); float u = pidStep(m, ref); drive(m, i >= nd ? u - s * DIST : u);
    logv[i] = m.speed / ref; logu[i] = u;
    if (i < nd) iae += fabsf(m.rd2 / ref - logv[i]) * TS; else iaeD += fabsf(1 - logv[i]) * TS;
    stall = (fabsf(u) > 0.5f && fabsf(m.speed) < 50) ? stall + 1 : 0;
    wrong = (m.speed * s < -100) ? wrong + 1 : 0;
    if (stall > 80 || wrong > 40) { stopAll(); Serial.println(stall > 80 ? "ABORT stall" : "ABORT sign"); return r; }
    if (checkStop()) return r;
  }
  stopAll();
  int k10 = -1, k90 = -1, last = 0, lastD = nd; float pk = 0, mn = 9; double mv = 0, mu = 0, vu = 0; int a = nd * 6 / 10;
  for (int i = 0; i < n; i++) {
    if (i < nd) { if (k10 < 0 && logv[i] >= 0.1f) k10 = i; if (k90 < 0 && logv[i] >= 0.9f) k90 = i; }
    float ys = 0; int c = 0;                          // 9-sample smoothing hides encoder quantisation
    for (int j = max(i < nd ? 0 : nd, i - 4); j <= min(i < nd ? nd - 1 : n - 1, i + 4); j++) { ys += logv[j]; c++; }
    ys /= c;
    if (i < nd) { pk = max(pk, ys); if (fabsf(ys - 1) > 0.05f) last = i; if (i >= a) { mv += logv[i]; mu += logu[i]; } }
    else { mn = min(mn, ys); if (fabsf(ys - 1) > 0.05f) lastD = i; }
  }
  mv /= (nd - a); mu /= (nd - a);
  for (int i = a; i < nd; i++) vu += sq(logu[i] - mu);
  r.ok = k90 >= 0; r.rise = r.ok ? (k90 - k10) * TS * 1000 : 9999; r.over = max(0.0f, pk - 1) * 100;
  r.settle = last >= nd - 3 ? 9999 : (last + 1) * TS * 1000; r.sse = (1 - mv) * 100; r.ripple = sqrt(vu / (nd - a)) * 100;
  r.dip = max(0.0f, 1 - mn) * 100; r.recov = lastD >= n - 3 ? 9999 : (lastD - nd) * TS * 1000;
  r.cost = iae * 20 + iaeD * 20 + r.over * 0.06f + fabsf(r.sse) * 0.15f + r.ripple * 0.15f
         + min(r.settle, 1500.0f) / 1000 + min(r.recov, 1500.0f) / 1000 + (r.ok ? 0 : 10);
  return r;
}
const float LV[3] = {0.20f, 0.50f, 1.0f}; const char *LN[3] = {"low", "med", "max"};

float evalGains(Motor &m, float kp, float ki, float kd, int it, const char *tag) {
  m.kp = kp; m.ki = ki; m.kd = kd; float c = 0; Result r[3];
  for (int j = 0; j < 3; j++) {
    r[j] = stepTest(m, (j == 1 ? -1 : 1) * LV[j] * Vref); if (estop) return 1e9; 
    if (r[j].cost == 0) { estop = true; return 1e9; }
    c += r[j].cost; coast();
  }
  Serial.printf("%2d %-5s kp=%.3f ki=%.2f kd=%.4f | OS%% %.1f/%.1f/%.1f set %.0f/%.0f/%.0f load-rec %.0f/%.0f/%.0f J=%.3f %s\n",
    it, m.name, kp, ki, kd, r[0].over, r[1].over, r[2].over, r[0].settle, r[1].settle, r[2].settle, r[0].recov, r[1].recov, r[2].recov, c, tag);
  return c;
}
void cmdAuto() {
  if (Vref <= 0) { Serial.println("Run I first"); return; }
  for (int i = 0; i < 2 && !estop; i++) {
    Motor &m = M[i];
    // start point: lambda tuning from the identified first-order model
    float K = 1.0f / (m.kv * Vref), lam = max(m.tau, 0.05f);
    float p[3] = {m.tau / (K * (lam + 0.015f)), 0, 0}; p[1] = p[0] / max(m.tau, 0.03f);
    const float lo[3] = {0.1f, 2.0f, 0}, hi[3] = {1.2f, 30.0f, 0.01f};  // keeps integral action and stability margin
    float dp[3] = {p[0] * 0.5f, p[1] * 0.5f, p[0] * 0.004f}; int it = 0;
    Serial.printf("AUTOTUNE %s\n", m.name);
    float best = evalGains(m, p[0], p[1], p[2], it++, "start"); if (estop) break;
    while (it < 30 && !estop && (dp[0] > 0.08f * p[0] || dp[1] > 0.08f * p[1])) {
      for (int j = 0; j < 3 && it < 30 && !estop; j++) {
        float o = p[j]; bool win = false;
        for (int s = 1; s >= -1 && !win; s -= 2) {
          p[j] = constrain(o + s * dp[j], lo[j], hi[j]); if (p[j] == o) continue;
          float c = evalGains(m, p[0], p[1], p[2], it++, ""); if (estop) break;
          if (c < best * 0.985f) { best = c; win = true; }
        }
        if (win) dp[j] *= 1.2f; else { p[j] = o; dp[j] *= 0.5f; }
      }
    }
    m.kp = p[0]; m.ki = p[1]; m.kd = p[2];
    if (!estop) Serial.printf("BEST %s kp=%.4f ki=%.4f kd=%.5f J=%.3f after %d iterations\n", m.name, m.kp, m.ki, m.kd, best, it);
  }
}
void printParams() {
  Serial.printf("VREF %.1f\n", Vref);
  for (auto &m : M) Serial.printf("GAINS %s kp=%.4f ki=%.4f kd=%.5f ks=%.4f kv=%.8f tau=%.4f\n", m.name, m.kp, m.ki, m.kd, m.ks, m.kv, m.tau);
}
void cmdReport() {
  if (Vref <= 0) { Serial.println("Run I first"); return; }
  Serial.println("REPORT motor speed dir | rise_ms OS% settle_ms sse% ripple% | load dip% recover_ms");
  for (auto &m : M) for (int j = 0; j < 3; j++) for (int s = 1; s >= -1; s -= 2) {
    Result r = stepTest(m, s * LV[j] * Vref); if (estop) return;
    Serial.printf("  %-5s %s %s | %.0f %.1f %.0f %.2f %.2f | %.1f %.0f\n", m.name, LN[j], s > 0 ? "F" : "R", r.rise, r.over, r.settle, r.sse, r.ripple, r.dip, r.recov);
    coast();
  }
  printParams();
}
void setup() {
  for (auto &m : M) { ledcAttach(m.in1, PWM_HZ, PWM_BITS); ledcAttach(m.in2, PWM_HZ, PWM_BITS); ledcWrite(m.in1, 0); ledcWrite(m.in2, 0); }
  Serial.begin(115200); Serial.setTimeout(50);
  for (auto &m : M) { setupEnc(m); m.kp = 0.5f; m.ki = 3.0f; }
  Serial.println("\nREADY - motors off. Commands: V C I A R T G P, x = stop");
}
void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n'); s.trim(); if (!s.length()) return;
  estop = false; char c = toupper(s[0]); int k; float a, b, d;
  switch (c) {
    case 'V': cmdVerify(); break;   case 'C': cmdCounts(); break;
    case 'I': cmdIdent(); break;    case 'A': cmdAuto(); break;
    case 'R': cmdReport(); break;   case 'P': printParams(); break;
    case 'G': if (sscanf(s.c_str() + 1, "%d %f %f %f", &k, &a, &b, &d) == 4 && (k == 0 || k == 1)) { M[k].kp = a; M[k].ki = b; M[k].kd = d; } printParams(); break;
    case 'T': if (Vref > 0 && sscanf(s.c_str() + 1, "%d %f", &k, &a) == 2 && (k == 0 || k == 1) && fabsf(a) >= 5 && fabsf(a) <= 100) {
        Result r = stepTest(M[k], a / 100 * Vref);
        Serial.printf("T %s %.0f%% rise=%.0f OS=%.1f settle=%.0f sse=%.2f ripple=%.2f\n", M[k].name, a, r.rise, r.over, r.settle, r.sse, r.ripple);
      } else Serial.println("Need I first, then: T 0|1 pct"); break;
    case 'X': break; default: Serial.println("?");
  }
  stopAll();
  if (estop) Serial.println("STOPPED");
  Serial.printf("DONE %c\n", c);
}
