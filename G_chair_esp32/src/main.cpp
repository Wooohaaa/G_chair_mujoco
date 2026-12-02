/*
 * main.cpp — ESP32-S3 单板 Stewart 平台控制器（Arduino-ESP32 旧版 RMT API）
 *
 * 一块 ESP32-S3 用 6 路 RMT 硬件产生步进脉冲，替代原来两块 Mega2560。
 *
 * 协议: <255><255> + 6×uint16 大端（电脑端 serial_bridge.py --single-board）
 *   16-bit / 1.7 -> 目标步数 (0~38400)，中位 32768 -> 19200
 * 脉冲周期 = 4000 / |target-current| us，钳位 [39,4000]，与原固件减速曲线一致。
 *
 * 安全: 上电 ENA 禁止 -> 首帧到达才使能；限位触发停该轴；
 *       超过 500ms 无有效帧 -> 回中位。
 */
#include <Arduino.h>
#include "config.h"
#ifdef USE_WIFI
#include <Preferences.h>
#include "autopilot.h"
#include "wifi_udp.h"
#endif

// ---------------------- 步进输出（硬件定时器 ISR，6 路独立）----------------------
// 当前 Arduino-ESP32 核心的 RMT 旧驱动在这块板上只接受通道 0~3，
// 无法驱动 6 个缸。改为 1MHz 硬件定时器中断里直接翻转 GPIO 产生脉冲：
// 每轴独立的 next_at / period_us，最小 39us，最大 4000us，与原减速曲线一致。
struct Stepper {
    volatile long current = 0;   // 上电前手动置于物理最底端 = 0 步 (-96mm)，与原 Mega/FlyPT 一致
    volatile long target  = 0;
    volatile int  dir = 1;
    volatile bool running = false;
    volatile uint32_t period_us = SAMPLE_PERIOD_US;
    volatile uint32_t next_at = 0;
    volatile bool pulse_high = false;
    volatile uint32_t low_at = 0;
    uint8_t pin_step, pin_dir;
    // 限位锁存：+1=上限位触发(只许向下)，-1=下限位触发(只许向上)，0=正常
    int8_t limitLatch = 0;
};

static Stepper axes[NUM_AXES];
static volatile bool homing_mode = false;    // 归零模式：屏蔽二进制帧与看门狗，允许无行程钳位低速相对点动
static bool homed = true;                    // 上电即位于手动置底零点 (0 步)，启用顶端软限位保护
static long softMaxSteps = SOFT_MAX_POS_STEPS;  // 顶端软限位（步），防止撞顶触发伺服 oL 报警
#ifdef USE_WIFI
static Preferences nvs;
static long neutralOffset[NUM_AXES] = {0};   // 逐缸中位偏移(步)，NVS 保存
static long lastCmdSteps[NUM_AXES];
static bool autopilotOn = false;
#endif
static volatile uint32_t isr_us = 0;
static hw_timer_t *stepTimer = nullptr;

#define STEP_SET(i) (GPIO.out_w1ts = (1U << PIN_STEP[i]))
#define STEP_CLR(i) (GPIO.out_w1tc = (1U << PIN_STEP[i]))

void IRAM_ATTR step_isr() {
    isr_us += 10;
    for (int i = 0; i < NUM_AXES; i++) {
        Stepper &s = axes[i];
        if (s.pulse_high && isr_us >= s.low_at) {
            STEP_CLR(i);
            s.pulse_high = false;
        }
        if (!s.running || isr_us < s.next_at) continue;

        // 发一个 5us 高脉冲，然后按当前 period 安排下一次
        STEP_SET(i);
        s.pulse_high = true;
        s.low_at = isr_us + 10;
        s.current += s.dir;

        long diff = s.target - s.current;
        if ((s.dir > 0 && diff <= 0) || (s.dir < 0 && diff >= 0)) {
            s.current = s.target;
            s.running = false;
        } else {
            long p;
            if (homing_mode) {
                p = (long)(HOMING_SPEED_US * 2UL);   // 400us = 12.5mm/s 安全低速归零
            } else {
                p = labs(diff) > 0 ? (long)(SAMPLE_PERIOD_US / labs(diff))
                                   : (long)MAX_PULSE_PERIOD_US;
            }
            if (p < (long)MIN_PULSE_PERIOD_US) p = MIN_PULSE_PERIOD_US;
            if (p > (long)MAX_PULSE_PERIOD_US) p = MAX_PULSE_PERIOD_US;
            s.period_us = (uint32_t)p;
            s.next_at = isr_us + (uint32_t)p;
        }
    }
}

static void set_period(Stepper &s, uint32_t p) {
    if (p < MIN_PULSE_PERIOD_US) p = MIN_PULSE_PERIOD_US;
    if (p > MAX_PULSE_PERIOD_US) p = MAX_PULSE_PERIOD_US;
    s.period_us = p;
    s.next_at = isr_us + p;
}

static void step_start(Stepper &s) {
    s.next_at = isr_us + s.period_us;
    s.running = true;
}

static void step_stop(Stepper &s) {
    s.running = false;
}

static void axis_init(int i) {
    Stepper &s = axes[i];
    s.pin_step = PIN_STEP[i];
    s.pin_dir = PIN_DIR[i];
    pinMode(s.pin_step, OUTPUT);
    digitalWrite(s.pin_step, LOW);
    pinMode(s.pin_dir, OUTPUT);
    digitalWrite(s.pin_dir, LOW);
    set_period(s, SAMPLE_PERIOD_US);
}

// ---------------------- 位置控制 ----------------------
static void move_axis(int i, long target) {
    Stepper &s = axes[i];
    // 限位互锁：锁存后只允许朝"离开限位"的方向运动；反向指令才解锁。
    if (s.limitLatch != 0) {
        long diff = target - s.current;
        if (s.limitLatch > 0 && diff > 0) return;   // 上限位：拒继续向上
        if (s.limitLatch < 0 && diff < 0) return;   // 下限位：拒继续向下
        s.limitLatch = 0;                            // 收到离开方向 → 解锁
    }
    // 目标未变：不要重置 next_at。看门狗每个 loop 都会重复调用本函数，
    // 若每次都 set_period() 把 next_at 推到 isr_us+period，ISR 将永远等不到
    // 发射时刻，位置会卡在离目标十几步处（实测 19218 vs 19200）。
    if (s.target == target && s.target != s.current) {
        if (!s.running) step_start(s);
        return;
    }
    s.target = target;
    long diff = target - s.current;
    if (diff == 0) { if (s.running) step_stop(s); return; }

    s.dir = diff > 0 ? 1 : -1;
    digitalWrite(s.pin_dir, s.dir > 0 ? DIR_UP_LEVEL : DIR_DOWN_LEVEL);

    long p = homing_mode ? (long)(HOMING_SPEED_US * 2UL)
                         : (long)(SAMPLE_PERIOD_US / labs(diff));
    if (p < (long)MIN_PULSE_PERIOD_US) p = MIN_PULSE_PERIOD_US;
    if (p > (long)MAX_PULSE_PERIOD_US) p = MAX_PULSE_PERIOD_US;
    set_period(s, (uint32_t)p);
    if (!s.running) step_start(s);
}


static long neutral_steps(int i) {
#ifdef USE_WIFI
    long tgt = CENTER_POS_STEPS + neutralOffset[i];
#else
    (void)i;
    long tgt = CENTER_POS_STEPS;
#endif
    return max(0L, min(softMaxSteps, tgt));
}

static void enable_drivers(bool on) {
#if ENABLE_ACTIVE_LOW
    digitalWrite(PIN_ENABLE, on ? LOW : HIGH);
#else
    digitalWrite(PIN_ENABLE, on ? HIGH : LOW);
#endif
}

static void go_neutral() {
    for (int i = 0; i < NUM_AXES; i++) {
        axes[i].limitLatch = 0;   // 回中位时清除限位锁存，允许自由运动
        long tgt = neutral_steps(i);
        move_axis(i, tgt);
#ifdef USE_WIFI
        lastCmdSteps[i] = tgt;
#endif
    }
}

// ---------------------- 串口 ----------------------
static uint16_t frame[NUM_AXES];
static int header_count = 0, byte_idx = 0;
static uint16_t acc = 0;
static unsigned long last_frame_ms = 0;
static unsigned long manual_hold_until = 0;  // #J 手动点动保持截止时间(10s上限)
static bool enabled = false;

#ifdef USE_WIFI
// 自主模式输出：0mm=机械中位；叠加逐缸零位偏移；限速 440步/20ms=110mm/s
void wifi_autopilot_apply(float disp_mm[NUM_AXES]) {
    for (int i = 0; i < NUM_AXES; i++) {
        long target = CENTER_POS_STEPS + neutralOffset[i]
                    + (long)lroundf(disp_mm[i] / 0.005f);
        target = max(0L, min(softMaxSteps, target));
        long delta = target - lastCmdSteps[i];
        delta = max(-440L, min(440L, delta));
        lastCmdSteps[i] += delta;
        move_axis(i, lastCmdSteps[i]);
    }
    last_frame_ms = millis();   // 自主模式也算“有效控制流”，否则看门狗每500ms回中
    if (!enabled) { enable_drivers(true); enabled = true; }
}

bool wifi_autopilot_is_on() { return autopilotOn; }

void wifi_autopilot_tick(float ax, float az, float ay, float ry, float dt) {
    if (!autopilotOn) return;
    float disp[NUM_AXES];
    AutoPilot::update(ax, az, ay, ry, dt, disp);
    wifi_autopilot_apply(disp);
}
#endif

void parse_byte(uint8_t b) {   // wifi_udp.h 在 USE_WIFI 模式下 extern 引用
    // 失步自恢复：若已收到帧头但超过 100ms 未凑满一帧，清零状态重新找帧头。
    // 防止字节丢失后状态机卡在 byte_idx 奇数态、后续帧头被当数据吞掉。
    static unsigned long frame_start_ms = 0;
    if (header_count > 0 || byte_idx > 0) {
        if (millis() - frame_start_ms > 100UL) {
            header_count = 0; byte_idx = 0;
        }
    }
    if (header_count < 2) {
        if (b == FRAME_HEADER_BYTE) {
            if (header_count == 0) frame_start_ms = millis();
            header_count++;
        } else { header_count = 0; byte_idx = 0; }
        return;
    }
    if (byte_idx % 2 == 0) {
        acc = (uint16_t)b << 8;
        byte_idx++;                       // 高字节也要推进索引
    } else {
        acc |= b;
        frame[byte_idx / 2] = acc;
        byte_idx++;
        if (byte_idx >= NUM_AXES * 2) {
            if (homing_mode) {
                // 归零模式中忽略上位机二进制帧，防止覆盖低速落底点动
                header_count = 0; byte_idx = 0;
                return;
            }
            for (int i = 0; i < NUM_AXES; i++) {
                long target = (long)(frame[i] / MAP_DIVISOR);
#ifdef USE_WIFI
                target += neutralOffset[i];   // WiFi 模式：叠加已保存的逐缸零位
                lastCmdSteps[i] = target;
#endif
                if (target > softMaxSteps) target = softMaxSteps;
                if (target < 0) target = 0;
                move_axis(i, target);
            }
            last_frame_ms = millis();
            manual_hold_until = 0;   // 上位机接管，退出手动点动保持
            if (!enabled) { enable_drivers(true); enabled = true; }
            header_count = 0; byte_idx = 0;
        }
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD);
#ifdef USE_WIFI
    nvs.begin("gchair", false);
    for (int i = 0; i < NUM_AXES; i++) {
        neutralOffset[i] = nvs.getLong(("z" + String(i)).c_str(), 0);
        lastCmdSteps[i] = 0;
    }
#endif
    pinMode(PIN_ENABLE, OUTPUT);
    enable_drivers(false);
    for (int i = 0; i < NUM_AXES; i++) {
        pinMode(PIN_LIMIT[i], INPUT_PULLUP);
        axis_init(i);
    }
    stepTimer = timerBegin(0, 80, true);          // 80MHz/80 = 1MHz
    timerAttachInterrupt(stepTimer, &step_isr, true);
    timerAlarmWrite(stepTimer, 10, true);         // 每 10us 一次中断
    timerAlarmEnable(stepTimer);
#ifdef USE_ESTOP_GPIO
    pinMode(PIN_ESTOP, INPUT_PULLUP);
#endif
#ifdef USE_WIFI
    wifi_setup();
    Serial.println("ESP32-S3 6-axis (WiFi UDP) ready");
#else
    Serial.println("ESP32-S3 6-axis (Serial) ready: <255><255> + 6x16bit");
#endif
    last_frame_ms = millis();
}

// 文本命令（调试用，'#' 开头，与二进制帧和 '$' 状态帧区分）
static String cmd_buf;
static bool cmd_reading = false;   // '#' 起始的文本命令行状态
static bool selftest_active = false;
static int selftest_axis = 0, selftest_phase = 0;
static unsigned long selftest_t = 0;
void handle_text_cmd(const String &c) {
    if (c == "#H") {
        Serial.println("CMD: #T=selftest  #N=neutral  #E=enable  #D=disable");
        Serial.println("     #J<axis>,<steps> e.g. #J0,300 (=+1.5mm on axis0)");
        Serial.println("     #R<axis>,<steps> / #RA<steps> = low-speed homing jog (unclamped)");
        Serial.println("     #S=homing stop  #Z0=set bottom(0)  #ZM=set center(19200)  #HX=exit homing");
        Serial.println("     #V=version/build info");
#ifdef USE_WIFI
        Serial.println("WiFi: #A=autopilot on  #B=hold  #Z<axis>,<steps>  #ZS=save");
#endif
    } else if (c == "#Z0") {
        // 标定当前位置为机械底端零点 (0 步 = -96mm)
        for (int i = 0; i < NUM_AXES; i++) {
            step_stop(axes[i]);
            axes[i].current = 0;
            axes[i].target = 0;
            axes[i].limitLatch = 0;
#ifdef USE_WIFI
            lastCmdSteps[i] = 0;
#endif
        }
#ifdef USE_WIFI
        autopilotOn = false;
#endif
        homing_mode = false;
        homed = true;
        selftest_active = false;
        manual_hold_until = millis() + 30000UL;   // 给上位机 30s 接管，防看门狗猛拉回 19200
        last_frame_ms = millis();
        Serial.println("OK zero=bottom (0 steps)");
    } else if (c == "#ZM") {
        // 标定当前位置为机械中位 (19200 步 = 0mm)
        for (int i = 0; i < NUM_AXES; i++) {
            step_stop(axes[i]);
            axes[i].current = CENTER_POS_STEPS;
            axes[i].target = CENTER_POS_STEPS;
            axes[i].limitLatch = 0;
#ifdef USE_WIFI
            lastCmdSteps[i] = CENTER_POS_STEPS;
#endif
        }
        homing_mode = false;
        homed = true;
        selftest_active = false;
        manual_hold_until = 0;
        last_frame_ms = millis();
        Serial.println("OK zero=center (19200 steps)");
    } else if (c.startsWith("#TOP")) {
        // 设置顶端软限位（相对中位 mm，范围 10..95mm，默认 80mm）
        float mm = c.substring(4).toFloat();
        if (mm >= 10.0f && mm <= 95.0f) {
            softMaxSteps = CENTER_POS_STEPS + (long)lroundf(mm / 0.005f);
            if (softMaxSteps > MAX_POS_STEPS) softMaxSteps = MAX_POS_STEPS;
            Serial.printf("OK soft top=%.1fmm (%ld steps)\n", mm, softMaxSteps);
        } else {
            Serial.println("ERR format: #TOP<10..95>");
        }
    } else if (c == "#S") {
        // 归零模式立即停止所有轴，保持 homing_mode 防看门狗拉回
        for (int i = 0; i < NUM_AXES; i++) {
            step_stop(axes[i]);
            axes[i].target = axes[i].current;
        }
        Serial.println("OK stop");
    } else if (c == "#HX") {
        for (int i = 0; i < NUM_AXES; i++) {
            step_stop(axes[i]);
            axes[i].target = axes[i].current;
        }
        homing_mode = false;
        last_frame_ms = millis();
        Serial.println("OK homing exit");
    } else if (c.startsWith("#RA")) {
        // 全 6 缸低速相对归零点动（不钳位行程）
        long steps = c.substring(3).toInt();
        if (steps != 0) {
#ifdef USE_WIFI
            autopilotOn = false;
#endif
            homing_mode = true;
            selftest_active = false;
            enable_drivers(true); enabled = true;
            for (int i = 0; i < NUM_AXES; i++) {
                axes[i].limitLatch = 0;
                long tgt = axes[i].current + steps;
                if (homed && steps > 0 && tgt > softMaxSteps) tgt = softMaxSteps;
                move_axis(i, tgt);
            }
            Serial.printf("OK rel all %ld steps (%.2fmm)\n", steps, steps * 0.005);
        } else {
            Serial.println("ERR format: #RA<steps>");
        }
    } else if (c.startsWith("#R")) {
        // 单轴低速相对归零点动（不钳位行程）：#R<axis>,<steps>
        int comma = c.indexOf(',');
        if (comma > 2) {
            int axis = c.substring(2, comma).toInt();
            long steps = c.substring(comma + 1).toInt();
            if (axis >= 0 && axis < NUM_AXES) {
#ifdef USE_WIFI
                autopilotOn = false;
#endif
                homing_mode = true;
                selftest_active = false;
                enable_drivers(true); enabled = true;
                axes[axis].limitLatch = 0;
                long tgt = axes[axis].current + steps;
                if (homed && steps > 0 && tgt > softMaxSteps) tgt = softMaxSteps;
                move_axis(axis, tgt);
                Serial.printf("OK rel axis%d %ld steps (%.2fmm)\n", axis, steps, steps * 0.005);
            } else {
                Serial.println("ERR axis 0..5");
            }
        } else {
            Serial.println("ERR format: #R<axis>,<steps>");
        }
    } else if (c == "#V") {
        Serial.printf("FW %s | axes=%d divisor=%.9f center=%ld max=%ld steps\n",
                      FW_VERSION, NUM_AXES, (double)MAP_DIVISOR,
                      CENTER_POS_STEPS, MAX_POS_STEPS);
        for (int i = 0; i < NUM_AXES; i++) {
            Serial.printf("[dbg] ax%d cur=%ld tgt=%ld dir=%d run=%d period=%lu\n",
                          i, axes[i].current, axes[i].target, axes[i].dir,
                          (int)axes[i].running, axes[i].period_us);
        }
        Serial.printf("build: %s, watchdog=%dms, tick=%lus, 0mm=32768->%ld steps\n",
#ifdef USE_WIFI
                      "WIFI"
#elif defined(USE_ESTOP_GPIO)
                      "ESTOP"
#else
                      "SERIAL"
#endif
                      , WATCHDOG_MS, SAMPLE_PERIOD_US, CENTER_POS_STEPS);
#ifdef USE_WIFI
    } else if (c == "#A") {
        AutoPilot::reset();
        autopilotOn = true;
        manual_hold_until = 0;
        enable_drivers(true); enabled = true;
        Serial.println("OK autopilot ON");
    } else if (c == "#B") {
        autopilotOn = false;
        manual_hold_until = millis() + 10000UL;   // 有界保持10s，之后看门狗回中
        Serial.println("OK autopilot HOLD (10s, then watchdog neutral)");
    } else if (c == "#ZS") {
        for (int i = 0; i < NUM_AXES; i++)
            nvs.putLong(("z" + String(i)).c_str(), neutralOffset[i]);
        Serial.println("OK neutral offsets saved");
    } else if (c.startsWith("#Z")) {
        int comma = c.indexOf(',');
        if (comma > 2) {
            int axis = c.substring(2, comma).toInt();
            long off = c.substring(comma + 1).toInt();
            if (axis >= 0 && axis < NUM_AXES) {
                long minOff = -CENTER_POS_STEPS;
                long maxOff = softMaxSteps - CENTER_POS_STEPS;
                long clamped = max(minOff, min(maxOff, off));
                neutralOffset[axis] = clamped;
                if (clamped != off) {
                    Serial.printf("OK axis%d neutral offset=%ld steps (clamped from %ld)\n",
                                  axis, clamped, off);
                } else {
                    Serial.printf("OK axis%d neutral offset=%ld steps\n", axis, clamped);
                }
            } else Serial.println("ERR axis 0..5");
        } else Serial.println("ERR format #Z<axis>,<steps>");
#endif
    } else if (c == "#N") {
        homing_mode = false;
#ifdef USE_WIFI
        autopilotOn = false;   // 回中必须先停自主，否则下一帧立刻覆盖
        manual_hold_until = millis() + 10000UL;
#else
        manual_hold_until = 0;
#endif
        enable_drivers(true); enabled = true;
        go_neutral();
        Serial.println("OK neutral");
    } else if (c == "#E") {
        enable_drivers(true); enabled = true;
        Serial.println("OK enable");
    } else if (c == "#D") {
        homing_mode = false;
        manual_hold_until = 0;
        selftest_active = false;   // 禁能时中止自检，避免继续空转脉冲
        enable_drivers(false); enabled = false;
        for (int i = 0; i < NUM_AXES; i++) step_stop(axes[i]);
        Serial.println("OK disable");
    } else if (c.startsWith("#J")) {
        // 单轴点动：#J<axis>,<steps>，steps 为相对中位的步数（1步=0.005mm）
        int comma = c.indexOf(',');
        if (comma > 2) {
            int axis = c.substring(2, comma).toInt();
            long steps = c.substring(comma + 1).toInt();
            if (axis >= 0 && axis < NUM_AXES) {
                enable_drivers(true); enabled = true;
                axes[axis].limitLatch = 0;   // 手动 jog 先清锁存
                long base = neutral_steps(axis);
                long target = base + steps;
                target = max(0L, min(softMaxSteps, target));
                move_axis(axis, target);
                // 无上位机帧时，看门狗会在500ms后回中位；手动点动期间暂缓，
                // 最多保持10s（安全上限），收到上位机帧/#N/#D 立即退出。
                manual_hold_until = millis() + 10000UL;
                Serial.printf("OK jog axis%d -> %ld steps (%.2fmm)\n",
                              axis, target, (target - base) * 0.005);
            } else {
                Serial.println("ERR axis 0..5");
            }
        } else {
            Serial.println("ERR format: #J<axis>,<steps>");
        }
    } else if (c == "#T") {
        // 启动非阻塞自检状态机（不能用 delay —— 期间 update_axis 不跑，脉冲发不出去）
        enable_drivers(true); enabled = true;
        manual_hold_until = 0;   // 自检接管，退出手动点动保持
        selftest_active = true;
        selftest_axis = 0;
        selftest_phase = 0;
        selftest_t = millis();
        for (int i = 0; i < NUM_AXES; i++) axes[i].limitLatch = 0;  // 自检从干净状态开始
        move_axis(0, neutral_steps(0) + 300);
        Serial.println("OK selftest started (non-blocking)");
    }
}

// 自检状态机：每轴 300ms 伸出 +300 步，再 300ms 回中，逐轴进行。
// 在 loop() 里调用，保证 update_axis 持续运行、脉冲真正发出。
static void selftest_loop() {
    if (!selftest_active) return;
    unsigned long now = millis();
    if (now - selftest_t < 300) return;
    selftest_t = now;
    if (selftest_phase == 0) {
        move_axis(selftest_axis, neutral_steps(selftest_axis));   // 回中
        selftest_phase = 1;
    } else {
        selftest_axis++;
        if (selftest_axis >= NUM_AXES) {
            selftest_active = false;
            Serial.println("OK selftest done");
        } else {
            move_axis(selftest_axis, neutral_steps(selftest_axis) + 300);
            selftest_phase = 0;
        }
    }
}

void loop() {
#ifdef USE_WIFI
    wifi_loop();
#else
    // 限制每循环解析字节数，避免串口满速灌入时长时间阻塞限位检测/脉冲更新
    int max_bytes = 32;
    while (Serial.available() && max_bytes-- > 0) {
        uint8_t b = (uint8_t)Serial.read();
        // 文本命令 '#...' 逐行解析：保留 '#' 前缀（handle_text_cmd 依赖它匹配），
        // 且有长度上限，不会无限吞掉后续二进制指令帧。
        if (b == '#' && !cmd_reading) {
            cmd_reading = true;
            cmd_buf = "#";
            continue;
        }
        if (cmd_reading) {
            if (b == '\n' || b == '\r') {
                cmd_reading = false;
                cmd_buf.trim();
                handle_text_cmd(cmd_buf);
            } else if (cmd_buf.length() < 32) {
                cmd_buf += (char)b;
            } else {
                cmd_reading = false;   // 超长行丢弃，恢复帧解析
            }
            continue;
        }
        parse_byte(b);
    }
#endif

#ifdef USE_ESTOP_GPIO
    // 软件急停（双保险）：触发时禁止使能并停全部轴。
    // 主保护仍是硬件常闭按钮切 24V；这里是第二道防线。
    if (digitalRead(PIN_ESTOP) == LOW) {
        enable_drivers(false);
        enabled = false;
        for (int i = 0; i < NUM_AXES; i++) step_stop(axes[i]);
    }
#endif

    // 限位触发: 立即停该轴并锁存方向（防止下一帧继续顶死）
    for (int i = 0; i < NUM_AXES; i++) {
        if (digitalRead(PIN_LIMIT[i]) == LOW && axes[i].running) {
            // 触发瞬间运动方向即限位端：dir>0=上限位, dir<0=下限位
            axes[i].limitLatch = (axes[i].dir > 0) ? 1 : -1;
            axes[i].target = axes[i].current;   // 同步影子位置，避免累积误差
            step_stop(axes[i]);
        }
    }

    static unsigned long last_tick = micros();
    unsigned long now = micros();
    uint32_t dt = (uint32_t)(now - last_tick);
    if (dt >= SAMPLE_PERIOD_US) {
        last_tick = now;
    }

    selftest_loop();   // 非阻塞自检（保证 update_axis 持续运行）

    // 归零 / 自检 / 手动点动期间跳过看门狗（均不依赖上位机帧）
    bool manual_hold = (millis() < manual_hold_until);
    if (!homing_mode && !selftest_active && !manual_hold && enabled &&
        millis() - last_frame_ms > WATCHDOG_MS) go_neutral();

    // 状态回传：每 50ms 发一帧文本，供调试面板实时显示。
    // 格式: $cur0,cur1,...,cur5,tgt0,...,tgt5,limitMask,enabled,watchdog\n
    //   cur/tgt 为步数(0~38400)；limitMask 6位， bit i=1 表示轴 i 限位触发；
    //   enabled 0/1；watchdog 0/1 表示当前处于看门狗回中状态。
    // 以 '$' 开头，与上位机发来的二进制指令帧 <255><255> 区分。
    static unsigned long last_status = 0;
    if (millis() - last_status >= 50) {
        last_status = millis();
        byte limitMask = 0;
        byte latchMask = 0;
        for (int i = 0; i < NUM_AXES; i++) {
            if (digitalRead(PIN_LIMIT[i]) == LOW) limitMask |= (1 << i);
            if (axes[i].limitLatch != 0) latchMask |= (1 << i);
        }
        byte wd = (!homing_mode && enabled && !selftest_active && millis() >= manual_hold_until &&
                   (millis() - last_frame_ms > WATCHDOG_MS)) ? 1 : 0;
        // 一次写入，避免多次 Serial.print 造成 loop 阻塞（P0-2：保持脉冲计数准确）
        char buf[160];
        int n = snprintf(buf, sizeof(buf), "$%ld,%ld,%ld,%ld,%ld,%ld,"
                         "%ld,%ld,%ld,%ld,%ld,%ld,%u,%u,%u",
                         axes[0].current, axes[1].current, axes[2].current,
                         axes[3].current, axes[4].current, axes[5].current,
                         axes[0].target,  axes[1].target,  axes[2].target,
                         axes[3].target,  axes[4].target,  axes[5].target,
                         limitMask, (unsigned)(enabled ? 1 : 0), (unsigned)wd);
#ifdef USE_ESTOP_GPIO
        n += snprintf(buf + n, sizeof(buf) - n, ",%u",
                      (unsigned)(digitalRead(PIN_ESTOP) == LOW ? 1 : 0));
#endif
#ifdef USE_WIFI
        n += snprintf(buf + n, sizeof(buf) - n, ",A%d", (int)(autopilotOn ? 1 : 0));
#endif
        // 限位锁存掩码（末字段，L前缀与旧 estop 字段区分；旧解析器只读前15字段，兼容）
        n += snprintf(buf + n, sizeof(buf) - n, ",L%u", (unsigned)latchMask);
        buf[n++] = '\n';
#ifdef USE_WIFI
        wifi_send_status(buf, n);   // WiFi 模式：回传给上位机（同一 UDP 端口）
#else
        Serial.write(buf, n);       // 串口模式：回传到调试线
#endif
    }
}
