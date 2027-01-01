// Camera side: grab frames, find the orange ball, hand x, y to the control task, stream pictures to view.py.
// Core 0: vision only (the camera driver's own task + the detect task).
// Core 1: control task (control_step: PID, IK, servos) + loop(): frames, commands, pictures, logs.
// USB: ball line "x: y: frame: q: det:" per frame, or pictures once view.py opens. x, y in half pixels.
// Commands from view.py: "S ..." camera settings (starts the picture stream), "O cr_min cb_max y_min" orange test,
// "P kp ki kd alpha beta phi_off" PID gains, "L on o1 o2 o3" settings: hold level + servo offsets (deg).

#include <Arduino.h>
#include <atomic>
#include <string.h>
#include "esp_camera.h"
#include "driver/pulse_cnt.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "board_config.h"
#include "control.h"
#include "cam.h"
extern "C" {
#include "pid.h"
}

static const int64_t lost_hold_us = 1000000;      // ball lost this long -> report the plate center (plate holds still)
static const size_t frame_bytes = 160 * 120 * 2;  // QQVGA YUV422

// Ball search, in pixels
static const int cell_size = 8;                   // coarse grid cell, must be even
static const int max_cells = (160 / cell_size) * (120 / cell_size);
static const int window_half = 28;                // centroid window half size (ball radius ~20)
static const int min_ball_pixels = 30;            // below this: no ball
static const int centroid_passes = 3;             // centroid passes

// Orange thresholds, set by "O" commands
static volatile int cr_min = 20;
static volatile int cb_max = -8;
static volatile int y_min = 40;

// Pictures go out only after view.py sends its first "S"
static volatile bool stream_on = false;

// Full log of every frame ([cam] on core 1, [det] on core 0) instead of the short "x: y:" line.
// About 300 bytes per frame; off while pictures stream, like the short line.
static const bool log_verbose = true;
static const float sensor_frame_ms = 1000.0f / 60.0f;  // expected sensor period, to count dropped frames

// What locate() did, for the verbose log (detect task only)
struct LocateLog {
  int best_col;
  int best_row;
  int best_count;   // orange pixels in the best 3x3 block of cells
  int grid_us;
  int passes;       // centroid passes done
  float pass_x[3];
  float pass_y[3];
  int pass_n[3];
  const char *fail; // why no ball, or nullptr
};
static LocateLog locate_log;

// Sensor frames, counted in hardware on the VSYNC pin (PCNT), next to the camera driver's own VSYNC interrupt.
// Sensor frames vs frames the driver hands us tells where frames go missing.
static const int vsync_limit = 30000;  // PCNT wraps to 0 here
static pcnt_unit_handle_t vsync_unit = nullptr;
static std::atomic<int> detect_done{0};  // frames detected, for the 1 s summary

// Before esp_camera_init(), so the driver's VSYNC setup comes last
static void vsync_begin() {
  pcnt_unit_config_t unit_cfg = {};
  unit_cfg.low_limit = -1;
  unit_cfg.high_limit = vsync_limit;
  pcnt_chan_config_t chan_cfg = {};
  chan_cfg.edge_gpio_num = VSYNC_GPIO_NUM;
  chan_cfg.level_gpio_num = -1;
  pcnt_channel_handle_t chan = nullptr;
  if (pcnt_new_unit(&unit_cfg, &vsync_unit) != ESP_OK || pcnt_new_channel(vsync_unit, &chan_cfg, &chan) != ESP_OK ||
      pcnt_channel_set_edge_action(chan, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK ||
      pcnt_unit_enable(vsync_unit) != ESP_OK || pcnt_unit_clear_count(vsync_unit) != ESP_OK ||
      pcnt_unit_start(vsync_unit) != ESP_OK) {
    Serial.println("[cam] VSYNC counter failed, vsync counts will read 0");
    vsync_unit = nullptr;
  }
}

static int vsync_count() {
  int count = 0;
  if (vsync_unit != nullptr) {
    pcnt_unit_get_count(vsync_unit, &count);
  }
  return count;
}

// Sensor-bank register (OV2640 bank 1: bit 8 of reg selects it in the driver's get_reg)
static int sensor_reg(int addr) {
  sensor_t *sensor = esp_camera_sensor_get();
  return sensor->get_reg(sensor, 0x100 | addr, 0xff);
}

// Once a second: rates and the sensor registers that set its frame time
static void log_summary(int fbs, int offered, int skipped, int bad, int64_t wait_us_sum) {
  static int64_t last_us = 0;
  static int last_vsync = 0;
  static int last_detect = 0;
  int64_t now = esp_timer_get_time();
  if (last_us == 0) {
    last_us = now;
    last_vsync = vsync_count();
    last_detect = detect_done.load();
    return;
  }
  float secs = (now - last_us) / 1e6f;
  int vs = vsync_count();
  int vsync_frames = (vs - last_vsync + vsync_limit) % vsync_limit;
  int detected = detect_done.load() - last_detect;
  int aec = (sensor_reg(0x45) & 0x3f) << 10 | sensor_reg(0x10) << 2 | (sensor_reg(0x04) & 0x03);
  int dummy_lines = sensor_reg(0x2e) << 8 | sensor_reg(0x2d);
  int frame_adj = sensor_reg(0x47) << 8 | sensor_reg(0x46);
  Serial.printf("[sum] %.2fs: sensor %.1f fps (VSYNC) | driver %.1f fb/s | detect %.1f/s | offered %d skipped %d bad %d"
                " | fb_get wait avg %.1fms | CLKRC=0x%02x COM7=0x%02x COM8=0x%02x AEC=%d dummy_lines=%d frame_adj=%d"
                " REG2A=0x%02x FRARL=0x%02x\n",
                secs, vsync_frames / secs, fbs / secs, detected / secs, offered, skipped, bad,
                fbs ? wait_us_sum / 1000.0f / fbs : 0.0f, sensor_reg(0x11), sensor_reg(0x12), sensor_reg(0x13), aec,
                dummy_lines, frame_adj, sensor_reg(0x2a), sensor_reg(0x2b));
  last_us = now;
  last_vsync = vs;
  last_detect = detect_done.load();
}

struct BallFit {
  bool found;
  float x;
  float y;
  float r;    // for view.py only
  int count;  // orange pixels found
};

// Frame buffers shared between loop() (camera) and the detect task
static BallFit job_fit = {};
static BallFit out_fit = {};

// Every frame's ball position since the last picture, sent in its header (pictures are ~4/s, frames ~60/s)
struct Sample {
  uint32_t ms;  // frame time
  int x;        // half pixels, as given to control_step
  int y;
  bool found;
};
static const int max_samples = 32;
static Sample samples[max_samples];  // detect task only
static int sample_count = 0;
static Sample out_samples[max_samples];  // stable while out_ready
static int out_sample_count = 0;

static uint8_t *job_yuv = nullptr;
static uint8_t *out_yuv = nullptr;
static size_t job_len = 0;
static int job_frame_ms = 0;
static uint32_t job_id = 0;  // camera frame number, for the log
static int64_t job_ts_us = 0;
static int job_width = 0;
static int job_height = 0;
static size_t out_len = 0;
static int out_width = 0;
static int out_height = 0;
static uint32_t out_sum = 0;
static std::atomic<bool> job_ready{false};
static std::atomic<bool> job_done{false};  // detect finished job_yuv; loop() publishes it, then frees it

// Detect (core 0) -> control task (core 1): the newest ball position and its log line
struct BallMsg {
  int x;
  int y;
  uint32_t id;
  int64_t ts_us;  // frame VSYNC time
  char text[384]; // log line to print on core 1, or empty
};
static QueueHandle_t ball_queue = nullptr;  // length 1, overwritten: control always gets the newest frame
static BallMsg ball_msg;                    // detect task only (too big for its stack)
static std::atomic<bool> out_ready{false};
static TaskHandle_t detect_task = nullptr;

// Camera init: QQVGA YUV422, mirrored, full-speed sensor clock
static bool start_camera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 24000000;
  config.frame_size = FRAMESIZE_QQVGA;
  config.pixel_format = PIXFORMAT_YUV422;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_DRAM;
  config.fb_count = 2;

  esp_err_t err = esp_camera_init(&config);
  Serial.printf("psram=%d init=0x%x\n", psramFound(), err);
  if (!psramFound() || err != ESP_OK) {
    return false;
  }

  sensor_t *sensor = esp_camera_sensor_get();
  sensor->set_framesize(sensor, FRAMESIZE_QQVGA);
  sensor->set_whitebal(sensor, 1);
  sensor->set_awb_gain(sensor, 1);
  sensor->set_wb_mode(sensor, 0);
  sensor->set_exposure_ctrl(sensor, 1);
  sensor->set_aec2(sensor, 1);
  sensor->set_gain_ctrl(sensor, 1);
  sensor->set_brightness(sensor, 0);
  sensor->set_contrast(sensor, 0);
  sensor->set_saturation(sensor, 0);
  // Camera looks down: mirror back so x/y match the plate axes. Must come before the raw register writes.
  sensor->set_hmirror(sensor, 1);
  // CLKRC 0: full 24 MHz, ~60 fps
  sensor->set_reg(sensor, 0xff, 0xff, 0x01);
  sensor->set_reg(sensor, 0x11, 0xff, 0x00);
  sensor->set_reg(sensor, 0xff, 0xff, 0x00);
  // PCLK divider 4: 2 loses lines (DMA too slow). If frames break, tune this.
  sensor->set_reg(sensor, 0xd3, 0xff, 0x04);
  sensor->set_reg(sensor, 0xff, 0xff, 0x01);
  int clkrc = sensor->get_reg(sensor, 0x11, 0xff);
  sensor->set_reg(sensor, 0xff, 0xff, 0x00);
  int pclk_div = sensor->get_reg(sensor, 0xd3, 0xff);
  Serial.printf("CLKRC=0x%02x R_DVP_SP=0x%02x\n", clkrc, pclk_div);
  return true;
}

// Apply one "O", "P" or "S" command from view.py
static void apply_command(const char *line) {
  int brightness, contrast, saturation, exposure, gain, whitebal, auto_exposure, light;
  int crmin, cbmax, ymin;
  float kp, ki, kd, alpha, beta, phi_off;
  if (sscanf(line, "P %f %f %f %f %f %f", &kp, &ki, &kd, &alpha, &beta, &phi_off) == 6) {
    pid_set(kp, ki, kd, alpha, beta, phi_off);
    return;
  }
  int level_on;
  float offset1, offset2, offset3;
  if (sscanf(line, "L %d %f %f %f", &level_on, &offset1, &offset2, &offset3) == 4) {
    servo_offset_deg[0] = constrain(offset1, -30.0f, 30.0f);  // more than this is a horn on the wrong spline
    servo_offset_deg[1] = constrain(offset2, -30.0f, 30.0f);
    servo_offset_deg[2] = constrain(offset3, -30.0f, 30.0f);
    level_mode = level_on != 0;
    return;
  }
  if (sscanf(line, "O %d %d %d", &crmin, &cbmax, &ymin) == 3) {
    cr_min = constrain(crmin, 0, 127);
    cb_max = constrain(cbmax, -128, 0);
    y_min = constrain(ymin, 0, 255);
    return;
  }
  if (sscanf(line, "S %d %d %d %d %d %d %d %d", &brightness, &contrast, &saturation, &exposure, &gain, &whitebal, &auto_exposure, &light) != 8) {
    return;
  }
  stream_on = true;
  esp_log_level_set("*", ESP_LOG_NONE);  // driver logs (cam_hal ...) go straight to USB and would break pictures

  sensor_t *sensor = esp_camera_sensor_get();
  brightness = constrain(brightness, -2, 2);
  contrast = constrain(contrast, -2, 2);
  saturation = constrain(saturation, -2, 2);
  exposure = constrain(exposure, 0, 1200);
  gain = constrain(gain, 0, 30);
  whitebal = whitebal ? 1 : 0;
  light = constrain(light, 0, 4);

  sensor->set_brightness(sensor, brightness);
  sensor->set_contrast(sensor, contrast);
  sensor->set_saturation(sensor, saturation);
  sensor->set_whitebal(sensor, whitebal);
  sensor->set_awb_gain(sensor, whitebal);
  sensor->set_wb_mode(sensor, light);
  if (auto_exposure) {
    sensor->set_exposure_ctrl(sensor, 1);
    sensor->set_aec2(sensor, 1);
    sensor->set_gain_ctrl(sensor, 1);
  } else {
    sensor->set_exposure_ctrl(sensor, 0);
    sensor->set_aec2(sensor, 0);
    sensor->set_gain_ctrl(sensor, 0);
    sensor->set_aec_value(sensor, exposure);
    sensor->set_agc_gain(sensor, gain);
  }
}

// Read command lines from USB
static void read_commands() {
  static char line[96];  // longest command: "P" + 6 gains
  static int length = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (length > 0) {
        line[length] = 0;
        apply_command(line);
        length = 0;
      }
    } else if (length < (int)sizeof(line) - 1) {
      line[length++] = c;
    }
  }
}

// Picture checksum for view.py
static uint32_t checksum(const uint8_t *data, size_t len) {
  uint32_t sum = 0;
  for (size_t i = 0; i < len; i++) {
    sum += data[i];
  }
  return sum;
}

static int half_px(float v) {
  return (int)lroundf(v * 2.0f);
}

// Is this Y0 U Y1 V pair orange (cr high, cb low)?
static inline bool pair_orange(const uint8_t *p, int crmin, int cbmax) {
  return (int)p[3] - 128 >= crmin && (int)p[1] - 128 <= cbmax;
}

// Centroid of orange pixels around (cx, cy); returns pixel count
static int window_centroid(const uint8_t *yuv, int width, int height, float cx, float cy, int crmin, int cbmax,
                           int ymin, float *out_x, float *out_y) {
  int x0 = max(0, (int)cx - window_half) & ~1;  // even: start on a YUYV pair
  int x1 = min(width, (int)cx + window_half + 1);
  int y0 = max(0, (int)cy - window_half);
  int y1 = min(height, (int)cy + window_half + 1);
  int32_t pixel_count = 0;
  int32_t sum_x = 0;
  int32_t sum_y = 0;

  for (int y = y0; y < y1; y++) {
    const uint8_t *p = yuv + (y * width + x0) * 2;
    for (int x = x0; x < x1; x += 2, p += 4) {
      if (!pair_orange(p, crmin, cbmax)) {
        continue;
      }
      if (p[0] >= ymin) {
        pixel_count++;
        sum_x += x;
        sum_y += y;
      }
      if (p[2] >= ymin && x + 1 < x1) {
        pixel_count++;
        sum_x += x + 1;
        sum_y += y;
      }
    }
  }
  if (pixel_count > 0) {
    *out_x = (float)sum_x / (float)pixel_count;
    *out_y = (float)sum_y / (float)pixel_count;
  }
  return (int)pixel_count;
}

// Find the ball: best 3x3 block of orange grid cells, then refine with centroid passes
static bool locate(const uint8_t *yuv, int width, int height, BallFit *fit) {
  static uint16_t counts[max_cells];
  int cols = width / cell_size;
  int rows = height / cell_size;
  int crmin = cr_min;
  int cbmax = cb_max;
  int ymin = y_min;
  int best_count = -1;
  int best_row = 0;
  int best_col = 0;
  float cx;
  float cy;
  int pixel_count = 0;

  fit->found = false;
  fit->x = 0.0f;
  fit->y = 0.0f;
  fit->r = 0.0f;
  fit->count = 0;
  int64_t grid_start = esp_timer_get_time();
  locate_log = {};
  if (cols * rows > max_cells) {
    locate_log.fail = "grid too big";
    return false;
  }
  memset(counts, 0, sizeof(counts[0]) * cols * rows);
  for (int y = 0; y < rows * cell_size; y++) {
    const uint8_t *p = yuv + y * width * 2;
    uint16_t *row = counts + (y / cell_size) * cols;
    for (int x = 0; x < cols * cell_size; x += 2, p += 4) {
      if (pair_orange(p, crmin, cbmax)) {
        row[x / cell_size] += (p[0] >= ymin) + (p[2] >= ymin);
      }
    }
  }
  for (int r = 0; r < rows; r++) {
    for (int c = 0; c < cols; c++) {
      int sum = 0;
      for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
          int rr = r + dr;
          int cc = c + dc;
          if (rr >= 0 && rr < rows && cc >= 0 && cc < cols) {
            sum += counts[rr * cols + cc];
          }
        }
      }
      if (sum > best_count) {
        best_count = sum;
        best_row = r;
        best_col = c;
      }
    }
  }
  locate_log.best_col = best_col;
  locate_log.best_row = best_row;
  locate_log.best_count = best_count;
  locate_log.grid_us = (int)(esp_timer_get_time() - grid_start);
  if (best_count < min_ball_pixels) {
    locate_log.fail = "too few orange pixels in the grid";
    return false;
  }

  cx = (best_col + 0.5f) * cell_size;
  cy = (best_row + 0.5f) * cell_size;
  for (int i = 0; i < centroid_passes; i++) {
    pixel_count = window_centroid(yuv, width, height, cx, cy, crmin, cbmax, ymin, &cx, &cy);
    locate_log.pass_x[i] = cx;
    locate_log.pass_y[i] = cy;
    locate_log.pass_n[i] = pixel_count;
    locate_log.passes = i + 1;
    if (pixel_count < min_ball_pixels) {
      locate_log.fail = "too few orange pixels in the centroid window";
      return false;
    }
  }
  fit->found = true;
  fit->x = cx;
  fit->y = cy;
  fit->r = sqrtf((float)pixel_count / (float)M_PI);
  fit->count = pixel_count;
  return true;
}

// Per frame: locate ball (hold last / fall back to center if lost), send x, y to the control task
static void report_and_control(const uint8_t *yuv, int width, int height, int frame_ms) {
  static int prev_x = center_x;
  static int prev_y = center_y;
  static int64_t lost_us = 0;
  int x = 0;
  int y = 0;
  int64_t detect_start = esp_timer_get_time();
  bool found = locate(yuv, width, height, &job_fit);
  int detect_us = (int)(esp_timer_get_time() - detect_start);
  int queue_us = (int)(detect_start - job_ts_us);

  if (!found) {
    int64_t now = esp_timer_get_time();
    if (lost_us == 0) {
      lost_us = now;
    }
    if (now - lost_us >= lost_hold_us) {
      x = center_x;
      y = center_y;
    } else {
      x = prev_x;
      y = prev_y;
    }
  } else {
    lost_us = 0;
    x = half_px(job_fit.x);
    y = half_px(job_fit.y);
  }
  char *text = ball_msg.text;
  text[0] = 0;
  // Logs are printed on core 1, skipped while pictures stream (text would break their checksum)
  if (!stream_on && !log_verbose) {
    snprintf(text, sizeof(ball_msg.text), "x: %d, y: %d, frame: %d, q: %d, det: %d\n", x, y, frame_ms, queue_us,
             detect_us);
  }
  if (log_verbose && !stream_on) {
    const LocateLog &l = locate_log;
    int len = snprintf(text, sizeof(ball_msg.text), "[det] #%u t=%.1fms q=%.1fms grid: cell(%d,%d) n=%d in %dus", (unsigned)job_id,
                       detect_start / 1000.0f, queue_us / 1000.0f, l.best_col, l.best_row, l.best_count, l.grid_us);
    for (int i = 0; i < l.passes; i++) {
      len += snprintf(text + len, sizeof(ball_msg.text) - len, " | pass%d (%.1f,%.1f) n=%d", i + 1, l.pass_x[i], l.pass_y[i],
                      l.pass_n[i]);
    }
    if (found) {
      len += snprintf(text + len, sizeof(ball_msg.text) - len, " | FOUND x=%d y=%d r=%.1f", x, y, job_fit.r);
    } else {
      len += snprintf(text + len, sizeof(ball_msg.text) - len, " | LOST (%s) for %dms -> %s x=%d y=%d",
                      l.fail ? l.fail : "?", (int)((esp_timer_get_time() - lost_us) / 1000),
                      x == center_x && y == center_y ? "center" : "hold last", x, y);
    }
    snprintf(text + len, sizeof(ball_msg.text) - len, " | det=%dus\n", detect_us);
  }
  prev_x = x;
  prev_y = y;
  ball_msg.x = x;
  ball_msg.y = y;
  ball_msg.id = job_id;
  ball_msg.ts_us = job_ts_us;
  xQueueOverwrite(ball_queue, &ball_msg);
  detect_done.fetch_add(1);
  if (sample_count == max_samples) {  // picture still sending: drop the oldest
    memmove(samples, samples + 1, sizeof(Sample) * (max_samples - 1));
    sample_count--;
  }
  samples[sample_count++] = {(uint32_t)(job_ts_us / 1000), x, y, found};
}

// Control task (core 1): servos follow every new ball position; a slow servo write no longer holds up vision
static void control_loop(void *) {
  static BallMsg msg;
  for (;;) {
    if (xQueueReceive(ball_queue, &msg, portMAX_DELAY) != pdTRUE) {
      continue;
    }
    if (msg.text[0] != 0) {
      Serial.print(msg.text);
    }
    int64_t start = esp_timer_get_time();
    control_step(msg.x, msg.y);
    if (log_verbose && !stream_on) {
      int64_t end = esp_timer_get_time();
      Serial.printf("[ctl] #%u t=%.1fms control_step(%d, %d) %dus, %.1fms after the frame's VSYNC\n",
                    (unsigned)msg.id, start / 1000.0f, msg.x, msg.y, (int)(end - start), (end - msg.ts_us) / 1000.0f);
    }
  }
}

// Hand the finished frame to the picture sender
static void publish_picture() {
  uint8_t *swap;
  if (out_ready.load(std::memory_order_acquire) || out_yuv == nullptr) {
    return;
  }
  swap = out_yuv;
  out_yuv = job_yuv;
  job_yuv = swap;
  out_len = job_len;
  out_width = job_width;
  out_height = job_height;
  out_fit = job_fit;
  memcpy(out_samples, samples, sizeof(Sample) * sample_count);
  out_sample_count = sample_count;
  sample_count = 0;
  out_sum = checksum(out_yuv, out_len);
  out_ready.store(true, std::memory_order_release);
}

// Detect task (core 0): runs once per offered frame, vision only
static void detect_loop(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (job_ready.load(std::memory_order_acquire)) {
      report_and_control(job_yuv, job_width, job_height, job_frame_ms);
      job_done.store(true, std::memory_order_release);  // loop() publishes the picture and frees job_yuv
    }
  }
}

static size_t picture_pos = 0;
static bool picture_header_sent = false;

// Picture header: "##YUV w h checksum found x y r count n" + n times " ms x y found", then w*h*2 bytes
static int picture_header(char *text, int size) {
  int len = snprintf(text, size, "##YUV %d %d %u %d %d %d %d %d %d", out_width, out_height, (unsigned)out_sum,
                     out_fit.found ? 1 : 0, half_px(out_fit.x), half_px(out_fit.y), half_px(out_fit.r), out_fit.count,
                     out_sample_count);
  for (int i = 0; i < out_sample_count; i++) {
    const Sample &s = out_samples[i];
    len += snprintf(text + len, size - len, " %u %d %d %d", (unsigned)s.ms, s.x, s.y, s.found ? 1 : 0);
  }
  len += snprintf(text + len, size - len, "\n");
  return len;
}

// Copy a camera frame to the detect task if it is free
static bool offer_frame(const uint8_t *yuv, size_t len, int width, int height, int frame_ms, int64_t ts_us,
                        uint32_t id) {
  if (detect_task == nullptr || job_yuv == nullptr || len > frame_bytes || len == 0) {
    return false;
  }
  if (job_ready.load(std::memory_order_acquire)) {
    return false;
  }
  memcpy(job_yuv, yuv, len);
  job_len = len;
  job_width = width;
  job_height = height;
  job_frame_ms = frame_ms;
  job_ts_us = ts_us;
  job_id = id;
  job_ready.store(true, std::memory_order_release);
  xTaskNotifyGive(detect_task);
  return true;
}

// Send as much of the picture as the USB buffer takes, never blocking
static void send_picture_some() {
  size_t left;
  size_t n;
  int room;
  if (!out_ready.load(std::memory_order_acquire) || out_yuv == nullptr || out_len == 0) {
    return;
  }
  if (!picture_header_sent) {
    char header[1024];  // max: ~60 + 32 samples * 23 chars
    int header_len = picture_header(header, sizeof(header));
    if (Serial.availableForWrite() < header_len) {
      return;
    }
    Serial.write((const uint8_t *)header, header_len);
    picture_header_sent = true;
    picture_pos = 0;
  }
  room = Serial.availableForWrite();
  if (room <= 0) {
    return;
  }
  left = out_len - picture_pos;
  n = (size_t)room < left ? (size_t)room : left;
  Serial.write(out_yuv + picture_pos, n);
  picture_pos += n;
  if (picture_pos >= out_len) {
    picture_header_sent = false;
    picture_pos = 0;
    out_ready.store(false, std::memory_order_release);
  }
}

// Camera, frame buffers, then the detect task (core 0). Halts with a message on failure.
void cam_begin() {
  if (log_verbose) {
    vsync_begin();
  }
  if (!start_camera()) {
    while (true) {
      Serial.println("camera failed");
      delay(1000);
    }
  }

  // Internal RAM first: buffers in PSRAM made the camera driver drop frames
  job_yuv = (uint8_t *)heap_caps_malloc(frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  out_yuv = (uint8_t *)heap_caps_malloc(frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  bool internal = job_yuv != nullptr && out_yuv != nullptr;
  if (!internal) {
    heap_caps_free(job_yuv);
    heap_caps_free(out_yuv);
    job_yuv = (uint8_t *)heap_caps_malloc(frame_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    out_yuv = (uint8_t *)heap_caps_malloc(frame_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  }
  Serial.printf("job/out buffers in %s, internal free %u\n", internal ? "internal RAM" : "PSRAM",
                (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  if (job_yuv == nullptr || out_yuv == nullptr) {
    while (true) {
      Serial.println("out of memory");
      delay(1000);
    }
  }
  ball_queue = xQueueCreate(1, sizeof(BallMsg));
  // Above loop() (priority 1), so servos update as soon as a position arrives, even while loop() waits for a frame
  xTaskCreatePinnedToCore(control_loop, "control", 6144, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(detect_loop, "detect", 8192, nullptr, 2, &detect_task, 0);
}

// Grab frame, offer it to detection, stream picture if view.py is open
void cam_loop() {
  camera_fb_t *fb;

  static uint32_t frame_id = 0;
  static int last_vsync = 0;
  static int sum_fbs = 0, sum_offered = 0, sum_skipped = 0, sum_bad = 0;
  static int64_t sum_wait_us = 0;
  static int64_t sum_start = 0;
  if (log_verbose && !stream_on) {
    int64_t now = esp_timer_get_time();
    if (now - sum_start >= 1000000) {
      log_summary(sum_fbs, sum_offered, sum_skipped, sum_bad, sum_wait_us);
      sum_start = now;
      sum_fbs = sum_offered = sum_skipped = sum_bad = 0;
      sum_wait_us = 0;
    }
  }
  read_commands();
  int64_t wait_start = esp_timer_get_time();
  fb = esp_camera_fb_get();
  int64_t got_us = esp_timer_get_time();
  if (job_done.load(std::memory_order_acquire)) {  // detect is done with job_yuv: hand it to the picture sender
    publish_picture();
    job_done.store(false, std::memory_order_relaxed);
    job_ready.store(false, std::memory_order_release);
  }
  if (fb == nullptr) {
    if (log_verbose && !stream_on) {
      Serial.printf("[cam] fb_get returned nothing after %.1fms\n", (got_us - wait_start) / 1000.0f);
    }
    return;
  }
  frame_id++;
  int vs = vsync_count();
  int vsync_frames = (vs - last_vsync + vsync_limit) % vsync_limit;
  last_vsync = vs;
  sum_fbs++;
  sum_wait_us += got_us - wait_start;
  static int64_t last_ts = 0;
  int64_t ts = (int64_t)fb->timestamp.tv_sec * 1000000LL + fb->timestamp.tv_usec;
  int frame_ms = 0;
  if (last_ts != 0) {
    frame_ms = (int)((ts - last_ts) / 1000);
  }
  last_ts = ts;
  size_t nbytes = (size_t)fb->width * (size_t)fb->height * 2;
  if (fb->format != PIXFORMAT_YUV422 || fb->len < nbytes) {
    if (log_verbose && !stream_on) {
      sum_bad++;
      Serial.printf("[cam] #%u BAD frame: format %d len %u (want %u)\n", (unsigned)frame_id, (int)fb->format,
                    (unsigned)fb->len, (unsigned)nbytes);
    }
    esp_camera_fb_return(fb);
    return;
  }

  bool offered = offer_frame(fb->buf, nbytes, fb->width, fb->height, frame_ms, ts, frame_id);
  int64_t copied_us = esp_timer_get_time();
  (offered ? sum_offered : sum_skipped)++;
  size_t fb_len = fb->len;  // fb is not ours after the return below
  if (stream_on) {
    send_picture_some();
  }
  esp_camera_fb_return(fb);
  if (log_verbose && !stream_on) {
    int dropped = frame_ms > 0 ? (int)lroundf(frame_ms / sensor_frame_ms) - 1 : 0;
    Serial.printf("[cam] #%u t=%.1fms vsync+%d dt=%dms (~%d sensor frames dropped) waited=%.1fms age=%.1fms len=%u %s copy=%dus held=%dus\n",
                  (unsigned)frame_id, got_us / 1000.0f, vsync_frames, frame_ms, dropped, (got_us - wait_start) / 1000.0f, (got_us - ts) / 1000.0f,
                  (unsigned)fb_len, offered ? "-> detect" : "SKIPPED (detect busy)", (int)(copied_us - got_us),
                  (int)(esp_timer_get_time() - got_us));
  }
}
