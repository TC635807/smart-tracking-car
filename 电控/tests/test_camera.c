#define CAMERA_HOST_TEST 1
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../Hardware/bsp_camera.c"

#define NEAR(a,b) assert(fabsf((a)-(b)) < 0.0005f)

static void build_frame(uint8_t out[11], uint8_t mode, int16_t vx_mmps, int16_t vz_mrad)
{
  uint8_t i, x = 0;
  out[0] = 0x7B;
  out[1] = 0xA5;
  out[2] = mode;
  out[3] = (uint8_t)((vx_mmps >> 8) & 0xFF);
  out[4] = (uint8_t)(vx_mmps & 0xFF);
  out[5] = 0x00;
  out[6] = 0x00;
  out[7] = (uint8_t)((vz_mrad >> 8) & 0xFF);
  out[8] = (uint8_t)(vz_mrad & 0xFF);
  for (i = 0; i < 9; i++) x ^= out[i];
  out[9] = x;
  out[10] = 0x7D;
}

static uint8_t feed_all(const uint8_t *buf, size_t n, uint32_t *t)
{
  uint8_t ok = 0;
  for (size_t i = 0; i < n; i++)
  {
    (*t) += 1;
    ok |= Camera_FeedByte(buf[i], *t);
  }
  return ok;
}

int main(void)
{
  uint8_t f[11];
  Camera_Status_t st;
  uint32_t t = 100;

  Camera_Init();
  Camera_GetStatus(&st);
  assert(st.enabled == 1 && st.active == 0 && st.rx_frames == 0);
  assert(strcmp(Camera_LinkText(), "LINKING...") == 0);

  /* 1. Normal forward + right turn */
  build_frame(f, CAMERA_MODE_NORMAL, 150, -350);
  assert(feed_all(f, 11, &t) == 1);
  Camera_GetStatus(&st);
  assert(st.active == 1 && st.emergency == 0 && st.mode == CAMERA_MODE_NORMAL);
  assert(st.rx_frames == 1);
  NEAR(st.vx_mps, 0.15f);
  NEAR(st.vz_rad, -0.35f);
  assert(strcmp(Camera_LinkText(), "C4:RUN") == 0);

  /* 2. Sharp left turn (mode=2) with leading garbage bytes + embedded 0x7B resync */
  uint8_t noisy[15];
  noisy[0] = 0x00;
  noisy[1] = 0x7B; /* false header */
  noisy[2] = 0x11;
  noisy[3] = 0x22;
  build_frame(&noisy[4], CAMERA_MODE_LEFT, 120, 600);
  assert(feed_all(noisy, sizeof(noisy), &t) == 1);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 2 && st.mode == CAMERA_MODE_LEFT && st.emergency == 0);
  NEAR(st.vx_mps, 0.12f);
  NEAR(st.vz_rad, 0.60f);

  /* 3. Sharp right turn (mode=1) */
  build_frame(f, CAMERA_MODE_RIGHT, 120, -600);
  assert(feed_all(f, 11, &t) == 1);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 3 && st.mode == CAMERA_MODE_RIGHT);

  /* 4. Bad checksum must be rejected and preserve previous state */
  build_frame(f, CAMERA_MODE_NORMAL, 200, 100);
  f[9] ^= 0xFF;
  assert(feed_all(f, 11, &t) == 0);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 3 && st.bad_frames > 0);
  assert(st.mode == CAMERA_MODE_RIGHT);

  /* 5. Out-of-range speed (>1000 or <-1000 mm/s) or steer (>600 mrad) rejected */
  build_frame(f, CAMERA_MODE_NORMAL, 1100, 0);
  assert(feed_all(f, 11, &t) == 0);
  build_frame(f, CAMERA_MODE_NORMAL, -1100, 0);
  assert(feed_all(f, 11, &t) == 0);
  build_frame(f, CAMERA_MODE_NORMAL, 100, 650);
  assert(feed_all(f, 11, &t) == 0);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 3);

  /* 5b. Reverse K-turn speed (-220 mm/s) and zero-speed pre-steer (0, -590 mrad) accepted */
  build_frame(f, CAMERA_MODE_NORMAL, -220, -590);
  assert(feed_all(f, 11, &t) == 1);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 4 && st.emergency == 0 && st.mode == CAMERA_MODE_NORMAL);
  NEAR(st.vx_mps, -0.22f);
  NEAR(st.vz_rad, -0.59f);
  build_frame(f, CAMERA_MODE_NORMAL, 0, 590);
  assert(feed_all(f, 11, &t) == 1);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 5 && st.emergency == 1);
  NEAR(st.vx_mps, 0.0f);
  NEAR(st.vz_rad, 0.59f);

  /* 6. Inter-byte timeout (>50ms) resets partial frame and accepts next clean frame */
  build_frame(f, CAMERA_MODE_NORMAL, 100, 0);
  assert(feed_all(f, 4, &t) == 0);
  t += 80;
  build_frame(f, CAMERA_MODE_NORMAL, 0, 0); /* STOP frame */
  assert(feed_all(f, 11, &t) == 1);
  Camera_GetStatus(&st);
  assert(st.rx_frames == 6 && st.emergency == 1);
  NEAR(st.vx_mps, 0.0f);
  NEAR(st.vz_rad, 0.0f);
  assert(strcmp(Camera_LinkText(), "C4:STOP") == 0);

  /* 7. Release control / disable */
  Camera_ReleaseControl();
  Camera_GetStatus(&st);
  assert(st.active == 0);
  Camera_SetEnabled(0);
  build_frame(f, CAMERA_MODE_NORMAL, 200, 0);
  assert(feed_all(f, 11, &t) == 1);
  Camera_GetStatus(&st);
  assert(st.active == 0 && st.rx_frames == 7);

  puts("PASS: bsp_camera 11-byte protocol parser, resync, range/checksum checks, modes and stop");
  return 0;
}
