// ============================================================================
//  Tab5 Granular Sampler
//  M5Stack Tab5 (ESP32-P4, 1280x720 touch, ES8388 codec, SD slot)
//
//  - WAV files (8/16/24-bit PCM, 32-bit float, mono/stereo) from SD card,
//    with a folder browser
//  - Sample is held entirely in PSRAM
//  - LOOP mode : varispeed loop with start/length
//  - GRAIN mode: granular synthesis (position, size, density, pitch, spray,
//                pan spread, scan, reverse-grain probability)
//  - L/G MIX   : equal-power crossfade between the loop and grain engines
//  - 2 LFOs    : modulate POS, PITCH, CUTOFF, grain SIZE or LEVEL
//  - FX: drive -> SVF filter (LP/BP/HP) -> ping-pong delay -> reverb
//  - 16 presets stored on the SD card (/presets/pNN.txt)
//
//  Requires: M5Unified + M5GFX (recent version with Tab5 support),
//            arduino-esp32 3.3.x (ESP32-P4), PSRAM enabled.
// ============================================================================
#include <M5Unified.h>
#include <math.h>
#include <string.h>
#include <strings.h>

// ---------------------------- SD card --------------------------------------
// 0 = SPI mode (default, most robust), 1 = SDMMC 4-bit
#define USE_SDMMC 0
#define SD_CLK_PIN  43
#define SD_CMD_PIN  44   // = MOSI in SPI mode
#define SD_D0_PIN   39   // = MISO in SPI mode
#define SD_D1_PIN   40
#define SD_D2_PIN   41
#define SD_D3_PIN   42   // = CS   in SPI mode

#if USE_SDMMC
  #include <SD_MMC.h>
  #define FSYS SD_MMC
#else
  #include <SD.h>
  #include <SPI.h>
  #define FSYS SD
#endif

// ---------------------------- Audio config ---------------------------------
#define OUT_RATE         48000
#define BLOCK            256            // frames per render block (~5.3 ms)
#define NBUF             4
#define MAX_GRAINS       64
#define MAX_SAMPLE_BYTES (24 * 1024 * 1024)
#define DLY_SIZE         65536          // power of two (max ~1.36 s)
#define DLY_MASK         (DLY_SIZE - 1)

// ---------------------------- UI layout (landscape 1280x720) ---------------
#define SX        310
#define SW        87
#define WAVE_W    960
#define WAVE_H    200
#define WAVE_Y    70
#define ROWH      205
#define TRK_Y     36
#define TRK_H     130
#define BTN_Y     8
#define BTN_H     50
#define FILE_ROWS 10
#define FILE_Y0   90
#define MAX_ENTRIES 200

static const int ROWY[2] = {290, 505};

#define C565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))
static const uint16_t COL_BG    = C565(14, 16, 22);
static const uint16_t COL_PANEL = C565(30, 34, 46);
static const uint16_t COL_WAVEB = C565(10, 12, 16);
static const uint16_t COL_TXT   = C565(225, 230, 240);
static const uint16_t COL_DIM   = C565(105, 112, 130);
static const uint16_t COL_ACC   = C565(255, 165, 40);
static const uint16_t COL_FX    = C565(50, 200, 210);
static const uint16_t COL_ON    = C565(60, 190, 110);
static const uint16_t COL_BTN   = C565(52, 58, 76);
static const uint16_t COL_WAVE  = C565(110, 150, 200);
static const uint16_t COL_MOD   = C565(190, 120, 255);
static const uint16_t COL_RED   = C565(200, 50, 50);

// ---------------------------- Types (must be defined BEFORE the first function,
//                                  otherwise the Arduino auto-prototyper fails) ----
struct Comb { float* b; int n; int i; float s; };
struct AllP { float* b; int n; int i; };
struct Entry { char name[64]; bool isDir; };

// ---------------------------- Parameters -----------------------------------
struct Param {
  const char* name;
  float mn, mx, def;
  bool  expo;
  uint8_t page;   // 0 = source row (always visible), 1 = FX page, 2 = MOD page
  uint8_t col;    // column within the row
  float n;        // normalized 0..1 (UI)
  float v;        // actual value (read by the audio task)
};

enum {
  // Source row (page 0)
  P_POS, P_SIZE, P_DENS, P_PITCH, P_SPRAY, P_SPREAD, P_SCAN, P_REV, P_LOOPLEN, P_LEVEL,
  // FX page (page 1)
  P_CUT, P_RESO, P_DRIVE, P_DTIME, P_DFB, P_DMIX, P_RSIZE, P_RDAMP, P_RMIX,
  // MOD page (page 2)
  P_L1RATE, P_L1DEPTH, P_L2RATE, P_L2DEPTH,
  // Loop<->Grain mix: lives in the source row, but is placed last in the enum
  // so that older presets (index-based) stay compatible
  P_MIX,
  NP
};

static Param P[NP] = {
  {"POS",      0.f,    1.f,     0.25f,   false, 0, 0},
  {"SIZE",     5.f,    500.f,   80.f,    true,  0, 1},
  {"DENS",     1.f,    100.f,   12.f,    true,  0, 2},
  {"PITCH",   -24.f,   24.f,    0.f,     false, 0, 3},
  {"SPRAY",    0.f,    2000.f,  100.f,   false, 0, 4},
  {"SPREAD",   0.f,    1.f,     0.5f,    false, 0, 5},
  {"SCAN",    -2.f,    2.f,     0.f,     false, 0, 6},
  {"REV",      0.f,    1.f,     0.f,     false, 0, 7},
  {"LOOP",     0.01f,  1.f,     0.25f,   true,  0, 9},
  {"LEVEL",    0.f,    1.f,     0.5f,    false, 0, 10},
  {"CUTOFF",   20.f,   18000.f, 18000.f, true,  1, 0},
  {"RESO",     0.f,    1.f,     0.15f,   false, 1, 1},
  {"DRIVE",    0.f,    1.f,     0.f,     false, 1, 2},
  {"D.TIME",   10.f,   1000.f,  300.f,   false, 1, 3},
  {"D.FDBK",   0.f,    0.95f,   0.4f,    false, 1, 4},
  {"D.MIX",    0.f,    1.f,     0.f,     false, 1, 5},
  {"R.SIZE",   0.f,    1.f,     0.6f,    false, 1, 6},
  {"R.DAMP",   0.f,    1.f,     0.4f,    false, 1, 7},
  {"R.MIX",    0.f,    1.f,     0.f,     false, 1, 8},
  {"L1 RATE",  0.05f,  20.f,    1.f,     true,  2, 0},
  {"L1 DEPTH", 0.f,    1.f,     0.5f,    false, 2, 1},
  {"L2 RATE",  0.05f,  20.f,    0.3f,    true,  2, 3},
  {"L2 DEPTH", 0.f,    1.f,     0.5f,    false, 2, 4},
  {"L/G MIX",  0.f,    1.f,     1.f,     false, 0, 8},
};

static float nToV(const Param& p, float n) {
  return p.expo ? p.mn * powf(p.mx / p.mn, n) : p.mn + (p.mx - p.mn) * n;
}
static void setN(int i, float n) {
  n = n < 0.f ? 0.f : (n > 1.f ? 1.f : n);
  P[i].n = n;
  P[i].v = nToV(P[i], n);
}
static void setV(int i, float v) {
  Param& p = P[i];
  float n = p.expo ? logf(v / p.mn) / logf(p.mx / p.mn) : (v - p.mn) / (p.mx - p.mn);
  setN(i, n);
}
static int paramAt(int page, int col) {
  for (int i = 0; i < NP; i++)
    if (P[i].page == page && P[i].col == col) return i;
  return -1;
}

// ---------------------------- Global state ---------------------------------
static volatile bool  playing    = false;
static volatile bool  freezeScan = false;
static volatile int   filtType   = 0;       // 0=LP 1=BP 2=HP
static volatile bool  loopRestart = false;
static volatile float dispPos    = 0.f;
static volatile float meterL = 0.f, meterR = 0.f;
static volatile float dispStart = 0.f;
static volatile float dispLoop  = 0.f;

// LFOs: destination and waveform (rate/depth live in P[])
static volatile uint8_t lfoShape[2] = {0, 0};   // 0 SIN 1 TRI 2 SAW 3 SQR 4 S&H
static volatile uint8_t lfoDest[2]  = {0, 0};   // 0 OFF 1 POS 2 PITCH 3 CUT 4 SIZE 5 LEVEL
static volatile float   lfoModV[2]  = {0, 0};   // current modulation value (for display)
static const char* LFO_SHAPES[5] = {"SIN", "TRI", "SAW", "SQR", "S&H"};
static const char* LFO_DESTS[6]  = {"OFF", "POS", "PITCH", "CUT", "SIZE", "LEVEL"};

static int lowerPage = 1;                        // 1 = FX, 2 = MOD, 3 = PRESETS

// ---------------------------- Sample ----------------------------------------
static int16_t*        smp       = nullptr;
static volatile uint32_t smpFrames = 0;
static uint32_t        smpRate   = 48000;
static uint8_t         smpCh     = 1;
static volatile bool   smpReady  = false;

static float pkMin[WAVE_W], pkMax[WAVE_W];
static bool  hasPeaks = false;

// ---------------------------- Grains ----------------------------------------
struct Grain {
  bool     on;
  float    pos, inc;
  uint32_t age, len;
  float    invLen, gl, gr;
};
static Grain G[MAX_GRAINS];
static float hannTab[1025];

static uint32_t rs = 2463534242u;
static inline float rnd01() {
  rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5;
  return (rs >> 8) * (1.0f / 16777216.0f);
}

static inline void readInterp(float p, float& l, float& r) {
  uint32_t F  = smpFrames;
  uint32_t i0 = (uint32_t)p;
  if (i0 >= F) i0 = F - 1;
  float    fr = p - (float)i0;
  uint32_t i1 = i0 + 1;
  if (i1 >= F) i1 -= F;
  const float k = 1.0f / 32768.0f;
  if (smpCh == 2) {
    float a = smp[2 * i0],     b = smp[2 * i1];
    float c = smp[2 * i0 + 1], d = smp[2 * i1 + 1];
    l = (a + (b - a) * fr) * k;
    r = (c + (d - c) * fr) * k;
  } else {
    float a = smp[i0], b = smp[i1];
    l = r = (a + (b - a) * fr) * k;
  }
}

// ---------------------------- FX state -------------------------------------
static float* dlyL = nullptr;
static float* dlyR = nullptr;
static int    dlyW = 0;
static float  dtS = 14400.f;
static float  fbLpL = 0.f, fbLpR = 0.f;

static float ic1[2] = {0, 0}, ic2[2] = {0, 0};
static float cutS = 18000.f;

static Comb combs[2][8];
static AllP aps[2][4];
static const int combT[8] = {1116, 1188, 1277, 1356, 1422, 1491, 1557, 1617};
static const int apT[4]   = {556, 441, 341, 225};

static void fxInit() {
  dlyL = (float*)ps_calloc(DLY_SIZE, sizeof(float));
  dlyR = (float*)ps_calloc(DLY_SIZE, sizeof(float));
  if (!dlyL) dlyL = (float*)calloc(DLY_SIZE, sizeof(float));
  if (!dlyR) dlyR = (float*)calloc(DLY_SIZE, sizeof(float));
  for (int ch = 0; ch < 2; ch++) {
    for (int k = 0; k < 8; k++) {
      int n = (int)((combT[k] + ch * 23) * (OUT_RATE / 44100.0f));
      combs[ch][k] = {(float*)calloc(n, sizeof(float)), n, 0, 0.f};
    }
    for (int k = 0; k < 4; k++) {
      int n = (int)((apT[k] + ch * 23) * (OUT_RATE / 44100.0f));
      aps[ch][k] = {(float*)calloc(n, sizeof(float)), n, 0};
    }
  }
}

static inline float combP(Comb& c, float in, float fb, float damp) {
  float o = c.b[c.i];
  c.s = o * (1.f - damp) + c.s * damp;
  c.b[c.i] = in + c.s * fb;
  if (++c.i >= c.n) c.i = 0;
  return o;
}
static inline float apP(AllP& a, float in) {
  float bo = a.b[a.i];
  float o  = -in + bo;
  a.b[a.i] = in + bo * 0.5f;
  if (++a.i >= a.n) a.i = 0;
  return o;
}

// ---------------------------- Render ----------------------------------------
static float scanOff = 0.f;
static float spawnTimer = 0.f;
static float loopPh = 0.f;
static float gate = 0.f;
static float lfoPh[2]  = {0.f, 0.f};
static float lfoOut[2] = {0.f, 0.f};
static float lfoSh[2]  = {0.f, 0.f};

static void renderBlock(int16_t* out) {
  float bl[BLOCK], br[BLOCK];
  memset(bl, 0, sizeof(bl));
  memset(br, 0, sizeof(br));

  // ---- LFOs (control rate: once per block) ----
  float mPos = 0.f, mPitch = 0.f, mCut = 0.f, mSize = 0.f, mLvl = 0.f;
  {
    const int rIdx[2] = {P_L1RATE, P_L2RATE};
    const int dIdx[2] = {P_L1DEPTH, P_L2DEPTH};
    for (int q = 0; q < 2; q++) {
      const int dest = lfoDest[q];
      const int shp  = lfoShape[q];
      lfoPh[q] += P[rIdx[q]].v * ((float)BLOCK / OUT_RATE);
      if (lfoPh[q] >= 1.f) {
        lfoPh[q] -= floorf(lfoPh[q]);
        lfoSh[q] = rnd01() * 2.f - 1.f;
      }
      const float ph = lfoPh[q];
      float t;
      switch (shp) {
        case 0:  t = sinf(6.2831853f * ph); break;
        case 1:  t = 1.f - 4.f * fabsf(ph - 0.5f); break;
        case 2:  t = 2.f * ph - 1.f; break;
        case 3:  t = (ph < 0.5f) ? 1.f : -1.f; break;
        default: t = lfoSh[q]; break;
      }
      if (shp >= 3) lfoOut[q] += (t - lfoOut[q]) * 0.4f;   // SQR / S&H slightly smoothed
      else          lfoOut[q] = t;
      const float depth = P[dIdx[q]].v;
      const float m = (dest == 0) ? 0.f : lfoOut[q] * depth;
      lfoModV[q] = m;
      switch (dest) {
        case 1: mPos   += m * 0.5f;  break;            // +-50 % of file length
        case 2: mPitch += m * 12.f;  break;            // +-12 semitones
        case 3: mCut   += m;         break;            // +-4 octaves (see below)
        case 4: mSize  += m;         break;            // +-2 octaves
        case 5: mLvl   += 0.5f * (m - depth); break;   // Tremolo
        default: break;
      }
    }
  }
  float lvlGain = 1.f + mLvl;
  if (lvlGain < 0.f) lvlGain = 0.f;

  const bool  pl    = playing;
  const float level = P[P_LEVEL].v * lvlGain;
  const float gTarget = pl ? 1.f : 0.f;

  if (smpReady && smpFrames > 64) {
    const float F        = (float)smpFrames;
    const float sr       = (float)smpRate;
    const float ratioSrc = sr / (float)OUT_RATE;
    const float pitchR   = exp2f((P[P_PITCH].v + mPitch) / 12.f);

    // Gate ramp (computed once per block, shared by both engines)
    float gt[BLOCK];
    for (int i = 0; i < BLOCK; i++) {
      gate += (gTarget - gate) * 0.003f;
      gt[i] = gate;
    }
    // Loop <-> Grain crossfade (equal power): 0 = loop only, 1 = grain only
    const float mixV   = P[P_MIX].v;
    const float gLoop  = cosf(mixV * 1.5707963f);
    const float gGrain = sinf(mixV * 1.5707963f);

    // ------------------------------ GRAIN -------------------------------------
    {
      if (!freezeScan) {
        scanOff += P[P_SCAN].v * (sr / F) * ((float)BLOCK / OUT_RATE);
        scanOff -= floorf(scanOff);
      }
      float eff = P[P_POS].v + mPos + scanOff;
      eff -= floorf(eff);
      dispPos = eff;

      const float dens     = P[P_DENS].v;
      const float sizeSec  = fmaxf(0.002f, P[P_SIZE].v * 0.001f * exp2f(mSize * 2.f));
      const float sizeS    = sizeSec * OUT_RATE;
      const float interval = OUT_RATE / dens;
      const float overlap  = dens * sizeSec;
      const float gn       = 1.f / sqrtf(fmaxf(1.f, overlap * 0.5f));
      const float sprayF   = P[P_SPRAY].v * 0.001f * sr;
      const float spread   = P[P_SPREAD].v;
      const float revP     = P[P_REV].v;
      const bool  spawnOn  = pl && (gGrain > 0.001f);

      for (int i = 0; i < BLOCK; i++) {
        if (spawnOn) {
          spawnTimer -= 1.f;
          if (spawnTimer <= 0.f) {
            spawnTimer += interval * (0.8f + 0.4f * rnd01());
            for (int k = 0; k < MAX_GRAINS; k++) {
              if (G[k].on) continue;
              Grain& g = G[k];
              float st = eff * F + (rnd01() * 2.f - 1.f) * sprayF;
              st = fmodf(st, F);
              if (st < 0.f) st += F;
              if (st >= F) st = 0.f;
              g.age = 0;
              g.len = (uint32_t)fmaxf(32.f, sizeS);
              g.invLen = 1.f / (float)g.len;
              const float incA = pitchR * ratioSrc;
              if (rnd01() < revP) {                 // reverse grain: read the segment backwards
                st += (float)g.len * incA;
                st = fmodf(st, F);
                if (st >= F) st = 0.f;
                g.inc = -incA;
              } else {
                g.inc = incA;
              }
              g.pos = st;
              float pan = 0.5f + (rnd01() - 0.5f) * spread;
              g.gl = cosf(pan * 1.5707963f) * 1.41421356f * gn;
              g.gr = sinf(pan * 1.5707963f) * 1.41421356f * gn;
              g.on = true;
              break;
            }
          }
        }
        float mL = 0.f, mR = 0.f;
        for (int k = 0; k < MAX_GRAINS; k++) {
          Grain& g = G[k];
          if (!g.on) continue;
          int wi = (int)((float)g.age * g.invLen * 1023.f);
          float w = hannTab[wi];
          float sl, sr2;
          readInterp(g.pos, sl, sr2);
          mL += sl * w * g.gl;
          mR += sr2 * w * g.gr;
          g.pos += g.inc;
          if (g.pos >= F) g.pos -= F;
          else if (g.pos < 0.f) g.pos += F;
          if (++g.age >= g.len) g.on = false;
        }
        bl[i] += mL * gt[i] * level * gGrain;
        br[i] += mR * gt[i] * level * gGrain;
      }
    }

    // ------------------------------- LOOP -------------------------------------
    {
      float posN = P[P_POS].v + mPos;
      posN = posN < 0.f ? 0.f : (posN > 1.f ? 1.f : posN);
      dispStart = posN;
      float start = posN * F;
      float len   = fmaxf(256.f, P[P_LOOPLEN].v * F);
      float end   = fminf(F, start + len);
      if (end - start < 256.f) start = fmaxf(0.f, end - 256.f);
      const float inc  = pitchR * ratioSrc;
      const float fade = fmaxf(8.f, fminf(128.f, (end - start) * 0.25f));
      if (loopRestart) { loopPh = start; loopRestart = false; }

      for (int i = 0; i < BLOCK; i++) {
        if (loopPh < start || loopPh >= end) loopPh = start;
        float f = fminf(1.f, fminf((loopPh - start) / fade, (end - loopPh) / fade));
        float sl, sr2;
        readInterp(loopPh, sl, sr2);
        loopPh += inc;
        if (loopPh >= end) loopPh = start + (loopPh - end);
        bl[i] += sl * f * gt[i] * level * gLoop;
        br[i] += sr2 * f * gt[i] * level * gLoop;
      }
      dispLoop = loopPh / F;
    }
  }

  // ------------------------------ FX ----------------------------------------
  const float drive  = P[P_DRIVE].v;
  const float dG     = 1.f + drive * 9.f;
  const float dComp  = 1.f / (1.f + 0.3f * (dG - 1.f));
  const bool  doDrv  = drive > 0.005f;

  cutS += (P[P_CUT].v * exp2f(mCut * 4.f) - cutS) * 0.35f;
  float fc = cutS;
  if (fc > 0.45f * OUT_RATE) fc = 0.45f * OUT_RATE;
  if (fc < 20.f) fc = 20.f;
  const int   ft   = filtType;
  const bool  doF  = !(ft == 0 && fc >= 17900.f && fabsf(mCut) < 0.0001f);
  const float g    = tanf(3.14159265f * fc / OUT_RATE);
  const float k    = 2.f - 1.9f * P[P_RESO].v;
  const float a1   = 1.f / (1.f + g * (g + k));
  const float a2   = g * a1;
  const float a3   = g * a2;

  const float dTarget = fmaxf(2.f, P[P_DTIME].v * 0.001f * OUT_RATE);
  const float dFb     = P[P_DFB].v;
  const float dMix    = P[P_DMIX].v;

  const float rMix  = P[P_RMIX].v;
  const float rFb   = 0.7f + P[P_RSIZE].v * 0.28f;
  const float rDamp = P[P_RDAMP].v * 0.4f;

  float pkL = 0.f, pkR = 0.f;

  for (int i = 0; i < BLOCK; i++) {
    float x[2] = {bl[i], br[i]};

    if (doDrv) {
      x[0] = tanhf(x[0] * dG) * dComp;
      x[1] = tanhf(x[1] * dG) * dComp;
    }
    if (doF) {
      for (int c = 0; c < 2; c++) {
        float v3 = x[c] - ic2[c];
        float v1 = a1 * ic1[c] + a2 * v3;
        float v2 = ic2[c] + a2 * ic1[c] + a3 * v3;
        ic1[c] = 2.f * v1 - ic1[c];
        ic2[c] = 2.f * v2 - ic2[c];
        x[c] = (ft == 0) ? v2 : (ft == 1 ? v1 * k : x[c] - k * v1 - v2);
      }
    }
    float l = x[0], r = x[1];

    // Ping-Pong Delay
    dtS += (dTarget - dtS) * 0.0008f;
    float rp = (float)dlyW - dtS;
    if (rp < 0.f) rp += DLY_SIZE;
    int   i0 = ((int)rp) & DLY_MASK;
    int   i1 = (i0 + 1) & DLY_MASK;
    float fr = rp - floorf(rp);
    float yl = dlyL[i0] + (dlyL[i1] - dlyL[i0]) * fr;
    float yr = dlyR[i0] + (dlyR[i1] - dlyR[i0]) * fr;
    fbLpL += (yl - fbLpL) * 0.35f;
    fbLpR += (yr - fbLpR) * 0.35f;
    dlyL[dlyW] = l + fbLpR * dFb;
    dlyR[dlyW] = r + fbLpL * dFb;
    dlyW = (dlyW + 1) & DLY_MASK;
    l += yl * dMix;
    r += yr * dMix;

    // Reverb (Freeverb)
    if (rMix > 0.002f) {
      float in = (l + r) * 0.015f;
      float w[2];
      for (int c = 0; c < 2; c++) {
        float acc = 0.f;
        for (int q = 0; q < 8; q++) acc += combP(combs[c][q], in, rFb, rDamp);
        for (int q = 0; q < 4; q++) acc = apP(aps[c][q], acc);
        w[c] = acc;
      }
      l = l * (1.f - 0.4f * rMix) + 3.f * rMix * w[0];
      r = r * (1.f - 0.4f * rMix) + 3.f * rMix * w[1];
    }

    l = tanhf(l);
    r = tanhf(r);
    float al = fabsf(l), ar = fabsf(r);
    if (al > pkL) pkL = al;
    if (ar > pkR) pkR = ar;
    out[2 * i]     = (int16_t)(l * 32000.f);
    out[2 * i + 1] = (int16_t)(r * 32000.f);
  }
  meterL = fmaxf(pkL, meterL * 0.85f);
  meterR = fmaxf(pkR, meterR * 0.85f);
}

static int16_t outBuf[NBUF][BLOCK * 2];

static void audioTask(void*) {
  int bi = 0;
  for (;;) {
    renderBlock(outBuf[bi]);
    while (M5.Speaker.isPlaying(0) >= 2) vTaskDelay(1);
    M5.Speaker.playRaw(outBuf[bi], BLOCK * 2, OUT_RATE, true, 1, 0, false);
    bi = (bi + 1) % NBUF;
  }
}

// ---------------------------- WAV loading ----------------------------------
static bool loadWav(const char* path, char* err) {
  File f = FSYS.open(path, "r");
  if (!f) { strcpy(err, "open failed"); return false; }

  uint8_t hdr[12];
  if (f.read(hdr, 12) != 12 || memcmp(hdr, "RIFF", 4) || memcmp(hdr + 8, "WAVE", 4)) {
    strcpy(err, "no WAV"); f.close(); return false;
  }
  uint16_t tag = 0, ch = 0, bits = 0;
  uint32_t rate = 0, dataSize = 0;
  bool haveFmt = false, haveData = false;

  while (f.available() >= 8) {
    uint8_t ck[8];
    if (f.read(ck, 8) != 8) break;
    uint32_t sz = ck[4] | (ck[5] << 8) | (ck[6] << 16) | ((uint32_t)ck[7] << 24);
    if (!memcmp(ck, "fmt ", 4)) {
      uint8_t fmt[40] = {0};
      uint32_t rd = sz < 40 ? sz : 40;
      f.read(fmt, rd);
      tag  = fmt[0] | (fmt[1] << 8);
      ch   = fmt[2] | (fmt[3] << 8);
      rate = fmt[4] | (fmt[5] << 8) | (fmt[6] << 16) | ((uint32_t)fmt[7] << 24);
      bits = fmt[14] | (fmt[15] << 8);
      if (tag == 0xFFFE && sz >= 26) tag = fmt[24] | (fmt[25] << 8);
      if (sz > rd) f.seek(f.position() + (sz - rd));
      if (sz & 1) f.seek(f.position() + 1);
      haveFmt = true;
    } else if (!memcmp(ck, "data", 4)) {
      dataSize = sz;
      haveData = true;
      break;
    } else {
      f.seek(f.position() + sz + (sz & 1));
    }
  }
  if (!haveFmt || !haveData) { strcpy(err, "bad header"); f.close(); return false; }
  if (ch < 1 || ch > 2) { strcpy(err, "max 2 channels"); f.close(); return false; }
  bool okFmt = ((tag == 1) && (bits == 8 || bits == 16 || bits == 24 || bits == 32)) ||
               (tag == 3 && bits == 32);
  if (!okFmt) { strcpy(err, "unsupported format"); f.close(); return false; }

  uint32_t bps    = bits / 8;
  uint32_t align  = bps * ch;
  uint32_t remain = f.size() - f.position();
  if (dataSize > remain) dataSize = remain;
  uint32_t frames = dataSize / align;
  uint32_t maxFr  = MAX_SAMPLE_BYTES / (2 * ch);
  if (frames > maxFr) frames = maxFr;
  if (frames < 128) { strcpy(err, "too short"); f.close(); return false; }

  int16_t* buf = (int16_t*)ps_malloc((size_t)frames * ch * 2);
  if (!buf) { strcpy(err, "PSRAM full"); f.close(); return false; }

  const uint32_t CH_FR = 2048;
  uint8_t* tmp = (uint8_t*)malloc(CH_FR * align);
  if (!tmp) { free(buf); strcpy(err, "no RAM"); f.close(); return false; }

  uint32_t done = 0;
  while (done < frames) {
    uint32_t nf = frames - done;
    if (nf > CH_FR) nf = CH_FR;
    size_t nb = (size_t)nf * align;
    if (f.read(tmp, nb) != nb) break;
    int16_t* dst = buf + (size_t)done * ch;
    uint32_t ns  = nf * ch;
    if (bits == 16) {
      memcpy(dst, tmp, ns * 2);
    } else if (bits == 8) {
      for (uint32_t s = 0; s < ns; s++) dst[s] = (int16_t)(((int)tmp[s] - 128) << 8);
    } else if (bits == 24) {
      for (uint32_t s = 0; s < ns; s++) {
        const uint8_t* p = tmp + 3 * s;
        dst[s] = (int16_t)(((int8_t)p[2] << 8) | p[1]);
      }
    } else if (tag == 3) {
      const float* fp = (const float*)tmp;
      for (uint32_t s = 0; s < ns; s++) {
        float v = fp[s];
        if (v > 1.f) v = 1.f;
        if (v < -1.f) v = -1.f;
        dst[s] = (int16_t)(v * 32767.f);
      }
    } else {
      const int32_t* ip = (const int32_t*)tmp;
      for (uint32_t s = 0; s < ns; s++) dst[s] = (int16_t)(ip[s] >> 16);
    }
    done += nf;
  }
  free(tmp);
  f.close();
  if (done < 128) { free(buf); strcpy(err, "read error"); return false; }

  // Swap in the new sample (audio output is muted beforehand via smpReady)
  int16_t* old = smp;
  smp       = buf;
  smpCh     = (uint8_t)ch;
  smpRate   = rate;
  smpFrames = done;
  if (old) free(old);
  return true;
}

static void buildPeaks() {
  const uint32_t F = smpFrames;
  for (int c = 0; c < WAVE_W; c++) {
    uint32_t s0 = (uint64_t)c * F / WAVE_W;
    uint32_t s1 = (uint64_t)(c + 1) * F / WAVE_W;
    if (s1 <= s0) s1 = s0 + 1;
    uint32_t step = (s1 - s0) / 64;
    if (step < 1) step = 1;
    float mn = 1.f, mx = -1.f;
    for (uint32_t s = s0; s < s1 && s < F; s += step) {
      float v = (smpCh == 2) ? (smp[2 * s] + smp[2 * s + 1]) * 0.5f : (float)smp[s];
      v *= (1.f / 32768.f);
      if (v < mn) mn = v;
      if (v > mx) mx = v;
    }
    if (mn > mx) mn = mx = 0.f;
    pkMin[c] = mn;
    pkMax[c] = mx;
  }
  hasPeaks = true;
}

// ---------------------------- File browser ---------------------------------
static Entry entries[MAX_ENTRIES];
static int   entryCount = 0;
static char  curDir[96] = "/";
static char  loadedPath[96] = "";
static int   filePage = 0;
static char infoName[40] = "";
static char infoLine[64] = "no sample";

static bool sdOK = false;

#define PRESET_DIR "/presets"
#define NPRESET    16
static bool presetExists[NPRESET];
static char presetName[NPRESET][16];
static int  lastPreset = -1;
static bool saveMode   = false;

static bool sdInit() {
#if USE_SDMMC
  FSYS.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN, SD_D1_PIN, SD_D2_PIN, SD_D3_PIN);
  return FSYS.begin("/sdcard", false, false, SDMMC_FREQ_HIGHSPEED);
#else
  SPI.begin(SD_CLK_PIN, SD_D0_PIN, SD_CMD_PIN, SD_D3_PIN);
  return FSYS.begin(SD_D3_PIN, SPI, 20000000);
#endif
}

static bool endsWavCI(const char* s) {
  size_t n = strlen(s);
  if (n < 5) return false;
  const char* e = s + n - 4;
  return (e[0] == '.') && (tolower(e[1]) == 'w') && (tolower(e[2]) == 'a') && (tolower(e[3]) == 'v');
}

static int cmpEntry(const void* a, const void* b) {
  const Entry* x = (const Entry*)a;
  const Entry* y = (const Entry*)b;
  if (x->isDir != y->isDir) return x->isDir ? -1 : 1;
  return strcasecmp(x->name, y->name);
}

// Reads the contents of curDir: folders first, then .wav files (alphabetical)
static void listDir() {
  entryCount = 0;
  filePage = 0;
  bool sub = strcmp(curDir, "/") != 0;
  if (sub) {
    strcpy(entries[0].name, "..");
    entries[0].isDir = true;
    entryCount = 1;
  }
  int start = entryCount;
  File root = FSYS.open(curDir);
  if (root && root.isDirectory()) {
    File f = root.openNextFile();
    while (f && entryCount < MAX_ENTRIES) {
      String nm = f.name();
      int sl = nm.lastIndexOf('/');
      if (sl >= 0) nm = nm.substring(sl + 1);
      bool dir = f.isDirectory();
      if (nm.length() && nm[0] != '.' && nm != "System Volume Information" &&
          (dir || endsWavCI(nm.c_str()))) {
        strncpy(entries[entryCount].name, nm.c_str(), 63);
        entries[entryCount].name[63] = 0;
        entries[entryCount].isDir = dir;
        entryCount++;
      }
      f.close();
      f = root.openNextFile();
    }
  }
  if (root) root.close();
  qsort(entries + start, entryCount - start, sizeof(Entry), cmpEntry);
}

static void entryPath(int idx, char* out, size_t n) {
  if (strcmp(curDir, "/") == 0) snprintf(out, n, "/%s", entries[idx].name);
  else snprintf(out, n, "%s/%s", curDir, entries[idx].name);
}

static void dirUp() {
  char* sl = strrchr(curDir, '/');
  if (!sl || sl == curDir) strcpy(curDir, "/");
  else *sl = 0;
}

// ---------------------------- Drawing --------------------------------------
static M5Canvas wave(&M5.Display);
static M5Canvas lfoCv(&M5.Display);
#define LFO_X (SX + 6 * SW)
#define LFO_W (WAVE_W - 6 * SW)
static bool sliderDirty[NP];
static bool btnDirty = true, filesDirty = true, infoDirty = true, lowerDirty = true;
static char toast[32] = "";
static uint32_t toastUntil = 0;
static bool toastShown = false;

static void txt(const char* s, int x, int y, uint16_t fg, uint16_t bg, const lgfx::IFont* font,
                float size, uint8_t datum) {
  auto& d = M5.Display;
  d.setFont(font);
  d.setTextSize(size);
  d.setTextDatum(datum);
  d.setTextColor(fg, bg);
  d.drawString(s, x, y);
}

static void drawBtn(int x, int y, int w, int h, const char* s, uint16_t bg) {
  auto& d = M5.Display;
  d.fillRoundRect(x, y, w, h, 8, bg);
  txt(s, x + w / 2, y + h / 2, COL_TXT, bg, &fonts::Font4, 1.0f, middle_center);
}

static bool sliderActive(int i) {
  const float m = P[P_MIX].v;
  const bool g = m > 0.01f, l = m < 0.99f;
  if (i == P_LOOPLEN) return l;
  if (i == P_SIZE || i == P_DENS || i == P_SPRAY || i == P_SPREAD || i == P_SCAN || i == P_REV) return g;
  return true;
}

static void valueText(int i, char* b) {
  float v = P[i].v;
  switch (i) {
    case P_SIZE: case P_SPRAY: case P_DTIME: snprintf(b, 24, "%.0f ms", v); break;
    case P_DENS:  snprintf(b, 24, "%.1f Hz", v); break;
    case P_L1RATE: case P_L2RATE: snprintf(b, 24, "%.2f Hz", v); break;
    case P_MIX:
      if (v < 0.01f) snprintf(b, 24, "LOOP");
      else if (v > 0.99f) snprintf(b, 24, "GRAIN");
      else snprintf(b, 24, "L%.0f G%.0f", (1.f - v) * 100.f, v * 100.f);
      break;
    case P_PITCH: snprintf(b, 24, "%+.1f st", v); break;
    case P_SCAN:  snprintf(b, 24, "%+.2fx", v); break;
    case P_CUT:
      if (v >= 1000.f) snprintf(b, 24, "%.1f kHz", v / 1000.f);
      else snprintf(b, 24, "%.0f Hz", v);
      break;
    default: snprintf(b, 24, "%.0f%%", v * 100.f); break;
  }
}

static void drawSlider(int i) {
  auto& d = M5.Display;
  int col = P[i].col, row = (P[i].page == 0) ? 0 : 1;
  int x = SX + col * SW, y = ROWY[row];
  bool act = sliderActive(i);
  uint16_t pc = (P[i].page == 0) ? COL_ACC : (P[i].page == 1 ? COL_FX : COL_MOD);
  uint16_t acc = act ? pc : COL_DIM;
  d.fillRoundRect(x + 2, y, SW - 4, ROWH - 6, 8, COL_PANEL);
  txt(P[i].name, x + SW / 2, y + 6, act ? COL_TXT : COL_DIM, COL_PANEL, &fonts::Font2, 1.15f, top_center);
  int tx = x + SW / 2 - 5, ty = y + TRK_Y;
  d.fillRoundRect(tx, ty, 10, TRK_H, 5, COL_BG);
  int ky = ty + (int)((1.f - P[i].n) * (TRK_H - 1));
  d.fillRoundRect(tx, ky, 10, ty + TRK_H - ky, 5, acc);
  d.fillRoundRect(x + SW / 2 - 22, ky - 10, 44, 20, 6, acc);
  char buf[24];
  valueText(i, buf);
  txt(buf, x + SW / 2, y + TRK_Y + TRK_H + 10, COL_TXT, COL_PANEL, &fonts::Font2, 1.15f, top_center);
}

static const char* mixLabel() {
  float m = P[P_MIX].v;
  return m < 0.01f ? "LOOP" : (m > 0.99f ? "GRAIN" : "MIX");
}

static void drawButtons() {
  drawBtn(310, BTN_Y, 150, BTN_H, playing ? "STOP" : "PLAY", playing ? COL_ON : COL_BTN);
  drawBtn(470, BTN_Y, 150, BTN_H, mixLabel(), COL_BTN);
  drawBtn(630, BTN_Y, 150, BTN_H, "FREEZE", freezeScan ? COL_ACC : COL_BTN);
  const char* ft[3] = {"FILT LP", "FILT BP", "FILT HP"};
  drawBtn(790, BTN_Y, 150, BTN_H, ft[filtType], COL_BTN);
  const char* pg[3] = {"PG: FX", "PG: MOD", "PG: PRE"};
  drawBtn(950, BTN_Y, 150, BTN_H, pg[lowerPage - 1], COL_BTN);
  drawBtn(1110, BTN_Y, 150, BTN_H, saveMode ? "SAVE" : "LOAD", saveMode ? COL_RED : COL_BTN);
}

static void truncName(const char* in, char* out, int maxc) {
  const char* base = strrchr(in, '/');
  base = base ? base + 1 : in;
  int n = strlen(base);
  if (n <= maxc) { strcpy(out, base); return; }
  strncpy(out, base, maxc - 2);
  out[maxc - 2] = '.';
  out[maxc - 1] = '.';
  out[maxc] = 0;
}

static void drawFiles() {
  auto& d = M5.Display;
  d.fillRect(0, 64, 304, 656, COL_BG);

  // path line + page indicator
  char hp[40];
  int L = strlen(curDir);
  if (L > 24) snprintf(hp, sizeof(hp), "..%s", curDir + L - 22);
  else strcpy(hp, curDir);
  txt(hp, 8, 76, COL_FX, COL_BG, &fonts::Font2, 1.3f, middle_left);
  int pages = (entryCount + FILE_ROWS - 1) / FILE_ROWS;
  if (pages > 1) {
    char pg[16];
    snprintf(pg, sizeof(pg), "%d/%d", filePage + 1, pages);
    txt(pg, 298, 76, COL_DIM, COL_BG, &fonts::Font2, 1.3f, middle_right);
  }

  for (int r = 0; r < FILE_ROWS; r++) {
    int idx = filePage * FILE_ROWS + r;
    if (idx >= entryCount) break;
    int y = FILE_Y0 + r * 52;
    Entry& e = entries[idx];
    bool sel = false;
    if (!e.isDir) {
      char full[96];
      entryPath(idx, full, sizeof(full));
      sel = (strcmp(full, loadedPath) == 0);
    }
    uint16_t bg = sel ? COL_ACC : COL_PANEL;
    d.fillRoundRect(5, y, 292, 48, 6, bg);
    int tx = 14;
    uint16_t fg = sel ? COL_BG : COL_TXT;
    if (e.isDir) {
      d.fillRect(12, y + 13, 12, 6, COL_FX);          // folder icon
      d.fillRoundRect(12, y + 17, 26, 18, 3, COL_FX);
      tx = 48;
      fg = COL_FX;
    }
    char nm[40];
    truncName(e.name, nm, e.isDir ? 17 : 24);
    txt(nm, tx, y + 24, fg, bg, &fonts::Font2, 1.3f, middle_left);
  }
  if (entryCount == 0) {
    txt(sdOK ? "no .wav files" : "no SD card", 150, 300, COL_DIM, COL_BG, &fonts::Font2, 1.3f, middle_center);
  }
  drawBtn(5, 648, 140, 62, "PREV", COL_BTN);
  drawBtn(157, 648, 140, 62, "NEXT", COL_BTN);
}

static void drawInfo() {
  M5.Display.fillRect(0, 4, 304, 58, COL_BG);
  txt(infoName, 8, 8, COL_TXT, COL_BG, &fonts::Font2, 1.3f, top_left);
  txt(toastShown ? toast : infoLine, 8, 34, toastShown ? COL_ACC : COL_DIM, COL_BG,
      &fonts::Font2, 1.3f, top_left);
}

static void setToast(const char* m) {
  strncpy(toast, m, 31);
  toast[31] = 0;
  toastUntil = millis() + 1800;
  toastShown = true;
  drawInfo();
}

// ----- LFO display (MOD page) -----
#define LFO_HIST 192
static float lfoHist[2][LFO_HIST];
static int   lfoHi = 0;

static void lfoHistPush() {
  for (int k = 0; k < 2; k++) lfoHist[k][lfoHi] = lfoModV[k];
  lfoHi = (lfoHi + 1) % LFO_HIST;
}

static void drawLfoMon() {
  lfoCv.fillSprite(COL_PANEL);
  lfoCv.drawFastHLine(0, 99, LFO_W, COL_BG);
  for (int k = 0; k < 2; k++) {
    int mid = k * 100 + 50;
    lfoCv.drawFastHLine(0, mid, LFO_W, COL_BTN);
    for (int j = 1; j < LFO_HIST; j++) {
      float v0 = lfoHist[k][(lfoHi + j - 1) % LFO_HIST];
      float v1 = lfoHist[k][(lfoHi + j) % LFO_HIST];
      lfoCv.drawLine(((j - 1) * LFO_W) / LFO_HIST, mid - (int)(v0 * 42.f), (j * LFO_W) / LFO_HIST, mid - (int)(v1 * 42.f), COL_MOD);
    }
    char lb[24];
    snprintf(lb, sizeof(lb), "L%d > %s", k + 1, LFO_DESTS[lfoDest[k]]);
    lfoCv.setFont(&fonts::Font2);
    lfoCv.setTextSize(1.0f);
    lfoCv.setTextDatum(top_left);
    lfoCv.setTextColor(COL_DIM);
    lfoCv.drawString(lb, 6, k * 100 + 4);
  }
  lfoCv.pushSprite(LFO_X, ROWY[1]);
}

static void drawLfoButtons() {
  auto& d = M5.Display;
  for (int k = 0; k < 2; k++) {
    int col = (k == 0) ? 2 : 5;
    int x = SX + col * SW + 2, w = SW - 4;
    for (int b = 0; b < 2; b++) {
      int y = ROWY[1] + (b == 0 ? 0 : 102);
      d.fillRoundRect(x, y, w, 97, 8, COL_PANEL);
      char cap[16];
      snprintf(cap, sizeof(cap), "L%d %s", k + 1, b == 0 ? "SHAPE" : "DEST");
      txt(cap, x + w / 2, y + 10, COL_DIM, COL_PANEL, &fonts::Font2, 1.0f, top_center);
      const char* val = (b == 0) ? LFO_SHAPES[lfoShape[k]] : LFO_DESTS[lfoDest[k]];
      uint16_t vc = (b == 1 && lfoDest[k] == 0) ? COL_DIM : COL_MOD;
      txt(val, x + w / 2, y + 58, vc, COL_PANEL, &fonts::Font4, 0.85f, middle_center);
    }
  }
}

// ----- Preset grid (PRESET page) -----
static void drawPresetGrid() {
  auto& d = M5.Display;
  for (int s = 0; s < NPRESET; s++) {
    int c = s % 8, r = s / 8;
    int x = SX + c * 120 + 2, y = ROWY[1] + r * 102, w = 116, h = 96;
    uint16_t bg = presetExists[s] ? COL_BTN : COL_PANEL;
    d.fillRoundRect(x, y, w, h, 8, bg);
    if (saveMode) d.drawRoundRect(x, y, w, h, 8, COL_RED);
    else if (s == lastPreset) d.drawRoundRect(x, y, w, h, 8, COL_ACC);
    char num[8];
    snprintf(num, sizeof(num), "%02d", s + 1);
    txt(num, x + w / 2, y + 34, presetExists[s] ? COL_TXT : COL_DIM, bg, &fonts::Font4, 1.0f, middle_center);
    const char* nm = presetExists[s] ? (presetName[s][0] ? presetName[s] : "saved") : "empty";
    txt(nm, x + w / 2, y + 72, COL_DIM, bg, &fonts::Font2, 1.0f, middle_center);
  }
}

// Lower row, depending on the selected page (FX / MOD / PRESETS)
static void drawLower() {
  M5.Display.fillRect(SX, ROWY[1] - 4, WAVE_W, ROWH + 8, COL_BG);
  if (lowerPage == 3) { drawPresetGrid(); return; }
  for (int i = 0; i < NP; i++)
    if (P[i].page == lowerPage) drawSlider(i);
  if (lowerPage == 2) { drawLfoButtons(); drawLfoMon(); }
}

static void drawStatic() {
  M5.Display.fillScreen(COL_BG);
  drawButtons();
  drawFiles();
  drawInfo();
  for (int i = 0; i < NP; i++)
    if (P[i].page == 0) drawSlider(i);
  drawLower();
}

static void drawWave() {
  wave.fillSprite(COL_WAVEB);
  const int c0 = WAVE_H / 2;
  if (smpReady && hasPeaks) {
    for (int c = 0; c < WAVE_W; c++) {
      int y1 = c0 - (int)(pkMax[c] * 94.f);
      int y2 = c0 - (int)(pkMin[c] * 94.f);
      if (y2 <= y1) y2 = y1 + 1;
      wave.drawFastVLine(c, y1, y2 - y1, COL_WAVE);
    }
    float pos = dispStart;
    const float mixV = P[P_MIX].v;
    if (mixV > 0.01f) {
      float sprayN = P[P_SPRAY].v * 0.001f * smpRate / (float)smpFrames;
      float eff = dispPos;
      int xa = (int)((eff - sprayN) * WAVE_W), xb = (int)((eff + sprayN) * WAVE_W);
      if (xa < 0) xa = 0;
      if (xb > WAVE_W) xb = WAVE_W;
      if (xb > xa) wave.fillRect(xa, WAVE_H - 8, xb - xa, 8, COL_FX);
      int xp = (int)(eff * WAVE_W);
      wave.drawFastVLine(xp, 0, WAVE_H, COL_ACC);
      wave.drawFastVLine(xp + 1, 0, WAVE_H, COL_ACC);
      const float F = (float)smpFrames;
      for (int k = 0; k < MAX_GRAINS; k++) {
        if (!G[k].on) continue;
        int gx = (int)(G[k].pos / F * WAVE_W);
        int gy = 20 + ((k * 37) % 150);
        wave.fillCircle(gx, gy, 4, TFT_WHITE);
      }
    }
    if (mixV < 0.99f) {
      float len = P[P_LOOPLEN].v;
      int xs = (int)(pos * WAVE_W);
      int xe = (int)(fminf(1.f, pos + len) * WAVE_W);
      wave.fillRect(xs, 0, xe - xs, 6, COL_ACC);
      wave.drawFastVLine(xs, 0, WAVE_H, COL_ACC);
      wave.drawFastVLine(xe - 1, 0, WAVE_H, COL_ACC);
      int xp = (int)(dispLoop * WAVE_W);
      wave.drawFastVLine(xp, 0, WAVE_H, TFT_WHITE);
    }
  } else {
    wave.setTextDatum(middle_center);
    wave.setTextColor(COL_DIM, COL_WAVEB);
    wave.setFont(&fonts::Font4);
    wave.drawString("load a sample from the SD card", WAVE_W / 2, c0);
  }
  // level meter
  float ml = meterL > 1.f ? 1.f : meterL, mr = meterR > 1.f ? 1.f : meterR;
  int hl = (int)(ml * (WAVE_H - 8)), hr = (int)(mr * (WAVE_H - 8));
  wave.fillRect(WAVE_W - 22, WAVE_H - 4 - hl, 8, hl, ml > 0.95f ? TFT_RED : COL_ON);
  wave.fillRect(WAVE_W - 12, WAVE_H - 4 - hr, 8, hr, mr > 0.95f ? TFT_RED : COL_ON);
  wave.pushSprite(SX, WAVE_Y);
}

// ---------------------------- Loading a file -------------------------------
static void loadPath(const char* path) {
  smpReady = false;
  vTaskDelay(pdMS_TO_TICKS(30));          // let the running audio block finish
  memset(G, 0, sizeof(G));
  strcpy(infoName, "loading...");
  infoLine[0] = 0;
  drawInfo();

  char err[32] = "";
  bool ok = loadWav(path, err);
  if (ok) {
    buildPeaks();
    strncpy(loadedPath, path, 95);
    loadedPath[95] = 0;
    truncName(path, infoName, 28);
    snprintf(infoLine, sizeof(infoLine), "%u Hz  %uch  %.2f s", (unsigned)smpRate, smpCh,
             (float)smpFrames / smpRate);
    scanOff = 0.f;
    loopRestart = true;
    smpReady = true;
  } else {
    if (smp) { free(smp); smp = nullptr; }
    smpFrames = 0;
    hasPeaks = false;
    loadedPath[0] = 0;
    strcpy(infoName, "ERROR");
    snprintf(infoLine, sizeof(infoLine), "%s", err);
  }
  filesDirty = true;
  drawInfo();
}

// Enter folder / go up one level / load file
static void openEntry(int idx) {
  if (idx < 0 || idx >= entryCount) return;
  if (entries[idx].isDir) {
    if (strcmp(entries[idx].name, "..") == 0) {
      dirUp();
    } else {
      char p[96];
      entryPath(idx, p, sizeof(p));
      strncpy(curDir, p, 95);
      curDir[95] = 0;
    }
    listDir();
    filesDirty = true;
  } else {
    char p[96];
    entryPath(idx, p, sizeof(p));
    loadPath(p);
  }
}

// ---------------------------- Presets ---------------------------------------
static void presetPath(int s, char* out, size_t n) {
  snprintf(out, n, "%s/p%02d.txt", PRESET_DIR, s + 1);
}

// Checks which slots are in use and reads the sample name for display
static void refreshPresets() {
  for (int s = 0; s < NPRESET; s++) {
    presetExists[s] = false;
    presetName[s][0] = 0;
    if (!sdOK) continue;
    char pth[40];
    presetPath(s, pth, sizeof(pth));
    File f = FSYS.open(pth, "r");
    if (!f) continue;
    presetExists[s] = true;
    int guard = 0;
    while (f.available() && guard++ < 40) {
      String line = f.readStringUntil('\n');
      line.trim();
      if (line.startsWith("sample=")) {
        char tmp[96];
        strncpy(tmp, line.substring(7).c_str(), 95);
        tmp[95] = 0;
        truncName(tmp, presetName[s], 14);
        break;
      }
    }
    f.close();
  }
}

static void savePreset(int s) {
  if (!sdOK) { setToast("no SD card"); return; }
  FSYS.mkdir(PRESET_DIR);
  char pth[40];
  presetPath(s, pth, sizeof(pth));
  File f = FSYS.open(pth, "w");
  if (!f) { setToast("save failed"); return; }
  f.println("GRANPRESET1");
  f.printf("filt=%d\n", (int)filtType);
  f.printf("freeze=%d\n", freezeScan ? 1 : 0);
  f.printf("l0=%d,%d\n", (int)lfoShape[0], (int)lfoDest[0]);
  f.printf("l1=%d,%d\n", (int)lfoShape[1], (int)lfoDest[1]);
  f.printf("sample=%s\n", loadedPath);
  for (int i = 0; i < NP; i++) f.printf("p%d=%.5f\n", i, P[i].n);
  f.close();
  lastPreset = s;
  refreshPresets();
  char m[32];
  snprintf(m, sizeof(m), "saved preset %02d", s + 1);
  setToast(m);
}

static void loadPreset(int s) {
  char pth[40];
  presetPath(s, pth, sizeof(pth));
  File f = FSYS.open(pth, "r");
  if (!f) { setToast("preset not found"); return; }
  String samplePath = "";
  bool haveMix = false, haveModeKey = false, modeKey = false;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    int eq = line.indexOf('=');
    if (eq < 1) continue;
    String k = line.substring(0, eq);
    String v = line.substring(eq + 1);
    if (k == "mode") { haveModeKey = true; modeKey = (v.toInt() != 0); }   // legacy presets
    else if (k == "filt") filtType = constrain((int)v.toInt(), 0, 2);
    else if (k == "freeze") freezeScan = (v.toInt() != 0);
    else if (k == "l0" || k == "l1") {
      int a = 0, b = 0;
      if (sscanf(v.c_str(), "%d,%d", &a, &b) == 2) {
        int q = (k == "l0") ? 0 : 1;
        lfoShape[q] = constrain(a, 0, 4);
        lfoDest[q]  = constrain(b, 0, 5);
      }
    }
    else if (k == "sample") samplePath = v;
    else if (k.length() > 1 && k[0] == 'p' && isdigit((int)k[1])) {
      int i = k.substring(1).toInt();
      if (i >= 0 && i < NP) { setN(i, v.toFloat()); if (i == P_MIX) haveMix = true; }
    }
  }
  f.close();
  if (haveModeKey && !haveMix) setN(P_MIX, modeKey ? 1.f : 0.f);
  loopRestart = true;
  if (samplePath.length() && strcmp(samplePath.c_str(), loadedPath) != 0) {
    if (FSYS.exists(samplePath.c_str())) loadPath(samplePath.c_str());
    else setToast("sample missing");
  }
  lastPreset = s;
  for (int i = 0; i < NP; i++) sliderDirty[i] = true;
  btnDirty = true;
  lowerDirty = true;
  if (!toastShown) {
    char m[32];
    snprintf(m, sizeof(m), "loaded preset %02d", s + 1);
    setToast(m);
  }
}

// ---------------------------- Touch -----------------------------------------
// Codes: 0..NP-1 slider | 100 waveform | 200..205 top buttons | 210..213 LFO buttons
//        300+r file row | 400/401 page prev/next | 500+i slider label (reset) | 600+s preset slot
static int hitTest(int x, int y) {
  if (y >= BTN_Y && y < BTN_Y + BTN_H && x >= 310) {
    int k = (x - 310) / 160;
    if (k <= 5 && ((x - 310) % 160) < 150) return 200 + k;
    return -1;
  }
  if (x < 300) {
    if (y >= FILE_Y0 && y < FILE_Y0 + FILE_ROWS * 52) return 300 + (y - FILE_Y0) / 52;
    if (y >= 648) return x < 150 ? 400 : 401;
    return -1;
  }
  if (x < SX) return -1;
  if (y >= WAVE_Y && y < WAVE_Y + WAVE_H && x < SX + WAVE_W) return 100;
  int col = (x - SX) / SW;
  if (col > 10) return -1;
  if (y >= ROWY[0] && y < ROWY[0] + ROWH) {
    int i = paramAt(0, col);
    if (i < 0) return -1;
    return (y - ROWY[0] < TRK_Y - 6) ? 500 + i : i;
  }
  if (y >= ROWY[1] && y < ROWY[1] + ROWH) {
    int dy = y - ROWY[1];
    if (lowerPage == 3) {
      int c = (x - SX) / 120;
      if (c > 7) return -1;
      return 600 + (dy >= 102 ? 8 : 0) + c;
    }
    if (lowerPage == 2 && (col == 2 || col == 5))
      return 210 + (col == 5 ? 2 : 0) + (dy >= 100 ? 1 : 0);
    int i = paramAt(lowerPage, col);
    if (i < 0) return -1;
    return (dy < TRK_Y - 6) ? 500 + i : i;
  }
  return -1;
}

static void applyTouch(int code, int x, int y, bool first) {
  if (code < 0) return;
  if (code < NP) {
    int row = (P[code].page == 0) ? 0 : 1;
    float n = 1.f - (float)(y - (ROWY[row] + TRK_Y)) / (float)TRK_H;
    setN(code, n);
    sliderDirty[code] = true;
    return;
  }
  if (code == 100) {
    setN(P_POS, (float)(x - SX) / WAVE_W);
    sliderDirty[P_POS] = true;
    return;
  }
  if (!first) return;
  if (code >= 500 && code < 600) {
    int i = code - 500;
    if (i < NP) { setV(i, P[i].def); sliderDirty[i] = true; }
    return;
  }
  if (code >= 600 && code < 600 + NPRESET) {
    int s = code - 600;
    if (saveMode) {
      savePreset(s);
      saveMode = false;
      btnDirty = true;
    } else if (presetExists[s]) {
      loadPreset(s);
    }
    lowerDirty = true;
    return;
  }
  if (code == 200) {
    if (!playing) loopRestart = true;
    playing = !playing;
    btnDirty = true;
  } else if (code == 201) {
    setN(P_MIX, P[P_MIX].n < 0.5f ? 1.f : 0.f);   // quick select LOOP <-> GRAIN
    loopRestart = true;
    btnDirty = true;
    for (int i = 0; i < NP; i++)
      if (P[i].page == 0) sliderDirty[i] = true;
  } else if (code == 202) {
    freezeScan = !freezeScan;
    btnDirty = true;
  } else if (code == 203) {
    filtType = (filtType + 1) % 3;
    btnDirty = true;
  } else if (code == 204) {
    lowerPage = (lowerPage % 3) + 1;
    if (lowerPage == 3) refreshPresets();
    btnDirty = true;
    lowerDirty = true;
  } else if (code == 205) {
    saveMode = !saveMode;
    btnDirty = true;
    lowerDirty = true;
  } else if (code >= 210 && code <= 213) {
    int k = (code - 210) / 2;
    if (((code - 210) % 2) == 0) lfoShape[k] = (lfoShape[k] + 1) % 5;
    else                         lfoDest[k]  = (lfoDest[k] + 1) % 6;
    lowerDirty = true;
  } else if (code >= 300 && code < 300 + FILE_ROWS) {
    int idx = filePage * FILE_ROWS + (code - 300);
    if (idx < entryCount) openEntry(idx);
  } else if (code == 400) {
    if (filePage > 0) { filePage--; filesDirty = true; }
  } else if (code == 401) {
    if ((filePage + 1) * FILE_ROWS < entryCount) { filePage++; filesDirty = true; }
  }
}

static void handleTouch() {
  static int owner[5] = {-1, -1, -1, -1, -1};
  int n = M5.Touch.getCount();
  for (int i = 0; i < n; i++) {
    auto t = M5.Touch.getDetail(i);
    int id = t.id % 5;
    if (t.wasPressed()) {
      owner[id] = hitTest(t.x, t.y);
      applyTouch(owner[id], t.x, t.y, true);
    } else if (t.isPressed()) {
      applyTouch(owner[id], t.x, t.y, false);
    }
    if (t.wasReleased()) owner[id] = -1;
  }
}

// ---------------------------- Setup / Loop ----------------------------------
void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(3);          // if the image is upside down, use 1
  M5.Display.setBrightness(200);
  M5.Speaker.setVolume(200);

  for (int i = 0; i < NP; i++) setV(i, P[i].def);
  for (int i = 0; i < 1025; i++) {
    float s = sinf(3.14159265f * i / 1024.f);
    hannTab[i] = s * s;
  }
  fxInit();

  wave.setColorDepth(16);
  wave.setPsram(true);
  wave.createSprite(WAVE_W, WAVE_H);
  lfoCv.setColorDepth(16);
  lfoCv.setPsram(true);
  lfoCv.createSprite(WAVE_W - 6 * SW, ROWH - 6);

  sdOK = sdInit();
  if (sdOK) { listDir(); refreshPresets(); }
  drawStatic();

  xTaskCreatePinnedToCore(audioTask, "audio", 8192, nullptr, 6, nullptr, 0);

}

void loop() {
  M5.update();
  handleTouch();

  {
    static int lastCls = -1;
    float mv = P[P_MIX].v;
    int cls = (mv < 0.01f) ? 0 : (mv > 0.99f ? 2 : 1);
    if (cls != lastCls) {
      lastCls = cls;
      btnDirty = true;
      for (int i = 0; i < NP; i++)
        if (P[i].page == 0) sliderDirty[i] = true;
    }
  }

  if (btnDirty)   { drawButtons(); btnDirty = false; }
  if (filesDirty) { drawFiles();   filesDirty = false; }
  if (lowerDirty) { drawLower();   lowerDirty = false; }
  for (int i = 0; i < NP; i++) {
    if (sliderDirty[i]) {
      if (P[i].page == 0 || P[i].page == lowerPage) drawSlider(i);
      sliderDirty[i] = false;
    }
  }
  if (toastShown && millis() > toastUntil) { toastShown = false; drawInfo(); }

  static uint32_t last = 0;
  if (millis() - last >= 40) {
    last = millis();
    drawWave();
    lfoHistPush();
    if (lowerPage == 2) drawLfoMon();
  }
  delay(1);
}
