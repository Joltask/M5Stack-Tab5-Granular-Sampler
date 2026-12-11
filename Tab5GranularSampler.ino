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
//  - Battery indicator (level, charging state) sitting flush on top of the level meter,
//    in a panel to the right of the waveform display
//  - Retro UI in grayscale: 80s hardware-sampler look (bevelled panels, LED buttons,
//    LCD readouts, CRT-style display with scanlines, shaded label stripes)
//  - Battery charging: the IP2326 charger is enabled explicitly, so the battery charges
//    whenever USB-C power is connected (see CHARGE_ENABLE)
//  - Output routing: speaker is muted while headphones are plugged in
//    (or always off, see SPEAKER_POLICY)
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

// ---------------------------- Output routing -------------------------------
// Tab5: PI4IOE5V6408 IO expander (internal I2C, address 0x43):
//   P1 = SPK_EN (speaker amplifier enable, output), P7 = HP_DET (headphone detect, input)
// SPEAKER_POLICY: 0 = auto, speaker is muted while headphones are plugged in
//                 1 = headphone jack only, speaker amplifier is always off
#define SPEAKER_POLICY      0
// Polarity of HP_DET: 1 = pin reads high when a plug is inserted.
// If the speaker is silent WITHOUT headphones and plays WITH them, set this to 0.
#define HP_DET_ACTIVE_HIGH  1

// ---------------------------- Battery charging -----------------------------
// The Tab5 charges its battery through an IP2326 charger that is switched by the IO expander
// PI4IOE5V6408-2 (I2C 0x44): P7 = CHG_EN (high = charging allowed),
// P5 = nCHG_QC_EN (low = quick-charge handshake on). Note: the Tab5 only charges while it is
// running (not while switched off), and a connected USB-C source must supply the power.
#define CHARGE_ENABLE  1    // 1 = charge whenever USB-C power is connected, 0 = never charge
#define CHARGE_QC      0    // 1 = also enable the quick-charge handshake (needs a QC charger)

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
#define WAVE_W    890   // width of the waveform display
#define LOW_W     960   // full width of the lower area (faders / LFO / presets)
#define WAVE_H    200
#define WAVE_Y    70
// Meter panel to the right of the waveform: battery indicator flush on top of the level meter
#define PNL_X     (SX + WAVE_W + 9)
#define PNL_Y     (WAVE_Y - 3)
#define PNL_W     (1266 - PNL_X)
#define PNL_H     (WAVE_H + 6)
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
// Grayscale retro palette (every colour has R = G = B)
#define GREY(v) C565(v, v, v)
static const uint16_t COL_BG     = GREY(28);     // instrument case
static const uint16_t COL_PANEL  = GREY(62);     // panel face
static const uint16_t COL_PHI    = GREY(118);    // bevel highlight
static const uint16_t COL_PSH    = GREY(14);     // bevel shadow
static const uint16_t COL_WAVEB  = GREY(10);     // CRT background
static const uint16_t COL_CRT2   = GREY(6);      // CRT scanline row
static const uint16_t COL_GRID   = GREY(36);     // CRT grid
static const uint16_t COL_GRID2  = GREY(62);     // CRT centre line
static const uint16_t COL_GLOW   = GREY(64);     // CRT trace glow
static const uint16_t COL_WAVE   = GREY(168);    // waveform trace / selected row
static const uint16_t COL_TXT    = GREY(226);    // main text
static const uint16_t COL_DIM    = GREY(128);
static const uint16_t COL_ACC    = GREY(214);    // source section (lightest)
static const uint16_t COL_FX     = GREY(166);    // FX section
static const uint16_t COL_MOD    = GREY(118);    // MOD section
static const uint16_t COL_ON     = GREY(240);    // LED lit
static const uint16_t COL_HI     = GREY(255);    // white: cursors, grains, peaks
static const uint16_t COL_BTN    = GREY(84);     // button face (also "LED off" marker)
static const uint16_t COL_BTNLIT = GREY(50);     // button face while pressed / lit
static const uint16_t COL_CAP    = GREY(206);    // fader cap
static const uint16_t COL_CAPDIM = GREY(118);    // fader cap, inactive
static const uint16_t COL_LCD    = GREY(12);     // LCD readout background
static const uint16_t COL_LCDT   = GREY(220);    // LCD text
static const uint16_t COL_LCDDIM = GREY(72);     // LCD text, inactive
static const uint16_t COL_LEDOFF = GREY(24);
static const uint16_t COL_TAG    = GREY(120);    // <DIR> tag
static const uint16_t COL_FILE   = GREY(150);    // file names
static const uint16_t COL_INFO   = GREY(112);    // info line
static const uint16_t COL_SEG1   = GREY(170);    // level meter segments
static const uint16_t COL_SEG2   = GREY(212);
static const uint16_t COL_SEGOFF = GREY(34);

// Fixed-width fonts (typewriter / terminal look)
#define FONT_S (&fonts::FreeMonoBold9pt7b)    // 11 px per character
#define FONT_M (&fonts::FreeMonoBold12pt7b)   // 14 px per character
#define FONT_L (&fonts::FreeMonoBold18pt7b)   // 21 px per character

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
  {"L1 DPTH",  0.f,    1.f,     0.5f,    false, 2, 1},
  {"L2 RATE",  0.05f,  20.f,    0.3f,    true,  2, 3},
  {"L2 DPTH",  0.f,    1.f,     0.5f,    false, 2, 4},
  {"L/G",      0.f,    1.f,     1.f,     false, 0, 8},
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
static M5Canvas panelCv(&M5.Display);    // battery + level meter panel
static M5Canvas waveBg(&M5.Display);      // baked CRT layer (grid, scanlines, waveform)
static bool waveBgDirty = true;
#define LFO_H (ROWH - 6)
#define LFO_X (SX + 6 * SW)
#define LFO_W (LOW_W - 6 * SW)
static bool sliderDirty[NP];
static bool btnDirty = true, filesDirty = true, infoDirty = true, lowerDirty = true;
static char toast[32] = "";
static uint32_t toastUntil = 0;
static bool toastShown = false;

// Battery state (polled every 2 s via M5.Power)
static int   batMv = 0;
static bool  batCharging = false;
static bool  batValid = false;
static float batLevelF = -1.f;          // smoothed level in %

static void txt(const char* s, int x, int y, uint16_t fg, uint16_t bg, const lgfx::IFont* font,
                float size, uint8_t datum) {
  auto& d = M5.Display;
  d.setFont(font);
  d.setTextSize(size);
  d.setTextDatum(datum);
  d.setTextColor(fg, bg);
  d.drawString(s, x, y);
}

// ---- Retro look helpers (no default arguments: Arduino auto-prototypes would clash) ----
static void frame(int x, int y, int w, int h, bool raised, int t) {
  auto& d = M5.Display;
  uint16_t hi = raised ? COL_PHI : COL_PSH;
  uint16_t lo = raised ? COL_PSH : COL_PHI;
  for (int k = 0; k < t; k++) {
    d.drawFastHLine(x + k, y + k, w - 2 * k, hi);
    d.drawFastVLine(x + k, y + k, h - 2 * k, hi);
    d.drawFastHLine(x + k, y + h - 1 - k, w - 2 * k, lo);
    d.drawFastVLine(x + w - 1 - k, y + k, h - 2 * k, lo);
  }
}

static void bevel(int x, int y, int w, int h, bool raised, uint16_t face, int t) {
  M5.Display.fillRect(x, y, w, h, face);
  frame(x, y, w, h, raised, t);
}

// Hardware button with LED. bg == COL_BTN -> LED off / button released,
// any other colour -> button pressed in, LED lit in that colour.
static void drawBtn(int x, int y, int w, int h, const char* s, uint16_t bg) {
  auto& d = M5.Display;
  const bool lit = (bg != COL_BTN);
  const uint16_t face = lit ? COL_BTNLIT : COL_BTN;
  bevel(x, y, w, h, !lit, face, 2);
  d.fillRect(x + 10, y + 8, 16, 6, lit ? bg : COL_LEDOFF);
  txt(s, x + w / 2, y + h / 2 + 5, COL_TXT, face, FONT_M, 1.0f, middle_center);
}

static bool sliderActive(int i) {
  const float m = P[P_MIX].v;
  const bool g = m > 0.01f, l = m < 0.99f;
  if (i == P_LOOPLEN) return l;
  if (i == P_SIZE || i == P_DENS || i == P_SPRAY || i == P_SPREAD || i == P_SCAN || i == P_REV) return g;
  return true;
}

// Max. 6 characters (11 px each) so the text fits the 75 px wide LCD readout
static void valueText(int i, char* b) {
  float v = P[i].v;
  switch (i) {
    case P_SIZE: case P_SPRAY: case P_DTIME: snprintf(b, 24, "%.0fms", v); break;
    case P_DENS:  snprintf(b, 24, v >= 10.f ? "%.0fHz" : "%.1fHz", v); break;
    case P_L1RATE: case P_L2RATE: snprintf(b, 24, v >= 10.f ? "%.1fHz" : "%.2fHz", v); break;
    case P_MIX:
      if (v < 0.01f) snprintf(b, 24, "LOOP");
      else if (v > 0.99f) snprintf(b, 24, "GRAIN");
      else snprintf(b, 24, "%.0f/%.0f", (1.f - v) * 100.f, v * 100.f);   // loop/grain %
      break;
    case P_PITCH: snprintf(b, 24, "%+.1f", v); break;                // semitones
    case P_SCAN:  snprintf(b, 24, "%+.2fx", v); break;
    case P_CUT:
      if (v >= 1000.f) snprintf(b, 24, "%.1fk", v / 1000.f);
      else snprintf(b, 24, "%.0fHz", v);
      break;
    default: snprintf(b, 24, "%.0f%%", v * 100.f); break;
  }
}

// Fader strip: coloured label, scale ticks, groove, cream cap, LCD readout
static void drawSlider(int i) {
  auto& d = M5.Display;
  const int col = P[i].col, row = (P[i].page == 0) ? 0 : 1;
  const int x = SX + col * SW, y = ROWY[row];
  const bool act = sliderActive(i);
  const uint16_t pc = (P[i].page == 0) ? COL_ACC : (P[i].page == 1 ? COL_FX : COL_MOD);
  const uint16_t acc = act ? pc : COL_DIM;
  const int cw = SW - 4, ch = ROWH - 6;
  bevel(x + 2, y, cw, ch, true, COL_PANEL, 2);

  d.fillRect(x + 6, y + 5, cw - 8, 20, acc);
  txt(P[i].name, x + SW / 2, y + 15, COL_BG, acc, FONT_S, 1.0f, middle_center);

  const int cx = x + SW / 2, ty = y + TRK_Y;
  for (int k = 0; k <= 10; k++) {                       // scale ticks
    int yy = ty + k * (TRK_H - 1) / 10;
    int len = (k % 5 == 0) ? 9 : 5;
    d.drawFastHLine(cx - 30, yy, len, COL_DIM);
    d.drawFastHLine(cx + 30 - len, yy, len, COL_DIM);
  }
  d.fillRect(cx - 4, ty - 2, 8, TRK_H + 4, COL_PSH);    // groove
  d.drawFastVLine(cx, ty, TRK_H, COL_BG);

  const int ky = ty + (int)((1.f - P[i].n) * (TRK_H - 1));
  bevel(cx - 18, ky - 10, 36, 20, true, act ? COL_CAP : COL_CAPDIM, 2);   // fader cap
  d.fillRect(cx - 14, ky - 1, 28, 3, acc);

  char buf[24];
  valueText(i, buf);
  const int ly = y + TRK_Y + TRK_H + 8;                 // LCD readout
  d.fillRect(x + 6, ly, cw - 8, 22, COL_LCD);
  frame(x + 6, ly, cw - 8, 22, false, 1);
  txt(buf, x + SW / 2, ly + 11, act ? COL_LCDT : COL_LCDDIM, COL_LCD, FONT_S, 1.0f, middle_center);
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
  drawBtn(1110, BTN_Y, 150, BTN_H, saveMode ? "SAVE" : "LOAD", saveMode ? COL_HI : COL_BTN);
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

// File browser drawn like a green-phosphor terminal screen
static void drawFiles() {
  auto& d = M5.Display;
  d.fillRect(0, 64, 304, 656, COL_BG);
  bevel(2, 66, 300, 578, false, COL_WAVEB, 2);
  for (int yy = 69; yy < 641; yy += 2) d.drawFastHLine(4, yy, 296, COL_CRT2);   // scanlines

  char hp[40];                                          // path line + page indicator
  int L = strlen(curDir);
  if (L > 18) snprintf(hp, sizeof(hp), "..%s", curDir + L - 16);
  else strcpy(hp, curDir);
  txt(hp, 10, 78, COL_FX, COL_WAVEB, FONT_S, 1.0f, middle_left);
  int pages = (entryCount + FILE_ROWS - 1) / FILE_ROWS;
  if (pages > 1) {
    char pg[16];
    snprintf(pg, sizeof(pg), "%d/%d", filePage + 1, pages);
    txt(pg, 296, 78, COL_DIM, COL_WAVEB, FONT_S, 1.0f, middle_right);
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
    uint16_t bg = sel ? COL_WAVE : COL_WAVEB;
    if (sel) d.fillRect(6, y, 292, 46, COL_WAVE);       // inverted row = loaded file
    else d.drawFastHLine(10, y + 47, 284, COL_GRID);
    char nm[40];
    if (e.isDir) {
      truncName(e.name, nm, 18);
      txt(nm, 12, y + 23, COL_TXT, bg, FONT_S, 1.0f, middle_left);
      txt(strcmp(e.name, "..") == 0 ? "<UP>" : "<DIR>", 292, y + 23, COL_TAG, bg, FONT_S, 1.0f, middle_right);
    } else {
      truncName(e.name, nm, 24);
      txt(nm, 12, y + 23, sel ? COL_WAVEB : COL_FILE, bg, FONT_S, 1.0f, middle_left);
    }
  }
  if (entryCount == 0) {
    txt(sdOK ? "NO .WAV FILES" : "NO SD CARD", 150, 300, COL_WAVE, COL_WAVEB, FONT_S, 1.0f, middle_center);
  }
  drawBtn(5, 648, 140, 62, "PREV", COL_BTN);
  drawBtn(157, 648, 140, 62, "NEXT", COL_BTN);
}

// Sample name / info / toast messages on an LCD panel
static void drawInfo() {
  auto& d = M5.Display;
  d.fillRect(0, 0, 306, 63, COL_BG);
  bevel(2, 3, 300, 58, false, COL_LCD, 2);
  txt(infoName, 10, 20, COL_LCDT, COL_LCD, FONT_S, 1.0f, middle_left);
  txt(toastShown ? toast : infoLine, 10, 44, toastShown ? COL_ON : COL_INFO, COL_LCD,
      FONT_S, 1.0f, middle_left);
}

static void setToast(const char* m) {
  strncpy(toast, m, 31);
  toast[31] = 0;
  toastUntil = millis() + 1800;
  toastShown = true;
  drawInfo();
}

// ----- LFO display (MOD page), drawn like a scope -----
#define LFO_HIST 192
static float lfoHist[2][LFO_HIST];
static int   lfoHi = 0;

static void lfoHistPush() {
  for (int k = 0; k < 2; k++) lfoHist[k][lfoHi] = lfoModV[k];
  lfoHi = (lfoHi + 1) % LFO_HIST;
}

static void drawLfoMon() {
  lfoCv.fillSprite(COL_WAVEB);
  for (int yy = 1; yy < LFO_H; yy += 2) lfoCv.drawFastHLine(0, yy, LFO_W, COL_CRT2);   // scanlines
  for (int xx = 0; xx < LFO_W; xx += 73) lfoCv.drawFastVLine(xx, 0, LFO_H, COL_GRID);
  lfoCv.drawFastHLine(0, 99, LFO_W, COL_PSH);
  lfoCv.drawFastHLine(0, 100, LFO_W, COL_PSH);
  for (int k = 0; k < 2; k++) {
    int mid = k * 100 + 50;
    lfoCv.drawFastHLine(0, mid, LFO_W, COL_GRID2);
    for (int j = 1; j < LFO_HIST; j++) {
      float v0 = lfoHist[k][(lfoHi + j - 1) % LFO_HIST];
      float v1 = lfoHist[k][(lfoHi + j) % LFO_HIST];
      int xa = ((j - 1) * LFO_W) / LFO_HIST, xb = (j * LFO_W) / LFO_HIST;
      int ya = mid - (int)(v0 * 42.f), yb = mid - (int)(v1 * 42.f);
      lfoCv.drawLine(xa, ya, xb, yb, COL_WAVE);
      lfoCv.drawLine(xa, ya + 1, xb, yb + 1, COL_WAVE);                // thicker phosphor trace
    }
    char lb[24];
    snprintf(lb, sizeof(lb), "L%d>%s", k + 1, LFO_DESTS[lfoDest[k]]);
    lfoCv.setFont(FONT_S);
    lfoCv.setTextSize(1.0f);
    lfoCv.setTextDatum(top_left);
    lfoCv.setTextColor(COL_FX);
    lfoCv.drawString(lb, 8, k * 100 + 6);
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
      bevel(x, y, w, 97, true, COL_PANEL, 2);
      d.fillRect(x + 4, y + 5, w - 8, 20, COL_MOD);
      txt(b == 0 ? "SHAPE" : "DEST", x + w / 2, y + 15, COL_BG, COL_MOD, FONT_S, 1.0f, middle_center);
      const char* val = (b == 0) ? LFO_SHAPES[lfoShape[k]] : LFO_DESTS[lfoDest[k]];
      uint16_t vc = (b == 1 && lfoDest[k] == 0) ? COL_LCDDIM : COL_LCDT;
      d.fillRect(x + 4, y + 36, w - 8, 44, COL_LCD);                   // LCD readout
      frame(x + 4, y + 36, w - 8, 44, false, 1);
      txt(val, x + w / 2, y + 58, vc, COL_LCD, FONT_S, 1.0f, middle_center);
    }
  }
}

// ----- Preset grid (PRESET page): 16 hardware keys with LEDs -----
static void drawPresetGrid() {
  auto& d = M5.Display;
  for (int s = 0; s < NPRESET; s++) {
    int c = s % 8, r = s / 8;
    int x = SX + c * 120 + 2, y = ROWY[1] + r * 102, w = 116, h = 96;
    bool ex = presetExists[s], cur = (s == lastPreset);
    uint16_t face = cur ? COL_BTNLIT : COL_BTN;
    bevel(x, y, w, h, !cur, face, 2);
    d.fillRect(x + 10, y + 8, 16, 6, cur ? COL_ON : (ex ? COL_FX : COL_LEDOFF));   // LED
    if (saveMode) {                                                 // red frame = save mode
      d.drawRect(x + 3, y + 3, w - 6, h - 6, COL_HI);
      d.drawRect(x + 4, y + 4, w - 8, h - 8, COL_HI);
    }
    char num[8];
    snprintf(num, sizeof(num), "%02d", s + 1);
    txt(num, x + w / 2, y + 44, ex ? COL_TXT : COL_DIM, face, FONT_L, 1.0f, middle_center);
    char tmp[16];
    const char* nm = ex ? (presetName[s][0] ? presetName[s] : "saved") : "empty";
    truncName(nm, tmp, 10);
    txt(tmp, x + w / 2, y + 78, COL_DIM, face, FONT_S, 1.0f, middle_center);
  }
}

// Lower row, depending on the selected page (FX / MOD / PRESETS)
static void drawLower() {
  M5.Display.fillRect(SX, ROWY[1] - 4, LOW_W, ROWH + 8, COL_BG);
  if (lowerPage == 3) { drawPresetGrid(); return; }
  for (int i = 0; i < NP; i++)
    if (P[i].page == lowerPage) drawSlider(i);
  if (lowerPage == 2) { drawLfoButtons(); drawLfoMon(); }
}

static void drawStatic() {
  auto& d = M5.Display;
  d.fillScreen(COL_BG);
  const uint16_t stripe[4] = {GREY(236), GREY(190), GREY(144), GREY(98)};   // shaded label stripes
  const int sw4 = (PNL_X + PNL_W - SX) / 4;
  for (int k = 0; k < 4; k++) d.fillRect(SX + k * sw4, 61, sw4, 4, stripe[k]);
  frame(SX - 3, WAVE_Y - 3, WAVE_W + 6, WAVE_H + 6, false, 3);       // bezel around the CRT
  drawButtons();
  drawFiles();
  drawInfo();
  for (int i = 0; i < NP; i++)
    if (P[i].page == 0) drawSlider(i);
  drawLower();
}

// Reads the battery via M5Unified's power manager (INA226 on the Tab5)
static void updateBattery() {
  int mv  = M5.Power.getBatteryVoltage();
  int lvl = M5.Power.getBatteryLevel();
  batMv = mv;
  // isCharging() returns bool (M5Unified >= 0.3.0) or an enum (older); 1 = charging in both
  batCharging = (static_cast<int>(M5.Power.isCharging()) == 1);
  batValid = (mv > 2500 && lvl >= 0);
  if (batValid) {                                       // message when charging starts / stops
    static int chgSeen = -1, chgCnt = 0;
    int now = batCharging ? 1 : 0;
    if (chgSeen < 0) chgSeen = now;
    else if (now != chgSeen) {
      if (++chgCnt >= 2) {                              // must persist for two polls (~4 s)
        chgSeen = now;
        chgCnt = 0;
        setToast(now ? "USB: CHARGING" : "CHARGING STOPPED");
      }
    } else chgCnt = 0;
  }
  if (!batValid) { batLevelF = -1.f; return; }
  if (batLevelF < 0.f) batLevelF = (float)lvl;
  else batLevelF += ((float)lvl - batLevelF) * 0.3f;
}

// Same bevel look as frame(), but drawn into a canvas
static void cframe(M5Canvas& g, int x, int y, int w, int h, bool raised, int t) {
  uint16_t hi = raised ? COL_PHI : COL_PSH;
  uint16_t lo = raised ? COL_PSH : COL_PHI;
  for (int k = 0; k < t; k++) {
    g.drawFastHLine(x + k, y + k, w - 2 * k, hi);
    g.drawFastVLine(x + k, y + k, h - 2 * k, hi);
    g.drawFastHLine(x + k, y + h - 1 - k, w - 2 * k, lo);
    g.drawFastVLine(x + w - 1 - k, y + k, h - 2 * k, lo);
  }
}

// Panel to the right of the waveform: ONE LCD box with the battery indicator
// flush on top of the stereo level meter (separated only by a thin line).
static void drawMeterPanel() {
  panelCv.fillSprite(COL_PANEL);
  cframe(panelCv, 0, 0, PNL_W, PNL_H, true, 2);
  const int bx = 4, by = 4, bw = PNL_W - 8, bh = PNL_H - 8;
  panelCv.fillRect(bx, by, bw, bh, COL_LCD);
  cframe(panelCv, bx, by, bw, bh, false, 1);
  const int divY = by + 40;
  panelCv.drawFastHLine(bx + 1, divY, bw - 2, COL_GRID2);

  // ---- battery (top section) ----
  const int icx = bx + (bw - 41) / 2, icy = by + 8;     // icon 38x14 + 3 px terminal
  panelCv.setFont(FONT_S);
  panelCv.setTextSize(1.0f);
  panelCv.setTextDatum(middle_center);
  if (!batValid) {
    panelCv.drawRect(icx, icy, 38, 14, COL_DIM);
    panelCv.fillRect(icx + 38, icy + 4, 3, 6, COL_DIM);
    panelCv.setTextColor(COL_LCDDIM);
    panelCv.drawString("--", bx + bw / 2, by + 29);
  } else {
    int lvl = (int)(batLevelF + 0.5f);
    if (lvl < 0) lvl = 0;
    if (lvl > 100) lvl = 100;
    uint16_t col = batCharging ? GREY(100) : (lvl > 50 ? COL_ACC : (lvl > 20 ? COL_FX : COL_MOD));   // darker fill while charging so the bolt stands out
    bool blink = (!batCharging && lvl <= 10 && ((millis() / 500) & 1));
    panelCv.drawRect(icx, icy, 38, 14, blink ? COL_PSH : COL_TXT);        // outline
    panelCv.fillRect(icx + 38, icy + 4, 3, 6, COL_TXT);                   // terminal nub
    int fw = (38 - 4) * lvl / 100;
    if (fw > 0) panelCv.fillRect(icx + 2, icy + 2, fw, 10, col);          // fill level
    if (batCharging) {                                                    // bright lightning bolt
      // dark outline first (4 offsets), then the bolt in pure white, drawn twice 1 px apart for a bolder shape
      static const int8_t off[4][2] = {{-1, 0}, {2, 0}, {0, -1}, {0, 1}};
      for (int k = 0; k < 4; k++) {
        int ox = icx + off[k][0], oy = icy + off[k][1];
        panelCv.fillTriangle(ox + 21, oy + 2, ox + 14, oy + 8, ox + 20, oy + 8, COL_PSH);
        panelCv.fillTriangle(ox + 18, oy + 7, ox + 24, oy + 7, ox + 17, oy + 12, COL_PSH);
      }
      for (int dx = 0; dx <= 1; dx++) {
        panelCv.fillTriangle(icx + dx + 21, icy + 2, icx + dx + 14, icy + 8, icx + dx + 20, icy + 8, COL_HI);
        panelCv.fillTriangle(icx + dx + 18, icy + 7, icx + dx + 24, icy + 7, icx + dx + 17, icy + 12, COL_HI);
      }
    }
    char t[8];
    snprintf(t, sizeof(t), "%d%%", lvl);
    panelCv.setTextColor(COL_LCDT);
    panelCv.drawString(t, bx + bw / 2, by + 29);
  }

  // ---- stereo level meter (bottom section) ----
  const int nseg = 13;
  const int x0 = bx + (bw - 34) / 2;                    // two bars, 14 px wide, 6 px gap
  float ml = meterL > 1.f ? 1.f : meterL, mr = meterR > 1.f ? 1.f : meterR;
  for (int chn = 0; chn < 2; chn++) {
    int lit = (int)((chn ? mr : ml) * nseg + 0.5f);
    int mx = x0 + chn * 20;
    for (int k = 0; k < nseg; k++) {
      int sy = 171 - 10 * k;                            // k = 0 is the lowest segment
      uint16_t c = (k < 9) ? COL_SEG1 : (k < 12 ? COL_SEG2 : COL_HI);
      panelCv.fillRect(mx, sy, 14, 8, k < lit ? c : COL_SEGOFF);
    }
    panelCv.setTextColor(COL_DIM);
    panelCv.drawString(chn ? "R" : "L", mx + 7, 191);
  }
  panelCv.pushSprite(PNL_X, PNL_Y);
}

// Bakes the static CRT layer: scanlines, grid and the phosphor waveform.
// Only redone when a sample is loaded, so the per-frame cost is a single copy.
static void renderWaveBg() {
  for (int y = 0; y < WAVE_H; y++)
    waveBg.drawFastHLine(0, y, WAVE_W, (y & 1) ? COL_CRT2 : COL_WAVEB);
  for (int x = 0; x < WAVE_W; x += 80) waveBg.drawFastVLine(x, 0, WAVE_H, COL_GRID);
  for (int y = 25; y < WAVE_H; y += 25) waveBg.drawFastHLine(0, y, WAVE_W, COL_GRID);
  const int c0 = WAVE_H / 2;
  waveBg.drawFastHLine(0, c0, WAVE_W, COL_GRID2);

  if (smpReady && hasPeaks) {
    for (int c = 0; c < WAVE_W; c++) {                  // glow
      int y1 = c0 - (int)(pkMax[c] * 94.f);
      int y2 = c0 - (int)(pkMin[c] * 94.f);
      if (y2 <= y1) y2 = y1 + 1;
      waveBg.drawFastVLine(c, y1 - 2, (y2 - y1) + 4, COL_GLOW);
    }
    for (int c = 0; c < WAVE_W; c++) {                  // bright trace
      int y1 = c0 - (int)(pkMax[c] * 94.f);
      int y2 = c0 - (int)(pkMin[c] * 94.f);
      if (y2 <= y1) y2 = y1 + 1;
      waveBg.drawFastVLine(c, y1, y2 - y1, COL_WAVE);
    }
  } else {
    waveBg.setFont(FONT_M);
    waveBg.setTextSize(1.0f);
    waveBg.setTextDatum(middle_center);
    waveBg.setTextColor(COL_WAVE);
    waveBg.drawString("INSERT SAMPLE FROM SD CARD", WAVE_W / 2, c0);
  }
}

static void drawWave() {
  if (waveBgDirty) { renderWaveBg(); waveBgDirty = false; }
  waveBg.pushSprite(&wave, 0, 0);                       // CRT layer (grid + waveform)

  if (smpReady && hasPeaks) {
    float pos = dispStart;
    const float mixV = P[P_MIX].v;
    if (mixV > 0.01f) {
      float sprayN = P[P_SPRAY].v * 0.001f * smpRate / (float)smpFrames;
      float eff = dispPos;
      int xa = (int)((eff - sprayN) * WAVE_W), xb = (int)((eff + sprayN) * WAVE_W);
      if (xa < 0) xa = 0;
      if (xb > WAVE_W) xb = WAVE_W;
      if (xb > xa) wave.fillRect(xa, WAVE_H - 8, xb - xa, 8, COL_ON);
      int xp = (int)(eff * WAVE_W);
      wave.drawFastVLine(xp, 0, WAVE_H, COL_HI);
      wave.drawFastVLine(xp + 1, 0, WAVE_H, COL_HI);
      const float F = (float)smpFrames;
      for (int k = 0; k < MAX_GRAINS; k++) {
        if (!G[k].on) continue;
        int gx = (int)(G[k].pos / F * WAVE_W);
        int gy = 20 + ((k * 37) % 150);
        wave.fillRect(gx - 2, gy - 2, 5, 5, COL_HI);    // square "pixel" grains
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
      wave.drawFastVLine(xp, 0, WAVE_H, COL_HI);
    }
  }
  wave.pushSprite(SX, WAVE_Y);
  drawMeterPanel();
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
    truncName(path, infoName, 25);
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
  waveBgDirty = true;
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

// ---------------------------- Output routing -------------------------------
#define IOEXP_ADDR        0x43
#define IOEXP_FREQ        400000
#define IOEXP_REG_OUT     0x05          // output state register
#define IOEXP_REG_IN      0x0F          // input state register
#define IOEXP_BIT_SPK_EN  (1 << 1)
#define IOEXP_BIT_HP_DET  (1 << 7)

static bool hpStable = false;           // debounced "headphones plugged in"
static bool hpRaw    = false;
static int  hpCnt    = 0;
static bool hpKnown  = false;

static bool readHeadphoneRaw() {
  uint8_t in = M5.In_I2C.readRegister8(IOEXP_ADDR, IOEXP_REG_IN, IOEXP_FREQ);
  bool high = (in & IOEXP_BIT_HP_DET) != 0;
  return HP_DET_ACTIVE_HIGH ? high : !high;
}

static void setSpeakerAmp(bool on) {
  if (on) M5.In_I2C.bitOn(IOEXP_ADDR, IOEXP_REG_OUT, IOEXP_BIT_SPK_EN, IOEXP_FREQ);
  else    M5.In_I2C.bitOff(IOEXP_ADDR, IOEXP_REG_OUT, IOEXP_BIT_SPK_EN, IOEXP_FREQ);
}

// Called every ~50 ms from loop(): debounces the jack detect and drives the speaker amp.
// The amp state is written on every call, because M5Unified may switch the amp on again
// by itself (e.g. when its speaker task restarts).
static void updateOutputRouting() {
  bool r = readHeadphoneRaw();
  if (r == hpRaw) { if (hpCnt < 3) hpCnt++; }
  else { hpRaw = r; hpCnt = 0; }
  if (hpCnt >= 2 && (!hpKnown || hpStable != hpRaw)) {
    bool first = !hpKnown;
    hpStable = hpRaw;
    hpKnown = true;
    if (!first) setToast(hpStable ? "HEADPHONES PLUGGED" : "HEADPHONES REMOVED");
  }
#if SPEAKER_POLICY == 1
  setSpeakerAmp(false);                 // headphone jack only
#else
  setSpeakerAmp(!hpStable);             // speaker only while no headphones are plugged in
#endif
}

// ---------------------------- Battery charging -----------------------------
#define IOEXP2_ADDR      0x44
#define IOEXP_REG_DIR    0x03           // direction register (1 = output)
#define IOEXP_REG_HIZ    0x07           // output high-Z register (1 = high impedance)
#define IOEXP2_BIT_CHG_EN   (1 << 7)
#define IOEXP2_BIT_QC_EN_N  (1 << 5)

// Drives one pin of the second IO expander as a push-pull output
static void ioexp2Write(uint8_t bit, bool high) {
  M5.In_I2C.bitOn (IOEXP2_ADDR, IOEXP_REG_DIR, bit, IOEXP_FREQ);   // output
  M5.In_I2C.bitOff(IOEXP2_ADDR, IOEXP_REG_HIZ, bit, IOEXP_FREQ);   // driven, not high-Z
  if (high) M5.In_I2C.bitOn (IOEXP2_ADDR, IOEXP_REG_OUT, bit, IOEXP_FREQ);
  else      M5.In_I2C.bitOff(IOEXP2_ADDR, IOEXP_REG_OUT, bit, IOEXP_FREQ);
}

// Enables (or disables) the IP2326 charger. Called at start-up and then every few seconds,
// so charging stays enabled even if something else changes the pin.
static void updateCharging() {
  M5.Power.setBatteryCharge(CHARGE_ENABLE != 0);        // M5Unified's own switch (if it supports the Tab5)
  ioexp2Write(IOEXP2_BIT_CHG_EN, CHARGE_ENABLE != 0);   // explicit CHG_EN
#if CHARGE_QC
  ioexp2Write(IOEXP2_BIT_QC_EN_N, false);               // nCHG_QC_EN is active low
#endif
}

// ---------------------------- Setup / Loop ----------------------------------
void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(3);          // if the image is upside down, use 1
  M5.Display.setBrightness(200);
  M5.Speaker.setVolume(200);
  updateCharging();
  updateBattery();

  for (int i = 0; i < NP; i++) setV(i, P[i].def);
  for (int i = 0; i < 1025; i++) {
    float s = sinf(3.14159265f * i / 1024.f);
    hannTab[i] = s * s;
  }
  fxInit();

  wave.setColorDepth(16);
  wave.setPsram(true);
  wave.createSprite(WAVE_W, WAVE_H);
  waveBg.setColorDepth(16);
  waveBg.setPsram(true);
  waveBg.createSprite(WAVE_W, WAVE_H);
  panelCv.setColorDepth(16);
  panelCv.createSprite(PNL_W, PNL_H);
  lfoCv.setColorDepth(16);
  lfoCv.setPsram(true);
  lfoCv.createSprite(LOW_W - 6 * SW, ROWH - 6);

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

  static uint32_t lastBat = 0;
  if (millis() - lastBat >= 2000) {
    lastBat = millis();
    updateCharging();
    updateBattery();
  }

  static uint32_t lastIo = 0;
  if (millis() - lastIo >= 50) {
    lastIo = millis();
    updateOutputRouting();
  }

  static uint32_t last = 0;
  if (millis() - last >= 40) {
    last = millis();
    drawWave();
    lfoHistPush();
    if (lowerPage == 2) drawLfoMon();
  }
  delay(1);
}
