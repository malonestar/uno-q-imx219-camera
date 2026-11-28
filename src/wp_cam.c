/* wp_cam -- the wall pad's own camera processing for the Pi Camera Module 2 (IMX219) on the UNO Q.
 *
 * The UNO Q has no image processor for this sensor, and libcamera's software one (0.4) has no colour
 * matrix, no lens correction and an unstable auto exposure: flat, tinted, hunting pictures. This program
 * takes the raw sensor data instead and does the processing itself, the way a Raspberry Pi's tuned
 * pipeline does:
 *
 *   raw 10-bit Bayer, 1640x1232 (the sensor's full-view binned mode)
 *   -> black level -> 2x2 demosaic to 820x616 -> lens shading -> white balance (constrained to the
 *   sensor's colour-temperature curve) -> colour correction matrix -> tone curve -> crop/scale/rotate
 *
 * with its own auto exposure: exposure times are whole multiples of the mains flicker period, analogue
 * gain fills the gaps, changes are damped and have a dead band so the picture does not hunt.
 *
 *   wp_cam [--size WxH] [--fps N] [--rotate 0|180] [--mirror] [--format bgrx|rgb] [--mains 50|60]
 *          [--green F] [--frames N] [--verbose]
 *
 * Frames are written to stdout, one after another, WxH pixels, 4 bytes (B,G,R,x) or 3 bytes (R,G,B) each.
 * Needs v4l-utils (media-ctl) and access to /dev/video0, /dev/media0 and the sensor's sub-device.
 *
 * Colour data: the colour matrices and the colour-temperature curve are the IMX219 values from the
 * Raspberry Pi camera tuning. The lens-shading model is a fitted approximation, not a calibration. */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define RAW_W 1640
#define RAW_H 1232
#define IW (RAW_W / 2)              /* image after the 2x2 demosaic */
#define IH (RAW_H / 2)
#define BLACK 64                    /* IMX219 black level at 10 bits */
#define WHITE (1023 - BLACK)
#define NBUF 4
#define LINE_US 18.903              /* one sensor line: 3448 pixels at 182.4 MHz */
#define BASE_FRAME_LINES 1763       /* 30 frames a second */
#define MAX_AGAIN 10.66
#define MAX_DGAIN 4.0

static volatile sig_atomic_t g_stop;
static bool g_verbose;
static void on_sig(int s) { (void)s; g_stop = 1; }
static double now_s(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec / 1e9; }
static double clampd(double v, double lo, double hi) { return v < lo ? lo : v > hi ? hi : v; }

/* ---- sensor colour data (Raspberry Pi tuning for the IMX219) ------------------------------------- */
/* colour temperature, then red/green and blue/green of a grey surface as the sensor sees it */
static const double CT_CURVE[][3] = { { 2000, 0.817, 0.284 }, { 2500, 0.727, 0.333 }, { 2900, 0.655, 0.372 }, { 3600, 0.584, 0.431 },
                                      { 4600, 0.515, 0.501 }, { 5750, 0.460, 0.569 }, { 7900, 0.405, 0.651 } };
#define CT_N (int)(sizeof CT_CURVE / sizeof CT_CURVE[0])
/* (the 2000 K point continues the curve's last segment, for warm household bulbs)
 * This module's green is weaker than the Raspberry Pi module the curve was measured on: with the curve
 * as it stands, every white and grey thing came out pink. Measured on a white tissue and on grey walls,
 * in two captures: white sits at 1.245 x the curve's red/green and blue/green. --green overrides it. */
static double g_green = 1.245;

/* The shortfall is not the same in every light: 1.245 was measured at about 2350 K (warm bulbs) and about
 * 1.14 at about 3800 K (daylight mixed with room light). Between those it is interpolated; above 3800 K
 * it is extrapolated, unmeasured, and held at no less than 0.8 of the warm value. */
static double green_at(double ct)
{
    double k = g_green * (1.0 - 0.0582 * (ct - 2350.0) / 1000.0);
    return k < g_green * 0.8 ? g_green * 0.8 : k > g_green ? g_green : k;
}
static const double CCM_2860[9] = { 2.12089, -0.52461, -0.59629, -0.85342, 2.80445, -0.95103, -0.26897, -1.14788, 2.41685 };
static const double CCM_4650[9] = { 2.182, -0.709, -0.473, -0.702, 2.764, -1.062, -0.252, -0.720, 1.971 };

/* The point on the curve nearest to a measured (r/g, b/g): white balance that cannot drift green or magenta. */
static void ct_project(double rg, double bg, double *rg_o, double *bg_o, double *ct_o)
{
    double best = 1e9;
    for (int i = 0; i < CT_N - 1; i++) {
        for (int k = 0; k <= 20; k++) {
            double f = k / 20.0;
            double k = green_at(CT_CURVE[i][0] + (CT_CURVE[i + 1][0] - CT_CURVE[i][0]) * f);
            double r = (CT_CURVE[i][1] + (CT_CURVE[i + 1][1] - CT_CURVE[i][1]) * f) * k;
            double b = (CT_CURVE[i][2] + (CT_CURVE[i + 1][2] - CT_CURVE[i][2]) * f) * k;
            double d = (r - rg) * (r - rg) + (b - bg) * (b - bg);
            if (d < best) {
                best = d;
                *rg_o = r;
                *bg_o = b;
                *ct_o = CT_CURVE[i][0] + (CT_CURVE[i + 1][0] - CT_CURVE[i][0]) * f;
            }
        }
    }
}

/* ---- V4L2 ---------------------------------------------------------------------------------------- */
static int xioctl(int fd, unsigned long req, void *arg)
{
    int r;
    do r = ioctl(fd, req, arg);
    while (r < 0 && errno == EINTR);
    return r;
}

static int g_sensor = -1;
static char g_sensor_name[64] = "imx219 0-0010";      /* media entity name; its bus number varies between boots */
static void sensor_set(uint32_t id, int32_t value)
{
    struct v4l2_control c = { .id = id, .value = value };
    if (g_sensor >= 0 && xioctl(g_sensor, VIDIOC_S_CTRL, &c) < 0 && g_verbose) fprintf(stderr, "wp_cam: control %#x=%d: %s\n", id, value, strerror(errno));
}

static int open_sensor(void)
{
    DIR *d = opendir("/sys/class/video4linux");
    if (!d) return -1;
    struct dirent *e;
    int fd = -1;
    while (fd < 0 && (e = readdir(d)) != NULL) {
        if (strncmp(e->d_name, "v4l-subdev", 10)) continue;
        char p[300], name[64] = "";
        snprintf(p, sizeof p, "/sys/class/video4linux/%s/name", e->d_name);
        FILE *f = fopen(p, "r");
        if (!f) continue;
        if (fgets(name, sizeof name, f) && strstr(name, "imx219")) {
            name[strcspn(name, "\n")] = 0;
            snprintf(g_sensor_name, sizeof g_sensor_name, "%s", name);
            snprintf(p, sizeof p, "/dev/%s", e->d_name);
            fd = open(p, O_RDWR);
        }
        fclose(f);
    }
    closedir(d);
    return fd;
}

struct buf { void *p; size_t len; };

/* ---- the picture pipeline ------------------------------------------------------------------------ */
static uint16_t *g_lsc;             /* per pixel, per channel gain, 1024 = 1.0 */
static uint8_t g_tone[4096];
static uint8_t *g_img, *g_prev;     /* IW x IH x 3, R G B */

static void build_tables(void)
{
    g_lsc = malloc((size_t)IW * IH * 3 * sizeof *g_lsc);
    for (int y = 0; y < IH; y++)
        for (int x = 0; x < IW; x++) {
            double dx = (x - IW / 2.0) / (IW / 2.0), dy = (y - IH / 2.0) / (IH / 2.0);
            double r2 = (dx * dx + dy * dy) / 2.0;                       /* 0 centre .. 1 corner */
            double lum = 1.0 + 0.35 * r2 + 0.15 * r2 * r2;                /* vignetting */
            double red = 1.0 + 0.27 * (1.0 - exp(-3.5 * r2));             /* the lens passes less red off-axis */
            double blue = 1.0 + 0.03 * r2;
            uint16_t *g = g_lsc + ((size_t)y * IW + x) * 3;
            g[0] = (uint16_t)(1024 * lum * red);
            g[1] = (uint16_t)(1024 * lum);
            g[2] = (uint16_t)(1024 * lum * blue);
        }
    for (int i = 0; i < 4096; i++) {
        double v = i / 4095.0;
        double s = v <= 0.0031308 ? v * 12.92 : 1.055 * pow(v, 1 / 2.4) - 0.055;      /* sRGB */
        s = s - 0.18 * sin(2 * M_PI * s) / (2 * M_PI);                                  /* a little contrast */
        g_tone[i] = (uint8_t)(clampd(s, 0, 1) * 255.0 + 0.5);
    }
    g_img = calloc(1, (size_t)IW * IH * 3);
    g_prev = calloc(1, (size_t)IW * IH * 3);
}

struct stats { double sr, sg, sb, graw; long n, nraw, sat, total; };
struct look { int gain[3]; int ccm[9]; int blend_prev; };     /* gains and matrix at 1024 = 1.0 */

static inline int clip12(int v) { return v < 0 ? 0 : v > 4095 ? 4095 : v; }
static inline int clip12s(int v) { return v < -4095 ? -4095 : v > 4095 ? 4095 : v; }

/* One raw frame -> g_img, gathering exposure and colour statistics on the way. */
static void process(const uint8_t *raw, int stride, const struct look *lk, struct stats *st)
{
    memset(st, 0, sizeof *st);
    const int *m = lk->ccm;
    for (int y = 0; y < IH; y++) {
        const uint8_t *r0 = raw + (size_t)(2 * y) * stride, *r1 = r0 + stride;
        const uint16_t *lsc = g_lsc + (size_t)y * IW * 3;
        uint8_t *out = g_img + (size_t)y * IW * 3;
        for (int x = 0; x < IW; x += 2, r0 += 5, r1 += 5, lsc += 6, out += 6) {
            /* five bytes hold four 10-bit pixels: two R G pairs on this row, two G B pairs on the next */
            int px[2][3];
            px[0][0] = (r0[0] << 2 | (r0[4] & 3)) - BLACK;
            px[1][0] = (r0[2] << 2 | (r0[4] >> 4 & 3)) - BLACK;
            px[0][1] = ((r0[1] << 2 | (r0[4] >> 2 & 3)) + (r1[0] << 2 | (r1[4] & 3))) / 2 - BLACK;
            px[1][1] = ((r0[3] << 2 | (r0[4] >> 6 & 3)) + (r1[2] << 2 | (r1[4] >> 4 & 3))) / 2 - BLACK;
            px[0][2] = (r1[1] << 2 | (r1[4] >> 2 & 3)) - BLACK;
            px[1][2] = (r1[3] << 2 | (r1[4] >> 6 & 3)) - BLACK;
            for (int k = 0; k < 2; k++) {
                int R = px[k][0] < 0 ? 0 : px[k][0], G = px[k][1] < 0 ? 0 : px[k][1], B = px[k][2] < 0 ? 0 : px[k][2];
                if (((x + k) & 3) == 0 && (y & 3) == 0) {                         /* one pixel in sixteen */
                    st->total++;
                    if (R > WHITE - 30 || G > WHITE - 30 || B > WHITE - 30) st->sat++;
                    else {
                        st->graw += G;                                            /* exposure: light as the sensor got it */
                        st->nraw++;
                        if (G > 10) {                                             /* colour: after the lens correction */
                            st->sr += R * (double)lsc[k * 3];
                            st->sg += G * (double)lsc[k * 3 + 1];
                            st->sb += B * (double)lsc[k * 3 + 2];
                            st->n++;
                        }
                    }
                }
                /* lens shading and white balance, to 12 bits, clipped at white so highlights stay neutral.
                 * Values below black are kept negative until after the matrix: sensor noise then averages
                 * to black instead of being rectified into a colour cast in dark pictures. */
                R = clip12s((int)(((int64_t)px[k][0] * lsc[k * 3] >> 10) * lk->gain[0] >> 10));
                G = clip12s((int)(((int64_t)px[k][1] * lsc[k * 3 + 1] >> 10) * lk->gain[1] >> 10));
                B = clip12s((int)(((int64_t)px[k][2] * lsc[k * 3 + 2] >> 10) * lk->gain[2] >> 10));
                out[k * 3] = g_tone[clip12((m[0] * R + m[1] * G + m[2] * B) >> 10)];
                out[k * 3 + 1] = g_tone[clip12((m[3] * R + m[4] * G + m[5] * B) >> 10)];
                out[k * 3 + 2] = g_tone[clip12((m[6] * R + m[7] * G + m[8] * B) >> 10)];
            }
        }
    }
    if (lk->blend_prev) {                       /* in very low light, average with the previous frame: less noise */
        size_t n = (size_t)IW * IH * 3;
        for (size_t i = 0; i < n; i++) g_img[i] = (uint8_t)((g_img[i] + g_prev[i] + 1) >> 1);
    }
    memcpy(g_prev, g_img, (size_t)IW * IH * 3);
}

/* g_img -> the requested size, orientation and byte order. */
struct outmap { int ow, oh, bpp; int *x0, *x1, *y0, *y1; bool rot180, mirror, bgrx; };

static void outmap_init(struct outmap *o)
{
    double want = (double)o->ow / o->oh, have = (double)IW / IH;
    int cw = IW, ch = IH;
    if (have > want) cw = (int)(IH * want + 0.5);
    else ch = (int)(IW / want + 0.5);
    int cx = (IW - cw) / 2, cy = (IH - ch) / 2;
    o->x0 = malloc(sizeof(int) * o->ow * 2);
    o->x1 = o->x0 + o->ow;
    o->y0 = malloc(sizeof(int) * o->oh * 2);
    o->y1 = o->y0 + o->oh;
    for (int i = 0; i < o->ow; i++) {
        o->x0[i] = cx + (int)((int64_t)i * cw / o->ow);
        o->x1[i] = cx + (int)((int64_t)(i + 1) * cw / o->ow);
        if (o->x1[i] <= o->x0[i]) o->x1[i] = o->x0[i] + 1;
    }
    for (int i = 0; i < o->oh; i++) {
        o->y0[i] = cy + (int)((int64_t)i * ch / o->oh);
        o->y1[i] = cy + (int)((int64_t)(i + 1) * ch / o->oh);
        if (o->y1[i] <= o->y0[i]) o->y1[i] = o->y0[i] + 1;
    }
}

static void render(const struct outmap *o, uint8_t *dst)
{
    for (int oy = 0; oy < o->oh; oy++) {
        int sy = o->rot180 ? o->oh - 1 - oy : oy;
        for (int ox = 0; ox < o->ow; ox++) {
            int sx = (o->rot180 != o->mirror) ? o->ow - 1 - ox : ox;
            int x0 = o->x0[sx], x1 = o->x1[sx], y0 = o->y0[sy], y1 = o->y1[sy];
            unsigned r = 0, g = 0, b = 0, n = (unsigned)((x1 - x0) * (y1 - y0));
            for (int y = y0; y < y1; y++) {
                const uint8_t *p = g_img + ((size_t)y * IW + x0) * 3;
                for (int x = x0; x < x1; x++, p += 3) {
                    r += p[0];
                    g += p[1];
                    b += p[2];
                }
            }
            uint8_t *d = dst + ((size_t)oy * o->ow + ox) * o->bpp;
            if (o->bgrx) {
                d[0] = (uint8_t)(b / n);
                d[1] = (uint8_t)(g / n);
                d[2] = (uint8_t)(r / n);
                d[3] = 255;
            } else {
                d[0] = (uint8_t)(r / n);
                d[1] = (uint8_t)(g / n);
                d[2] = (uint8_t)(b / n);
            }
        }
    }
}

int main(int argc, char **argv)
{
    struct outmap om = { .ow = IW, .oh = IH, .bpp = 4, .bgrx = true };
    int fps = 15, mains = 60;
    long max_frames = 0;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : "";
        if (!strcmp(a, "--size") && sscanf(v, "%dx%d", &om.ow, &om.oh) == 2) i++;
        else if (!strcmp(a, "--fps")) fps = atoi(v), i++;
        else if (!strcmp(a, "--rotate")) om.rot180 = atoi(v) == 180, i++;
        else if (!strcmp(a, "--mirror")) om.mirror = true;
        else if (!strcmp(a, "--format")) om.bgrx = strcmp(v, "rgb") != 0, i++;
        else if (!strcmp(a, "--mains")) mains = atoi(v), i++;
        else if (!strcmp(a, "--green") && atof(v) >= 0.7 && atof(v) <= 1.6) g_green = atof(v), i++;
        else if (!strcmp(a, "--frames")) max_frames = atol(v), i++;
        else if (!strcmp(a, "--verbose")) g_verbose = true;
        else {
            fprintf(stderr, "usage: wp_cam [--size WxH] [--fps N] [--rotate 0|180] [--mirror] [--format bgrx|rgb] [--mains 50|60] [--green 0.7..1.6] [--frames N] [--verbose]\n");
            return 2;
        }
    }
    if (om.ow < 16 || om.oh < 16 || om.ow > IW || om.oh > IH || fps < 1 || fps > 30) {
        fprintf(stderr, "wp_cam: size must be 16x16..%dx%d and fps 1..30\n", IW, IH);
        return 2;
    }
    om.bpp = om.bgrx ? 4 : 3;
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, on_sig);

    /* Route the sensor to the capture node at the full-view binned mode. The sensor's entity name carries
     * its I2C bus number, which is not the same on every boot, so the sensor is looked up first. */
    g_sensor = open_sensor();
    if (g_sensor < 0) fprintf(stderr, "wp_cam: sensor controls not found: exposure will not adapt\n");
    char mc[900];
    snprintf(mc, sizeof mc,
             "media-ctl -d /dev/media0 -l '\"msm_csiphy0\":1->\"msm_csid0\":0[1],\"msm_csid0\":1->\"msm_vfe0_rdi0\":0[1]' "
             "-V '\"%s\":0[fmt:SRGGB10_1X10/1640x1232 field:none],\"msm_csiphy0\":0[fmt:SRGGB10_1X10/1640x1232 field:none],"
             "\"msm_csid0\":0[fmt:SRGGB10_1X10/1640x1232 field:none],\"msm_vfe0_rdi0\":0[fmt:SRGGB10_1X10/1640x1232 field:none]' "
             ">/dev/null 2>&1", g_sensor_name);
    if (system(mc) != 0)
        fprintf(stderr, "wp_cam: media-ctl could not set the camera pipeline up (continuing with what is there)\n");
    int fd = open("/dev/video0", O_RDWR);
    if (fd < 0) {
        perror("wp_cam: /dev/video0");
        return 1;
    }
    struct v4l2_format fmt = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
    fmt.fmt.pix_mp.width = RAW_W;
    fmt.fmt.pix_mp.height = RAW_H;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_SRGGB10P;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;
    if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0 || fmt.fmt.pix_mp.width != RAW_W || fmt.fmt.pix_mp.height != RAW_H) {
        fprintf(stderr, "wp_cam: the camera would not give %dx%d raw (%s). Is something else using it?\n", RAW_W, RAW_H, strerror(errno));
        return 1;
    }
    int stride = (int)fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    struct v4l2_requestbuffers rb = { .count = NBUF, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, .memory = V4L2_MEMORY_MMAP };
    if (xioctl(fd, VIDIOC_REQBUFS, &rb) < 0 || rb.count < 2) {
        fprintf(stderr, "wp_cam: no capture buffers (%s). Is something else using the camera?\n", strerror(errno));
        return 1;
    }
    struct buf bufs[NBUF];
    for (unsigned i = 0; i < rb.count; i++) {
        struct v4l2_plane pl = { 0 };
        struct v4l2_buffer b = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, .memory = V4L2_MEMORY_MMAP, .index = i, .length = 1 };
        b.m.planes = &pl;
        if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) return 1;
        bufs[i].len = pl.length;
        bufs[i].p = mmap(NULL, pl.length, PROT_READ, MAP_SHARED, fd, pl.m.mem_offset);
        if (bufs[i].p == MAP_FAILED || xioctl(fd, VIDIOC_QBUF, &b) < 0) return 1;
    }

    build_tables();
    outmap_init(&om);
    size_t out_len = (size_t)om.ow * om.oh * om.bpp;
    uint8_t *out = malloc(out_len);

    /* exposure state */
    const double flick = 1e6 / (2.0 * mains) / LINE_US;              /* sensor lines in one flicker period */
    double total = 4 * flick * 4.0;                                  /* exposure lines x gain: an indoor start */
    double again = 1, dgain = 1, rg = 0.655 * g_green, bg = 0.372 * g_green, ct = 2900;  /* start from warm indoor light */
    int exp_lines = 0, settle = 0;
    #define APPLY_EXPOSURE() do {                                                                         \
        int nmax = total / (4 * flick) > 6.0 ? 8 : 4;                                                     \
        if (total <= flick) { exp_lines = (int)clampd(total, 4, flick); again = 1; }                       \
        else { int n = (int)(total / flick); if (n > nmax) n = nmax; exp_lines = (int)(n * flick + 0.5);   \
               again = clampd(total / exp_lines, 1, MAX_AGAIN); }                                          \
        dgain = clampd(total / (exp_lines * again), 1, MAX_DGAIN);                                         \
        int frame = exp_lines + 8 > BASE_FRAME_LINES ? exp_lines + 8 : BASE_FRAME_LINES;                   \
        sensor_set(V4L2_CID_VBLANK, frame - RAW_H);                                                        \
        sensor_set(V4L2_CID_EXPOSURE, exp_lines);                                                          \
        sensor_set(V4L2_CID_ANALOGUE_GAIN, (int)(256.0 - 256.0 / again + 0.5));                            \
        settle = 4;                                                                                        \
    } while (0)
    APPLY_EXPOSURE();

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        perror("wp_cam: stream on");
        return 1;
    }
    double next_out = now_s(), last_log = 0;
    long frames = 0;
    while (!g_stop) {
        struct v4l2_plane pl = { 0 };
        struct v4l2_buffer b = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, .memory = V4L2_MEMORY_MMAP, .length = 1 };
        b.m.planes = &pl;
        if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
            if (errno == EAGAIN) continue;
            perror("wp_cam: capture");
            break;
        }
        double t = now_s();
        if (t + 0.004 >= next_out && !(b.flags & V4L2_BUF_FLAG_ERROR)) {
            next_out += 1.0 / fps;
            if (next_out < t) next_out = t + 1.0 / fps;

            /* this frame's look: white balance from the curve, matrix by colour temperature, calmer in the dark */
            struct look lk;
            double norm = 4095.0 / WHITE * dgain;
            lk.gain[0] = (int)(1024 * norm / rg);
            lk.gain[1] = (int)(1024 * norm);
            lk.gain[2] = (int)(1024 * norm / bg);
            double mix = clampd((ct - 2860.0) / (4650.0 - 2860.0), 0, 1), boost = again * dgain;
            double sat = boost < 8 ? 1.0 : clampd(1.0 - (boost - 8) / 80.0, 0.7, 1.0);
            for (int i = 0; i < 9; i++) {
                double c = CCM_2860[i] * (1 - mix) + CCM_4650[i] * mix, id = (i % 4 == 0) ? 1.0 : 0.0;
                lk.ccm[i] = (int)lround(1024 * (id + (c - id) * sat));
            }
            lk.blend_prev = boost > 12;

            struct stats st;
            process(bufs[b.index].p, stride, &lk, &st);
            render(&om, out);
            size_t off = 0;
            while (off < out_len && !g_stop) {
                ssize_t w = write(STDOUT_FILENO, out + off, out_len - off);
                if (w < 0) {
                    if (errno == EINTR) continue;
                    g_stop = 1;
                    break;
                }
                off += (size_t)w;
            }
            frames++;
            if (max_frames && frames >= max_frames) g_stop = 1;

            if (settle > 0) settle--;
            else if (st.total > 0) {
                /* white balance: grey-world estimate, pulled onto the curve, eased in */
                if (st.n > st.total / 20 && st.sg > 0) {
                    double r_c = rg, b_c = bg, ct_c = ct;
                    ct_project(st.sr / st.sg, st.sb / st.sg, &r_c, &b_c, &ct_c);
                    rg += (r_c - rg) * 0.12;
                    bg += (b_c - bg) * 0.12;
                    ct += (ct_c - ct) * 0.12;
                }
                /* exposure: mean green of the unclipped part, with the clipped part counted as white */
                double satf = (double)st.sat / st.total;
                double mean = (st.nraw ? st.graw / st.nraw / WHITE : 0) * (1 - satf) + satf;
                double level = mean * dgain, target = satf > 0.05 ? 0.13 : 0.16;
                double ratio = target / (level > 1e-4 ? level : 1e-4);
                if (ratio > 1.10 || ratio < 0.90) {
                    double max_total = 8 * flick * MAX_AGAIN * MAX_DGAIN;
                    total = clampd(total * clampd(pow(ratio, 0.6), 0.33, 3.0), 4, max_total);
                    APPLY_EXPOSURE();
                }
                if (g_verbose && t - last_log > 1.0) {
                    last_log = t;
                    fprintf(stderr, "wp_cam: level %.3f clipped %.1f%%  exposure %d lines (%.1f ms) gain %.2f x%.2f  %.0f K  r/g %.3f b/g %.3f\n",
                            level, satf * 100, exp_lines, exp_lines * LINE_US / 1000, again, dgain, ct, rg, bg);
                }
            }
        }
        if (xioctl(fd, VIDIOC_QBUF, &b) < 0) break;
    }
    xioctl(fd, VIDIOC_STREAMOFF, &type);
    close(fd);
    return 0;
}
