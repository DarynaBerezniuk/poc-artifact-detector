#include "ui.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "config.h"
#include "lcd.h"
#include "gfx.h"
#include "nav.h"

/* The UI is designed for a 240x240 round screen (as on Bear); everything is scaled to the
 * largest circle that fits. A taller panel (e.g. ST7735 128x160) gets a status
 * bar below the circle. */
#define R_OUT     ((LCD_W < LCD_H ? LCD_W : LCD_H) / 2)
#define LANDSCAPE (LCD_W > LCD_H)
#define CX        (LANDSCAPE ? R_OUT : LCD_W / 2)
#define CY        R_OUT
#define HAS_BAR   (!LANDSCAPE && LCD_H - 2 * R_OUT >= 20)   /* status bar below the circle */
#define BAR_Y     (2 * R_OUT)
#define HAS_SIDE  (LANDSCAPE && LCD_W - 2 * R_OUT >= 20)    /* status panel right of the circle */
#define SIDE_X    (2 * R_OUT)
#define SIDE_CX   ((SIDE_X + LCD_W) / 2)
#define PI_F ((float)M_PI)

#define COL_BG      RGB565(0, 14, 4)
#define COL_DIM     RGB565(0, 70, 26)
#define COL_MID     RGB565(0, 130, 48)
#define COL_BRIGHT  RGB565(90, 255, 110)
#define COL_AMBER   RGB565(255, 180, 0)
#define COL_RED     RGB565(255, 60, 40)

static float scf(float v) { return v * (float)R_OUT / 120.0f; }
static int sc(float v) { return (int)lroundf(scf(v)); }

static void polar(float r, float a, int *x, int *y) {
    *x = CX + (int)lroundf(scf(r) * sinf(a));
    *y = CY - (int)lroundf(scf(r) * cosf(a));
}

/* Text placed in 240x240 design coordinates (y = top of text): scaled, and
 * shrunk further if it would cross the outer tick ring. */
static void text(int y, const char *str, int scale, uint16_t c) {
    int s = (int)lroundf(scf((float)scale));
    if (s < 1) s = 1;
    int cy = CY + sc((float)y + 3.5f * (float)scale - 120.0f);
    float r_in = scf(100.0f);
    while (s > 1) {
        float dy = fabsf((float)(cy - CY)) + 3.5f * (float)s;
        float half = dy < r_in ? sqrtf(r_in * r_in - dy * dy) : 0.0f;
        if (gfx_text_width(str, s) <= 2.0f * half) break;
        s--;
    }
    gfx_text_center(CX, cy - (7 * s) / 2, str, s, c);
}

esp_err_t ui_init(void) {
    esp_err_t e = gfx_init();
    if (e != ESP_OK) return e;
    e = lcd_init();
    if (e != ESP_OK) return e;
    gfx_clear(COL_BG);
    gfx_present();
    lcd_backlight(true);
    return ESP_OK;
}

void ui_boot_progress(const char *line1, const char *line2, float progress) {
    gfx_clear(COL_BG);
    gfx_ring(CX, CY, sc(112), sc(114), COL_DIM);
    if (progress < 0.0f) progress = 0.0f;
    if (progress > 1.0f) progress = 1.0f;
    gfx_arc(CX, CY, sc(104), sc(110), 0.0f, 2.0f * PI_F * progress, COL_BRIGHT);
    text(70, "VELES", 5, COL_BRIGHT);
    text(125, line1, 3, COL_AMBER);
    text(155, line2, 2, COL_MID);
    if (HAS_BAR) {
        char pct[16];
        snprintf(pct, sizeof(pct), "%d%%", (int)(progress * 100.0f));
        gfx_text_center(CX, BAR_Y + (LCD_H - BAR_Y - 14) / 2, pct, 2, COL_MID);
    } else if (HAS_SIDE) {
        char pct[16];
        snprintf(pct, sizeof(pct), "%d%%", (int)(progress * 100.0f));
        gfx_text_center(SIDE_CX, LCD_H / 2 - 4, pct, 1, COL_MID);
    }
    gfx_present();
}

void ui_error(const char *line1, const char *line2) {
    gfx_clear(COL_BG);
    gfx_ring(CX, CY, sc(112), sc(114), COL_RED);
    text(90, line1, 3, COL_RED);
    text(130, line2, 2, COL_AMBER);
    gfx_present();
}

/* ---- Map view: screen up = where the user faces, user in the centre. ---- */

#define MAP_R       sc(96.0f)   /* pixel radius of the outermost range ring */
#define COL_ART     RGB565(255, 40, 30)
#define COL_ART_DIM RGB565(150, 30, 20)
#define COL_USER    RGB565(90, 255, 140)

/* Fixed logarithmic radius: no zoom levels, so the dot always moves outwards
 * when the range grows, close range keeps detail and MAP_MAX_M still fits. */
#define MAP_MAX_M   30.0f
#define MAP_KNEE_M  1.0f

static float map_px(float m) {
    if (m < 0.0f) m = 0.0f;
    if (m > MAP_MAX_M) m = MAP_MAX_M;
    return (float)MAP_R * log1pf(m / MAP_KNEE_M) / log1pf(MAP_MAX_M / MAP_KNEE_M);
}

static void map_xy(float dist_px, float a, float *x, float *y) {
    *x = (float)CX + dist_px * sinf(a);
    *y = (float)CY - dist_px * cosf(a);
}

/* Dashed ellipse centred at (cx, cy); `t` axis is perpendicular to bearing a. */
static void dashed_ellipse(float cx, float cy, float a, float rt, float rr, uint16_t c) {
    float ux = sinf(a), uy = -cosf(a);   /* radial (away from user) */
    float tx = cosf(a), ty = sinf(a);    /* tangential */
    int n = (int)(2.0f * PI_F * (rt > rr ? rt : rr));
    if (n < 24) n = 24;
    for (int i = 0; i < n; i++) {
        if ((i * 12 / n) % 2) continue;
        float f = 2.0f * PI_F * (float)i / (float)n;
        float ct = rt * cosf(f), cr = rr * sinf(f);
        gfx_pixel((int)lroundf(cx + ct * tx + cr * ux), (int)lroundf(cy + ct * ty + cr * uy), c);
    }
}

static void dashed_circle(int cx, int cy, int r, int dashes, uint16_t c) {
    int n = (int)(2.0f * PI_F * (float)r);
    if (n < 8) n = 8;
    for (int i = 0; i < n; i++) {
        if ((i * dashes * 2 / n) % 2) continue;
        float f = 2.0f * PI_F * (float)i / (float)n;
        gfx_pixel(cx + (int)lroundf((float)r * sinf(f)), cy - (int)lroundf((float)r * cosf(f)), c);
    }
}

static void draw_base(const nav_view_t *v, bool lost) {
    uint16_t mid = lost ? RGB565(0, 60, 24) : COL_MID;
    gfx_clear(COL_BG);
    gfx_ring(CX, CY, sc(111), sc(113), mid);
    for (int d = 0; d < 360; d += 15) {
        float a = d * PI_F / 180.0f;
        int x0, y0, x1, y1;
        float r0 = (d % 90 == 0) ? 102.0f : 106.0f;
        polar(r0, a, &x0, &y0);
        polar(110.0f, a, &x1, &y1);
        gfx_line(x0, y0, x1, y1, mid);
    }
    if (!lost) {
        int nx, ny, ax, ay, bx, by;
        polar(118.0f, v->north_rad, &nx, &ny);
        polar(102.0f, v->north_rad - 0.14f, &ax, &ay);
        polar(102.0f, v->north_rad + 0.14f, &bx, &by);
        gfx_fill_tri(nx, ny, ax, ay, bx, by, COL_AMBER);
    }
}

static void draw_grid(bool lost) {
    static const float rings_m[] = {1.0f, 2.0f, 5.0f, 10.0f, 20.0f};
    uint16_t dim = lost ? RGB565(0, 40, 16) : COL_DIM;
    int mr = MAP_R;
    for (int i = 0; i < 5; i++) gfx_circle(CX, CY, (int)lroundf(map_px(rings_m[i])), dim);
    gfx_circle(CX, CY, mr, dim);
    gfx_line(CX - mr, CY, CX + mr, CY, dim);
    gfx_line(CX, CY - mr, CX, CY + mr, dim);
    if (lost) return;
    /* 1 m ring is too small to label */
    for (int i = 1; i < 5; i++) {
        char lbl[8];
        snprintf(lbl, sizeof(lbl), "%d", (int)rings_m[i]);
        float x, y;
        map_xy(map_px(rings_m[i]), i == 4 ? 0.42f : 0.78f, &x, &y);   /* 20 apart from 10 */
        gfx_text((int)x + 1, (int)y - 8, lbl, 1, COL_MID);
    }
}

static void draw_user(void) {
    int s = R_OUT >= 100 ? 2 : 1;
    gfx_fill_tri(CX, CY - 7 * s, CX - 5 * s, CY + 5 * s, CX, CY + 2 * s, COL_USER);
    gfx_fill_tri(CX, CY - 7 * s, CX + 5 * s, CY + 5 * s, CX, CY + 2 * s, RGB565(40, 200, 90));
}

static void draw_targets(const nav_view_t *v, uint32_t t) {
    float d = map_px(v->range_m);

    if (!v->have_target) {
        /* direction unknown: the artifact is somewhere on this circle */
        dashed_circle(CX, CY, (int)lroundf(d), 24, COL_ART_DIM);
        return;
    }
    if (v->have_mirror) {
        float mx, my;
        map_xy(d, v->mirror_rad, &mx, &my);
        dashed_circle((int)lroundf(mx), (int)lroundf(my), R_OUT >= 100 ? 7 : 4, 4, COL_AMBER);
        gfx_pixel((int)lroundf(mx), (int)lroundf(my), COL_AMBER);
    }
    float x, y;
    map_xy(d, v->target_rad, &x, &y);
    /* keep the angular width of the uncertainty: spread/range of the circle at d */
    float rt = v->range_m > 0.1f ? d * v->target_spread_m / v->range_m : (float)MAP_R;
    if (rt < 5.0f) rt = 5.0f;
    if (rt > (float)MAP_R) rt = (float)MAP_R;
    float rr = rt * 0.5f;
    if (rr < 4.0f) rr = 4.0f;
    dashed_ellipse(x, y, v->target_rad, rt, rr, COL_AMBER);

    uint32_t period = v->pulse_period_ms < 200 ? 200 : v->pulse_period_ms;
    float phase = (float)(t % period) / (float)period;
    int dot = R_OUT >= 100 ? 6 : 3;
    int glow = dot + 1 + (int)(phase * (float)(dot + 2));
    int ix = (int)lroundf(x), iy = (int)lroundf(y);
    gfx_circle(ix, iy, glow, phase < 0.5f ? COL_ART : COL_ART_DIM);
    gfx_fill_circle(ix, iy, dot, COL_ART);
}

static void fmt_range(char *buf, size_t n, float r) {
    if (r < 10.0f) snprintf(buf, n, "%.2f", r);
    else snprintf(buf, n, "%.1f", r);
}

static void draw_bar(const nav_view_t *v, bool lost) {
    const char *hint;
    uint16_t hc = COL_AMBER;
    if (lost) { hint = "NO SIGNAL"; hc = COL_RED; }
    else if (v->state == NAV_CLOSE) hint = "VERY CLOSE";
    else if (v->have_mirror) hint = "MOVE SIDEWAYS";
    else if (!v->have_target) hint = "WALK AROUND";
    else { hint = "FOLLOW THE DOT"; hc = COL_MID; }
    int y = BAR_Y + 4;
    gfx_text_center(CX, y, hint, 1, hc);
    y += 12;
    if (!lost) {
        const char *tr = v->trend < 0 ? "WARMER" : v->trend > 0 ? "COLDER" : "STEADY";
        gfx_text(2, y, tr, 1, v->trend < 0 ? COL_BRIGHT : v->trend > 0 ? COL_AMBER : COL_MID);
    }
    if (!v->mag_ok) gfx_text(LCD_W - 2 - gfx_text_width("MAG!", 1), y, "MAG!", 1, COL_AMBER);
}

/* Narrow panel (32 px, 5 characters per line) for the landscape layout. */
static void draw_side(const nav_view_t *v, bool lost) {
    gfx_line(SIDE_X + 1, 4, SIDE_X + 1, LCD_H - 5, COL_DIM);
    int cx = SIDE_CX + 1;

    /* trend: arrow up = warmer, arrow down = colder */
    if (!lost) {
        uint16_t tc = v->trend < 0 ? COL_BRIGHT : v->trend > 0 ? COL_AMBER : COL_MID;
        if (v->trend < 0) {
            gfx_fill_tri(cx, 8, cx - 8, 22, cx + 8, 22, tc);
            gfx_text_center(cx, 27, "WARM", 1, tc);
        } else if (v->trend > 0) {
            gfx_fill_tri(cx, 22, cx - 8, 8, cx + 8, 8, tc);
            gfx_text_center(cx, 27, "COLD", 1, tc);
        } else {
            gfx_fill_tri(cx - 8, 14, cx + 8, 14, cx, 16, tc);
            gfx_fill_tri(cx - 8, 16, cx + 8, 14, cx + 8, 16, tc);
            gfx_text_center(cx, 27, "SAME", 1, tc);
        }
    }

    /* hint, up to two short lines */
    const char *l1, *l2;
    uint16_t hc = COL_AMBER;
    if (lost) { l1 = "NO"; l2 = "SIGNL"; hc = COL_RED; }
    else if (v->state == NAV_CLOSE) { l1 = "VERY"; l2 = "CLOSE"; }
    else if (v->have_mirror) { l1 = "STEP"; l2 = "SIDE"; }
    else if (!v->have_target) { l1 = "WALK"; l2 = "ROUND"; }
    else { l1 = "GO TO"; l2 = "DOT"; hc = COL_MID; }
    gfx_text_center(cx, 54, l1, 1, hc);
    gfx_text_center(cx, 64, l2, 1, hc);

    if (!v->mag_ok) gfx_text_center(cx, LCD_H - 14, "MAG!", 1, COL_AMBER);
}

static void draw_frame(const nav_view_t *v, uint32_t t) {
    bool lost = v->state == NAV_LOST;
    draw_base(v, lost);
    draw_grid(lost);

    if (lost) {
        text(100, "NO SIGNAL", 3, COL_RED);
    } else {
        char buf[24];
        fmt_range(buf, sizeof(buf), v->range_m);
        text(166, buf, 3, COL_BRIGHT);
        draw_targets(v, t);
        draw_user();
    }
    if (HAS_BAR) draw_bar(v, lost);
    else if (HAS_SIDE) draw_side(v, lost);
    else if (!v->mag_ok) text(214, "MAG!", 2, COL_AMBER);
}

static void ui_task(void *arg) {
    nav_view_t v;
    const TickType_t period = pdMS_TO_TICKS(1000 / UI_FPS);
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, period);
        nav_view_update(&v);
        draw_frame(&v, (uint32_t)(esp_timer_get_time() / 1000));
        gfx_present();
    }
}

void ui_start(void) {
    xTaskCreatePinnedToCore(ui_task, "ui", 6144, NULL, 3, NULL, 1);
}
