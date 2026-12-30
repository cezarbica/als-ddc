/*
 * drm_lightmap.c - Zero-dependency DRM/KMS sparse framebuffer light-map sampler.
 *
 * Reads active CRTC scanout framebuffers directly from /dev/dri/card* using
 * Linux DRM ioctls (no ffmpeg, no libdrm-dev, no compositor/PipeWire overhead).
 * Samples a sparse GRID_W x GRID_H grid (default 32x18 = 576 pixels/monitor),
 * decodes sRGB -> linear luminance, and emits one compact JSON line per monitor:
 *   {"connector":"HDMI-A-2","w":2560,"h":1440,"luma_mean":0.234,"luma_p90":0.712,"r":0.24,"g":0.23,"b":0.22}
 *
 * Build (zero external dev libs required):
 *   gcc -O2 -Wall -Wextra host/drm_lightmap.c -lm -o host/drm_lightmap
 *
 * Grant read access to DRM FB handles without running the whole daemon as root:
 *   sudo setcap cap_sys_admin+ep host/drm_lightmap
 *
 * Usage:
 *   ./host/drm_lightmap [--device auto|/dev/dri/card1] [--check] [--once] [--interval auto|0.08]
 */

#define _GNU_SOURCE
#include <drm/drm.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode.h>
#include <drm/i915_drm.h>

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#define GRID_W 32
#define GRID_H 18
#define MAX_SAMPLES (GRID_W * GRID_H)
#define MAX_CONNS 8

typedef struct {
    char name[32];
    int has_value;
    float last_score;
    double last_emit_at;
    /* Cached connector/CRTC metadata */
    uint32_t crtc_id;
    int active;
    double refresh_hz;
    double interval_s;
    double next_sample_at;
    /* Cached framebuffer mapping (avoids mmap/munmap/GEM_CLOSE on same fb_id) */
    uint32_t cached_fb_id;
    uint32_t cached_handle;
    int cached_prime_fd;
    void *cached_map;
    size_t cached_map_size;
    uint32_t cached_w, cached_h, cached_pitch, cached_off0, cached_format;
    uint64_t cached_mod, cached_eff_mod;
    int mod_warned;
} conn_state_t;

static conn_state_t g_conn_states[MAX_CONNS];
static float srgb_lut[256];

/* Returns 1 if the DRM kernel driver supports hardware-detiled lightmap sampling. */
static int drm_driver_supported(const char *driver_name) {
    if (!driver_name || !driver_name[0]) return 0;
    return strcmp(driver_name, "i915") == 0;
}

/* Returns 1 if the framebuffer modifier can be safely read on the CPU. */
static int drm_modifier_supported(uint64_t mod, int used_gtt) {
    return (mod == DRM_FORMAT_MOD_LINEAR) || (used_gtt != 0);
}

static int get_drm_driver_name(int fd, char *out, size_t out_sz) {
    if (!out || out_sz == 0) return -1;
    out[0] = '\0';
    struct drm_version ver;
    memset(&ver, 0, sizeof(ver));
    ver.name = out;
    ver.name_len = out_sz - 1;
    if (ioctl(fd, DRM_IOCTL_VERSION, &ver) != 0) {
        out[0] = '\0';
        return -1;
    }
    if (ver.name_len >= out_sz) ver.name_len = out_sz - 1;
    out[ver.name_len] = '\0';
    return 0;
}

/* Exit code when auto-probing finds no supported DRM device:
 *   1 = transient permission error (EACCES/EPERM, e.g. waiting for seat ACL) -> retry
 *   2 = permanent unsupported GPU driver or no /dev/dri/card* device -> stop */
static int drm_auto_open_exit_code(int saw_eacces) {
    return saw_eacces ? 1 : 2;
}

/* Probe /dev/dri/card0..card15 and pick the first supported DRM device.
 * Returns an open fd (>= 0) for a supported device, or -1 if none found.
 * If an unsupported device was seen, fills chosen_path/chosen_driver for diagnostics.
 * Sets *saw_eacces_out to 1 if any /dev/dri/card* failed open() with EACCES/EPERM. */
static int open_drm_device_auto(
    char *chosen_path, size_t path_sz,
    char *chosen_driver, size_t driver_sz,
    int *saw_eacces_out
) {
    char path[64];
    char drv[64];
    char first_path[64] = "";
    char first_driver[64] = "";
    int saw_eacces = 0;

    for (int i = 0; i < 16; i++) {
        snprintf(path, sizeof(path), "/dev/dri/card%d", i);
        int fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) {
            if (errno == EACCES || errno == EPERM) {
                saw_eacces = 1;
                if (!first_path[0]) {
                    snprintf(first_path, sizeof(first_path), "%s", path);
                    snprintf(first_driver, sizeof(first_driver), "permission_denied");
                }
            }
            continue;
        }

        if (get_drm_driver_name(fd, drv, sizeof(drv)) == 0 && drv[0] != '\0') {
            if (drm_driver_supported(drv)) {
                snprintf(chosen_path, path_sz, "%s", path);
                snprintf(chosen_driver, driver_sz, "%s", drv);
                if (saw_eacces_out) *saw_eacces_out = saw_eacces;
                return fd;
            }
            if (!first_path[0] || strcmp(first_driver, "permission_denied") == 0) {
                snprintf(first_path, sizeof(first_path), "%s", path);
                snprintf(first_driver, sizeof(first_driver), "%s", drv);
            }
        }
        close(fd);
    }

    snprintf(chosen_path, path_sz, "%s", first_path);
    snprintf(chosen_driver, driver_sz, "%s", first_driver);
    if (saw_eacces_out) *saw_eacces_out = saw_eacces;
    return -1;
}

static void release_cached_fb(int fd, conn_state_t *st) {
    if (st->cached_map != NULL && st->cached_map != MAP_FAILED) {
        munmap(st->cached_map, st->cached_map_size);
    }
    st->cached_map = NULL;
    st->cached_map_size = 0;
    if (st->cached_prime_fd >= 0) {
        close(st->cached_prime_fd);
        st->cached_prime_fd = -1;
    }
    if (st->cached_handle != 0) {
        struct drm_gem_close close_arg;
        memset(&close_arg, 0, sizeof(close_arg));
        close_arg.handle = st->cached_handle;
        ioctl(fd, DRM_IOCTL_GEM_CLOSE, &close_arg);
        st->cached_handle = 0;
    }
    st->cached_fb_id = 0;
}

static void release_all_cached_fbs(int fd) {
    for (int i = 0; i < MAX_CONNS; i++) {
        release_cached_fb(fd, &g_conn_states[i]);
    }
}

static double monotonic_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static conn_state_t *get_conn_state(const char *name) {
    for (int i = 0; i < MAX_CONNS; i++) {
        if (g_conn_states[i].name[0] != '\0' && strcmp(g_conn_states[i].name, name) == 0) {
            return &g_conn_states[i];
        }
    }
    for (int i = 0; i < MAX_CONNS; i++) {
        if (g_conn_states[i].name[0] == '\0') {
            snprintf(g_conn_states[i].name, sizeof(g_conn_states[i].name), "%s", name);
            g_conn_states[i].cached_prime_fd = -1;
            return &g_conn_states[i];
        }
    }
    return NULL;
}

static void init_srgb_lut(void) {
    for (int i = 0; i < 256; i++) {
        float c = (float)i / 255.0f;
        srgb_lut[i] = (c <= 0.04045f) ? (c / 12.92f) : powf((c + 0.055f) / 1.055f, 2.4f);
    }
}

static int cmp_float(const void *a, const void *b) {
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static const char *connector_type_name(uint32_t type) {
    switch (type) {
    case DRM_MODE_CONNECTOR_VGA: return "VGA";
    case DRM_MODE_CONNECTOR_DVII: return "DVI-I";
    case DRM_MODE_CONNECTOR_DVID: return "DVI-D";
    case DRM_MODE_CONNECTOR_DVIA: return "DVI-A";
    case DRM_MODE_CONNECTOR_DisplayPort: return "DP";
    case DRM_MODE_CONNECTOR_HDMIA: return "HDMI-A";
    case DRM_MODE_CONNECTOR_HDMIB: return "HDMI-B";
    case DRM_MODE_CONNECTOR_eDP: return "eDP";
    case DRM_MODE_CONNECTOR_USB: return "USB";
    default: return "Unknown";
    }
}

static void decode_pixel(uint32_t px, uint32_t format, float *r, float *g, float *b) {
    uint8_t rv = 0, gv = 0, bv = 0;
    switch (format) {
    case DRM_FORMAT_XRGB8888:
    case DRM_FORMAT_ARGB8888:
        bv = (uint8_t)(px & 0xFF);
        gv = (uint8_t)((px >> 8) & 0xFF);
        rv = (uint8_t)((px >> 16) & 0xFF);
        break;
    case DRM_FORMAT_XBGR8888:
    case DRM_FORMAT_ABGR8888:
        rv = (uint8_t)(px & 0xFF);
        gv = (uint8_t)((px >> 8) & 0xFF);
        bv = (uint8_t)((px >> 16) & 0xFF);
        break;
    case DRM_FORMAT_XRGB2101010:
    case DRM_FORMAT_ARGB2101010:
        bv = (uint8_t)((px >> 2) & 0xFF);
        gv = (uint8_t)((px >> 12) & 0xFF);
        rv = (uint8_t)((px >> 22) & 0xFF);
        break;
    case DRM_FORMAT_XBGR2101010:
    case DRM_FORMAT_ABGR2101010:
        rv = (uint8_t)((px >> 2) & 0xFF);
        gv = (uint8_t)((px >> 12) & 0xFF);
        bv = (uint8_t)((px >> 22) & 0xFF);
        break;
    default:
        /* Fallback assume XRGB8888 */
        bv = (uint8_t)(px & 0xFF);
        gv = (uint8_t)((px >> 8) & 0xFF);
        rv = (uint8_t)((px >> 16) & 0xFF);
        break;
    }
    *r = srgb_lut[rv];
    *g = srgb_lut[gv];
    *b = srgb_lut[bv];
}

/* Map a GEM handle via i915 GTT mmap (hardware-detiles X/Y tiled buffers). */
static void *map_fb_i915(int fd, uint32_t handle, size_t map_size) {
    struct drm_i915_gem_mmap_gtt mmap_arg;
    memset(&mmap_arg, 0, sizeof(mmap_arg));
    mmap_arg.handle = handle;
    if (ioctl(fd, DRM_IOCTL_I915_GEM_MMAP_GTT, &mmap_arg) != 0) {
        return MAP_FAILED;
    }
    return mmap(NULL, map_size, PROT_READ, MAP_SHARED, fd, (off_t)mmap_arg.offset);
}

/* Map a linear GEM handle via PRIME dmabuf fd fallback. */
static void *map_fb_prime(int fd, uint32_t handle, size_t map_size, int *out_prime_fd) {
    struct drm_prime_handle prime;
    memset(&prime, 0, sizeof(prime));
    prime.handle = handle;
    prime.flags = DRM_CLOEXEC;
    if (ioctl(fd, DRM_IOCTL_PRIME_HANDLE_TO_FD, &prime) != 0) {
        return MAP_FAILED;
    }
    void *ptr = mmap(NULL, map_size, PROT_READ, MAP_SHARED, prime.fd, 0);
    if (ptr == MAP_FAILED) {
        close(prime.fd);
        return MAP_FAILED;
    }
    *out_prime_fd = prime.fd;
    return ptr;
}

static void close_gem_handle(int fd, uint32_t handle) {
    struct drm_gem_close close_arg;
    memset(&close_arg, 0, sizeof(close_arg));
    close_arg.handle = handle;
    ioctl(fd, DRM_IOCTL_GEM_CLOSE, &close_arg);
}

/* Compute linear pixel offset for linear, Intel X-tiled, or Y-tiled buffers
 * when falling back to direct linear mmap without GTT detiling. */
static inline size_t pixel_offset(uint32_t x, uint32_t y, uint32_t pitch, uint32_t offset0, uint64_t mod) {
    uint32_t byte_x = x * 4U;
    if (mod == DRM_FORMAT_MOD_LINEAR) {
        return (size_t)offset0 + (size_t)y * pitch + byte_x;
    }
    /* Intel X-tiled: 512B x 8 rows = 4KB tile */
    if (mod == I915_FORMAT_MOD_X_TILED) {
        uint32_t tiles_per_row = pitch / 512U;
        uint32_t tile_x = byte_x / 512U;
        uint32_t tile_y = y / 8U;
        uint32_t in_x = byte_x % 512U;
        uint32_t in_y = y % 8U;
        return (size_t)offset0 + ((size_t)tile_y * tiles_per_row + tile_x) * 4096U + (size_t)in_y * 512U + in_x;
    }
    /* Intel Y-tiled: 128B x 32 rows = 4KB tile, swizzled in 16B x 32 columns */
    if (mod == I915_FORMAT_MOD_Y_TILED) {
        uint32_t tiles_per_row = pitch / 128U;
        uint32_t tile_x = byte_x / 128U;
        uint32_t tile_y = y / 32U;
        uint32_t in_x = byte_x % 128U;
        uint32_t in_y = y % 32U;
        uint32_t ow_x = in_x / 16U;
        uint32_t sub_x = in_x % 16U;
        return (size_t)offset0 + ((size_t)tile_y * tiles_per_row + tile_x) * 4096U +
               (size_t)ow_x * 512U + (size_t)in_y * 16U + sub_x;
    }
    return (size_t)offset0 + (size_t)y * pitch + byte_x;
}

static int sample_crtc_fb(
    int fd,
    uint32_t fb_id,
    conn_state_t *st,
    float change_threshold,
    double heartbeat_s,
    int force_emit
) {
    const char *conn_name = st->name;

    /* Re-map only when fb_id changes */
    if (st->cached_fb_id != fb_id || st->cached_map == NULL) {
        release_cached_fb(fd, st);

        struct drm_mode_fb_cmd2 fb;
        memset(&fb, 0, sizeof(fb));
        fb.fb_id = fb_id;
        if (ioctl(fd, DRM_IOCTL_MODE_GETFB2, &fb) != 0) {
            fprintf(stderr, "warn: GETFB2(%u) for %s failed: %s (need CAP_SYS_ADMIN?)\n",
                    fb_id, conn_name, strerror(errno));
            return -1;
        }
        if (fb.handles[0] == 0) {
            fprintf(stderr, "warn: GETFB2(%u) for %s returned null handle (need CAP_SYS_ADMIN?)\n",
                    fb_id, conn_name);
            return -1;
        }

        uint32_t h = fb.height;
        uint32_t pitch = fb.pitches[0];
        uint32_t off0 = fb.offsets[0];
        uint64_t mod = (fb.flags & DRM_MODE_FB_MODIFIERS) ? fb.modifier[0] : DRM_FORMAT_MOD_LINEAR;

        /* Round height up to tile height (32 rows) so last row never runs past mapping */
        size_t padded_h = ((size_t)h + 31U) & ~31U;
        size_t map_size = (size_t)off0 + (size_t)pitch * padded_h;

        int prime_fd = -1;
        int used_gtt = 0;
        void *map = MAP_FAILED;

        if (mod == DRM_FORMAT_MOD_LINEAR) {
            map = map_fb_prime(fd, fb.handles[0], map_size, &prime_fd);
        }
        if (map == MAP_FAILED) {
            map = map_fb_i915(fd, fb.handles[0], map_size);
            if (map != MAP_FAILED) {
                used_gtt = 1;
            }
        }
        if (map == MAP_FAILED) {
            map = map_fb_prime(fd, fb.handles[0], map_size, &prime_fd);
        }
        if (map == MAP_FAILED) {
            fprintf(stderr, "warn: mmap failed for %s (mod=0x%llx): %s\n",
                    conn_name, (unsigned long long)mod, strerror(errno));
            close_gem_handle(fd, fb.handles[0]);
            return -1;
        }
        if (!drm_modifier_supported(mod, used_gtt)) {
            if (!st->mod_warned) {
                fprintf(stderr,
                        "warn: %s uses unsupported non-linear modifier 0x%llx without i915 GTT detiling; skipping\n",
                        conn_name, (unsigned long long)mod);
                st->mod_warned = 1;
            }
            if (prime_fd >= 0) {
                munmap(map, map_size);
                close(prime_fd);
            } else {
                munmap(map, map_size);
            }
            close_gem_handle(fd, fb.handles[0]);
            return -1;
        }
        st->mod_warned = 0;

        st->cached_fb_id = fb_id;
        st->cached_handle = fb.handles[0];
        st->cached_prime_fd = prime_fd;
        st->cached_map = map;
        st->cached_map_size = map_size;
        st->cached_w = fb.width;
        st->cached_h = fb.height;
        st->cached_pitch = pitch;
        st->cached_off0 = off0;
        st->cached_format = fb.pixel_format;
        st->cached_mod = mod;
        st->cached_eff_mod = used_gtt ? DRM_FORMAT_MOD_LINEAR : mod;
    }

    const uint8_t *base = (const uint8_t *)st->cached_map;
    size_t map_size = st->cached_map_size;
    uint32_t w = st->cached_w;
    uint32_t h = st->cached_h;
    uint32_t pitch = st->cached_pitch;
    uint32_t off0 = st->cached_off0;
    uint32_t format = st->cached_format;
    uint64_t mod = st->cached_mod;
    uint64_t eff_mod = st->cached_eff_mod;

    float lumas[MAX_SAMPLES];
    int n = 0;
    double sum_l = 0.0, sum_r = 0.0, sum_g = 0.0, sum_b = 0.0;

    for (int gy = 0; gy < GRID_H; gy++) {
        uint32_t y = (uint32_t)(((double)gy + 0.5) * (double)h / (double)GRID_H);
        if (y >= h) y = h - 1;
        for (int gx = 0; gx < GRID_W; gx++) {
            uint32_t x = (uint32_t)(((double)gx + 0.5) * (double)w / (double)GRID_W);
            if (x >= w) x = w - 1;
            size_t off = pixel_offset(x, y, pitch, off0, eff_mod);
            if (off + 4U > map_size) continue;
            uint32_t px;
            memcpy(&px, base + off, sizeof(px));
            float r, g, b;
            decode_pixel(px, format, &r, &g, &b);
            float y_lin = 0.2126f * r + 0.7152f * g + 0.0722f * b;
            lumas[n++] = y_lin;
            sum_l += y_lin;
            sum_r += r;
            sum_g += g;
            sum_b += b;
        }
    }

    if (n == 0) return -1;

    qsort(lumas, (size_t)n, sizeof(float), cmp_float);
    int p90_idx = (int)((n - 1) * 0.90f);
    double luma_mean = sum_l / n;
    double luma_p90 = lumas[p90_idx];
    float score = (float)(0.65 * luma_mean + 0.35 * luma_p90);

    /* Only emit when the lightmap changes significantly (>30% default), on first sample,
     * or on periodic heartbeat so the host daemon knows this monitor is still connected. */
    double now = monotonic_sec();
    int should_emit = force_emit || !st->has_value;
    if (!should_emit) {
        float diff = fabsf(score - st->last_score);
        float min_delta = st->last_score * change_threshold;
        if (min_delta < 0.03f) min_delta = 0.03f;
        if (diff >= min_delta || (heartbeat_s > 0.0 && (now - st->last_emit_at) >= heartbeat_s)) {
            should_emit = 1;
        }
    }

    if (should_emit) {
        st->has_value = 1;
        st->last_score = score;
        st->last_emit_at = now;
        printf("{\"connector\":\"%s\",\"w\":%u,\"h\":%u,\"hz\":%.1f,\"luma_mean\":%.4f,\"luma_p90\":%.4f,"
               "\"r\":%.4f,\"g\":%.4f,\"b\":%.4f,\"mod\":\"0x%llx\"}\n",
               conn_name, w, h, st->refresh_hz, luma_mean, luma_p90,
               sum_r / n, sum_g / n, sum_b / n, (unsigned long long)mod);
    }
    return 0;
}

static double mode_refresh_hz(const struct drm_mode_modeinfo *m) {
    if (m->vrefresh > 0) {
        return (double)m->vrefresh;
    }
    if (m->htotal > 0 && m->vtotal > 0 && m->clock > 0) {
        return ((double)m->clock * 1000.0) / ((double)m->htotal * (double)m->vtotal);
    }
    return 60.0;
}

static int refresh_connectors(int fd, int auto_refresh, double fixed_interval_s) {
    double now = monotonic_sec();
    for (int i = 0; i < MAX_CONNS; i++) {
        g_conn_states[i].active = 0;
    }

    struct drm_mode_card_res res;
    memset(&res, 0, sizeof(res));
    if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) != 0) {
        fprintf(stderr, "error: GETRESOURCES failed: %s\n", strerror(errno));
        return -1;
    }
    if (res.count_connectors == 0) return 0;

    uint32_t *conn_ids = calloc(res.count_connectors, sizeof(uint32_t));
    if (!conn_ids) return -1;
    res.connector_id_ptr = (uintptr_t)conn_ids;
    res.count_fbs = 0;
    res.count_crtcs = 0;
    res.count_encoders = 0;
    if (ioctl(fd, DRM_IOCTL_MODE_GETRESOURCES, &res) != 0) {
        free(conn_ids);
        return -1;
    }

    int count = 0;
    for (uint32_t i = 0; i < res.count_connectors; i++) {
        struct drm_mode_get_connector conn;
        memset(&conn, 0, sizeof(conn));
        conn.connector_id = conn_ids[i];
        if (ioctl(fd, DRM_IOCTL_MODE_GETCONNECTOR, &conn) != 0) continue;
        if (conn.connection != 1 /* DRM_MODE_CONNECTED */ || conn.encoder_id == 0) continue;

        struct drm_mode_get_encoder enc;
        memset(&enc, 0, sizeof(enc));
        enc.encoder_id = conn.encoder_id;
        if (ioctl(fd, DRM_IOCTL_MODE_GETENCODER, &enc) != 0 || enc.crtc_id == 0) continue;

        struct drm_mode_crtc crtc;
        memset(&crtc, 0, sizeof(crtc));
        crtc.crtc_id = enc.crtc_id;
        if (ioctl(fd, DRM_IOCTL_MODE_GETCRTC, &crtc) != 0 || crtc.fb_id == 0) continue;

        double hz = mode_refresh_hz(&crtc.mode);
        if (hz < 15.0) hz = 15.0;
        if (hz > 240.0) hz = 240.0;

        char name[32];
        snprintf(name, sizeof(name), "%s-%u",
                 connector_type_name(conn.connector_type), conn.connector_type_id);
        conn_state_t *st = get_conn_state(name);
        if (st != NULL) {
            int reconnected = !st->active && st->next_sample_at == 0.0;
            st->crtc_id = enc.crtc_id;
            st->active = 1;
            st->refresh_hz = hz;
            st->interval_s = auto_refresh ? (1.0 / hz) : fixed_interval_s;
            if (reconnected || st->next_sample_at < now) {
                st->next_sample_at = now;
            }
            count++;
        }
    }

    for (int i = 0; i < MAX_CONNS; i++) {
        if (!g_conn_states[i].active) {
            g_conn_states[i].next_sample_at = 0.0;
            if (g_conn_states[i].cached_fb_id != 0) {
                release_cached_fb(fd, &g_conn_states[i]);
            }
        }
    }

    free(conn_ids);
    return count;
}

static double sample_due_connectors(int fd, float change_threshold, double heartbeat_s, int force_emit) {
    double now = monotonic_sec();
    double next_due = now + 0.5;
    int emitted_any = 0;

    for (int i = 0; i < MAX_CONNS; i++) {
        conn_state_t *st = &g_conn_states[i];
        if (!st->active || st->crtc_id == 0) continue;

        if (!force_emit && now < st->next_sample_at) {
            if (st->next_sample_at < next_due) next_due = st->next_sample_at;
            continue;
        }

        struct drm_mode_crtc crtc;
        memset(&crtc, 0, sizeof(crtc));
        crtc.crtc_id = st->crtc_id;
        if (ioctl(fd, DRM_IOCTL_MODE_GETCRTC, &crtc) != 0 || crtc.fb_id == 0) {
            release_cached_fb(fd, st);
            st->next_sample_at = now + 0.5;
            if (st->next_sample_at < next_due) next_due = st->next_sample_at;
            continue;
        }

        double prev_emit = st->last_emit_at;
        if (sample_crtc_fb(fd, crtc.fb_id, st, change_threshold, heartbeat_s, force_emit) == 0) {
            if (st->last_emit_at != prev_emit) emitted_any = 1;
        }

        st->next_sample_at = now + st->interval_s;
        if (st->next_sample_at < next_due) next_due = st->next_sample_at;
    }

    if (emitted_any || force_emit) {
        fflush(stdout);
    }
    return next_due;
}

#ifndef DRM_LIGHTMAP_NO_MAIN
int main(int argc, char **argv) {
    const char *device = "auto";
    int once = 0;
    int check_only = 0;
    int auto_refresh = 0;
    double interval_s = 0.08;
    float change_threshold = 0.30f;
    double heartbeat_s = 5.0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--device") == 0 && i + 1 < argc) {
            device = argv[++i];
        } else if (strcmp(argv[i], "--check") == 0) {
            check_only = 1;
        } else if (strcmp(argv[i], "--once") == 0) {
            once = 1;
        } else if (strcmp(argv[i], "--interval") == 0 && i + 1 < argc) {
            const char *val = argv[++i];
            if (strcmp(val, "auto") == 0) {
                auto_refresh = 1;
            } else {
                auto_refresh = 0;
                interval_s = strtod(val, NULL);
                if (interval_s < 0.004) interval_s = 0.004;
            }
        } else if (strcmp(argv[i], "--change-threshold") == 0 && i + 1 < argc) {
            change_threshold = (float)strtod(argv[++i], NULL);
            if (change_threshold < 0.0f) change_threshold = 0.0f;
        } else if (strcmp(argv[i], "--heartbeat") == 0 && i + 1 < argc) {
            heartbeat_s = strtod(argv[++i], NULL);
            if (heartbeat_s < 0.0) heartbeat_s = 0.0;
        } else {
            fprintf(stderr,
                    "Usage: %s [--device auto|/dev/dri/card1] [--check] [--once] "
                    "[--interval auto|0.08] [--change-threshold 0.30] [--heartbeat 5.0]\n",
                    argv[0]);
            return 1;
        }
    }

    char chosen_path[64] = "";
    char driver_name[64] = "";
    int fd = -1;

    if (strcmp(device, "auto") == 0) {
        int saw_eacces = 0;
        fd = open_drm_device_auto(chosen_path, sizeof(chosen_path), driver_name, sizeof(driver_name), &saw_eacces);
        if (fd < 0) {
            int exit_rc = drm_auto_open_exit_code(saw_eacces);
            if (check_only) {
                if (saw_eacces) {
                    printf("unavailable device=%s reason=permission_denied\n",
                           chosen_path[0] ? chosen_path : "auto");
                } else if (chosen_path[0]) {
                    printf("unsupported device=%s driver=%s\n", chosen_path, driver_name);
                } else {
                    printf("unavailable device=auto reason=no_drm_device\n");
                }
                return exit_rc;
            }
            if (saw_eacces) {
                fprintf(stderr, "error: permission denied opening %s (waiting for seat ACL?)\n",
                        chosen_path[0] ? chosen_path : "/dev/dri/card*");
            } else if (chosen_path[0]) {
                fprintf(stderr, "error: unsupported GPU driver '%s' on %s (only i915 GTT detiling or linear buffers are supported)\n",
                        driver_name, chosen_path);
            } else {
                fprintf(stderr, "error: no /dev/dri/card* DRM device found\n");
            }
            return exit_rc;
        }
    } else {
        fd = open(device, O_RDONLY | O_CLOEXEC);
        if (fd < 0) {
            int transient = (errno == EACCES || errno == EPERM);
            if (check_only) {
                printf("unavailable device=%s reason=%s\n", device, strerror(errno));
                return transient ? 1 : 2;
            }
            fprintf(stderr, "error: cannot open %s: %s\n", device, strerror(errno));
            return 1;
        }
        snprintf(chosen_path, sizeof(chosen_path), "%s", device);
        get_drm_driver_name(fd, driver_name, sizeof(driver_name));
        if (!drm_driver_supported(driver_name)) {
            if (check_only) {
                printf("unsupported device=%s driver=%s\n", chosen_path, driver_name[0] ? driver_name : "unknown");
                close(fd);
                return 2;
            }
            fprintf(stderr, "warn: GPU driver '%s' on %s is not Intel i915; only linear scanout buffers will be read\n",
                    driver_name[0] ? driver_name : "unknown", chosen_path);
        }
    }

    if (check_only) {
        printf("supported device=%s driver=%s\n", chosen_path, driver_name);
        close(fd);
        return 0;
    }

    init_srgb_lut();

    double last_rescan = 0.0;
    for (;;) {
        double now = monotonic_sec();
        if (last_rescan == 0.0 || (now - last_rescan) >= 2.0) {
            refresh_connectors(fd, auto_refresh, interval_s);
            last_rescan = now;
        }
        double next_due = sample_due_connectors(fd, change_threshold, heartbeat_s, once);
        if (once) break;
        double sleep_s = next_due - monotonic_sec();
        if (sleep_s < 0.002) sleep_s = 0.002;
        if (sleep_s > 0.5) sleep_s = 0.5;
        struct timespec ts;
        ts.tv_sec = (time_t)sleep_s;
        ts.tv_nsec = (long)((sleep_s - (double)ts.tv_sec) * 1e9);
        nanosleep(&ts, NULL);
    }

    release_all_cached_fbs(fd);
    close(fd);
    return 0;
}
#endif /* DRM_LIGHTMAP_NO_MAIN */
