/* Unit tests for GPU driver and framebuffer modifier checks in drm_lightmap.c */
#define DRM_LIGHTMAP_NO_MAIN
#include "../host/drm_lightmap.c"

#include <assert.h>
#include <stdio.h>

int main(void) {
    /* Supported GPU driver */
    assert(drm_driver_supported("i915") == 1);

    /* Unsupported GPU drivers */
    assert(drm_driver_supported("amdgpu") == 0);
    assert(drm_driver_supported("nvidia-drm") == 0);
    assert(drm_driver_supported("nouveau") == 0);
    assert(drm_driver_supported("simpledrm") == 0);
    assert(drm_driver_supported("") == 0);
    assert(drm_driver_supported(NULL) == 0);

    /* Supported framebuffer modifiers */
    assert(drm_modifier_supported(DRM_FORMAT_MOD_LINEAR, 0) == 1);
    assert(drm_modifier_supported(DRM_FORMAT_MOD_LINEAR, 1) == 1);
    assert(drm_modifier_supported(0x100000000000001ULL, 1) == 1); /* Intel X-tiled via GTT mmap */

    /* Unsupported non-linear modifiers without i915 GTT detiling */
    assert(drm_modifier_supported(0x100000000000001ULL, 0) == 0);
    assert(drm_modifier_supported(0x200000000000001ULL, 0) == 0); /* Non-Intel tiled/DCC */

    /* Auto-open exit codes: transient EACCES/EPERM must return 1 (retry),
     * while genuinely unsupported/missing GPU must return 2 (permanent stop). */
    assert(drm_auto_open_exit_code(0) == 2);
    assert(drm_auto_open_exit_code(1) == 1);

    printf("drm_lightmap unit tests passed\n");
    return 0;
}
