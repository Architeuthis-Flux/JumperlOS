#include "Images.h"

#include <string.h>

#if JL_USE_COMPRESSED_STARTUP_FRAMES
#include "lib/uzlib/uzlib.h"

static bool jl_inflate_raw_deflate(const uint8_t *src, size_t src_len, uint8_t wbits,
                                   uint8_t *dst, size_t dst_len) {
  uzlib_uncomp_t d;
  memset(&d, 0, sizeof(d));

  d.source = src;
  d.source_limit = src + src_len;
  d.dest_start = dst;
  d.dest = dst;
  d.dest_limit = dst + dst_len;
  d.checksum_type = UZLIB_CHKSUM_NONE;

  // No dictionary window: the whole frame inflates into one contiguous
  // buffer, so uzlib reads back-references straight out of the output
  // (its dict_ring == NULL path, which also rejects an offset that points
  // before dest_start). The 4 KB static window this used to keep bought
  // nothing; wbits only matters to the compressor.
  (void)wbits;
  uzlib_uncompress_init(&d, NULL, 0);

  int res;
  do {
    res = uzlib_uncompress(&d);
  } while (res == UZLIB_OK);

  if (res != UZLIB_DONE) {
    return false;
  }
  return (size_t)(d.dest - d.dest_start) == dst_len;
}
#endif

const uint32_t *jl_get_startup_frame(int imageIndex) {
  if (imageIndex < 0) {
    imageIndex = 0;
  } else if (imageIndex >= startupFrameLEN) {
    imageIndex = startupFrameLEN - 1;
  }

#if !JL_USE_COMPRESSED_STARTUP_FRAMES
  return startupFrameArray[imageIndex];
#else
  static_assert(sizeof(uint32_t) == 4, "startup frame expects 32-bit uint32_t");
  static uint32_t frame_buf[STARTUP_FRAME_U32_LEN];
  static int cached_index = -1;

  if (cached_index == imageIndex) {
    return frame_buf;
  }

  const DeflateBlob *blob = &startupFrameDeflateBlobs[imageIndex];
  const uint8_t *src = blob->data;
  const size_t src_len = blob->len;
  const uint8_t wbits = blob->wbits;

  const bool ok = jl_inflate_raw_deflate(src, src_len, wbits,
                                        (uint8_t *)frame_buf,
                                        (size_t)STARTUP_FRAME_U32_LEN * 4u);
  if (!ok) {
    memset(frame_buf, 0, sizeof(frame_buf));
  }

  cached_index = imageIndex;
  return frame_buf;
#endif
}

