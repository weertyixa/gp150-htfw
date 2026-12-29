/* The two exports of Valeton Suite's minilzo_plugin.dll, over miniLZO built
   from source - so a packed image can be rebuilt where there is no Suite
   install (the MUZLO server). Same signatures as the DLL, so lzodll.py loads
   either one the same way.

   Build next to miniLZO 2.10 (minilzo.c, minilzo.h, lzoconf.h, lzodefs.h):
       gcc -O2 -shared -fPIC -o libminilzo.so minilzo.c wrap.c
*/
#include <stdlib.h>
#include "minilzo.h"

#ifdef _WIN32
#define MLZO_EXPORT __declspec(dllexport)
#else
#define MLZO_EXPORT
#endif

MLZO_EXPORT int startCompress(const void *src, size_t src_len, void *dst, size_t *dst_len)
{
    static int ready = 0;
    if (!ready) {
        if (lzo_init() != LZO_E_OK) return -1;
        ready = 1;
    }
    void *wrk = malloc(LZO1X_1_MEM_COMPRESS);
    if (!wrk) return -2;
    lzo_uint out = (lzo_uint)*dst_len;
    int r = lzo1x_1_compress((const unsigned char *)src, (lzo_uint)src_len,
                             (unsigned char *)dst, &out, wrk);
    free(wrk);
    *dst_len = (size_t)out;
    return r;
}

MLZO_EXPORT int startDeCompress(const void *src, size_t src_len, void *dst, size_t *dst_len)
{
    lzo_uint out = (lzo_uint)*dst_len;
    int r = lzo1x_decompress_safe((const unsigned char *)src, (lzo_uint)src_len,
                                  (unsigned char *)dst, &out, NULL);
    *dst_len = (size_t)out;
    return r;
}
