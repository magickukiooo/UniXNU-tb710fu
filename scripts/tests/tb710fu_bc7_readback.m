// SPDX-License-Identifier: BSD-2-Clause-Patent
// Standalone macOS readback test for TB710FU NativeMetal 0053.
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

enum { Guard = 256, Border = 0xD3, Skip = 77 };
typedef struct {
    unsigned width, sourceLevels, base, viewLevels;
} Trial;

// Match the seven host mock commands. Destination slice is always 1.
static const Trial cases[] = {
    {10, 4, 0, 0}, {10, 4, 1, 2}, {10, 4, 2, 1}, {10, 1, 0, 0},
    {256, 4, 0, 0}, {256, 4, 1, 2}, {256, 4, 2, 1},
};

static void timeout(int signo) {
    (void)signo;
    static const char msg[] = "TIMEOUT BC7 readback\n";
    (void)write(STDERR_FILENO, msg, sizeof msg - 1);
    _exit(124);
}

typedef struct {
    unsigned tex, slice, level, edge, rows, rowBytes, pitch, offset;
} Plane;

static unsigned describe(Trial t, Plane p[16], unsigned *length) {
    unsigned n = 0, tail = Guard;
    for (unsigned tex = 0; tex < 2; ++tex) {
        for (unsigned slice = 0; slice < 2; ++slice) {
            for (unsigned level = 0; level < (tex ? 4u : t.sourceLevels); ++level) {
                unsigned w = t.width >> level;
                unsigned blocks = (w + 3) / 4;
                unsigned bytes = blocks * 16;
                unsigned pitch = (bytes + 255u) & ~255u;
                p[n++] = (Plane){tex, slice, level, w, blocks, bytes, pitch, tail};
                tail += pitch * blocks + Guard;
            }
        }
    }
    *length = tail;
    return n;
}

// Unique BC7 mode-6 blocks. The test compares bytes, never decoded colors.
static uint8_t sentinel(unsigned tex, unsigned slice, unsigned level, unsigned row, unsigned byte) {
    unsigned tag = tex * 8 + slice * 4 + level;
    unsigned x = byte / 16;
    switch (byte % 16) {
        case 0: return 0x40;
        case 1: return (uint8_t)(tag + 1);
        case 2: return (uint8_t)x;
        case 3: return (uint8_t)row;
        default: return (uint8_t)(tag * 53 + row * 19 + x * 23 + byte * 7);
    }
}

static int transfer(id<MTLCommandQueue> queue, id<MTLTexture> src, id<MTLTexture> dst,
                    id<MTLBuffer> buf, Plane *planes, unsigned count, BOOL upload) {
    id<MTLCommandBuffer> cmd = [queue commandBuffer];
    id<MTLBlitCommandEncoder> enc = [cmd blitCommandEncoder];
    if (!enc) return 1;
    uint8_t *data = buf.contents;
    memset(data, Border, buf.length);
    for (unsigned i = 0; i < count; ++i) {
        const Plane p = planes[i];
        id<MTLTexture> texture = p.tex ? dst : src;
        MTLSize extent = MTLSizeMake(p.edge, p.edge, 1);
        MTLOrigin zero = MTLOriginMake(0, 0, 0);
        if (upload) {
            for (unsigned y = 0; y < p.rows; ++y)
                for (unsigned x = 0; x < p.rowBytes; ++x)
                    data[p.offset + p.pitch * y + x] = sentinel(p.tex, p.slice, p.level, y, x);
            [enc copyFromBuffer:buf sourceOffset:p.offset sourceBytesPerRow:p.pitch
            sourceBytesPerImage:p.pitch * p.rows sourceSize:extent toTexture:texture
               destinationSlice:p.slice destinationLevel:p.level destinationOrigin:zero];
        } else {
            [enc copyFromTexture:texture sourceSlice:p.slice sourceLevel:p.level
                    sourceOrigin:zero sourceSize:extent toBuffer:buf destinationOffset:p.offset
          destinationBytesPerRow:p.pitch destinationBytesPerImage:p.pitch * p.rows];
        }
    }
    [enc endEncoding];
    [cmd commit];
    [cmd waitUntilCompleted];
    if (cmd.status != MTLCommandBufferStatusCompleted || cmd.error) {
        fprintf(stderr, "FAIL %s status=%lu %s\n", upload ? "upload" : "read",
                (unsigned long)cmd.status, cmd.error.description.UTF8String ?: "no error text");
        return 1;
    }
    return 0;
}

static int check(id<MTLBuffer> buf, const Plane *planes, unsigned count, int copiedLevel) {
    const char *phase = copiedLevel < 0 ? "baseline" : "after";
    const uint8_t *data = buf.contents;
    unsigned wrong = 0;
    for (unsigned i = 0; i < count; ++i) {
        const Plane p = planes[i];
        const BOOL changed = p.tex == 1 && p.slice == 1 && (int)p.level == copiedLevel;
        for (unsigned j = 0; j < Guard; ++j) {
            if (data[p.offset - Guard + j] != Border || data[p.offset + p.rows * p.pitch + j] != Border) {
                fprintf(stderr, "FAIL %s buffer guard tex=%u slice=%u mip=%u\n", phase, p.tex, p.slice, p.level);
                return 1;
            }
        }
        // Row padding is outside the logical image. Compare all complete BC blocks at the edges.
        unsigned bad = 0;
        for (unsigned y = 0; y < p.rows; ++y) {
            for (unsigned x = 0; x < p.rowBytes; ++x) {
                uint8_t want = sentinel(changed ? 0 : p.tex, changed ? 0 : p.slice, p.level, y, x);
                uint8_t got = data[p.offset + y * p.pitch + x];
                if (got != want && ++bad == 1)
                    fprintf(stderr, "FAIL %s tex=%u slice=%u mip=%u block=(%u,%u) byte=%u expected=%02x got=%02x\n",
                            phase, p.tex, p.slice, p.level, x / 16, y, x % 16, (unsigned)want, (unsigned)got);
            }
        }
        wrong += bad;
    }
    if (wrong) fprintf(stderr, "FAIL %s differing_bytes=%u\n", phase, wrong);
    return wrong != 0;
}

static int run(id<MTLDevice> dev, id<MTLCommandQueue> queue, Trial t) {
    Plane planes[16];
    unsigned len;
    unsigned n = describe(t, planes, &len);
    MTLTextureDescriptor *td = [MTLTextureDescriptor texture2DDescriptorWithPixelFormat:MTLPixelFormatBC7_RGBAUnorm
                                          width:t.width height:t.width mipmapped:YES];
    td.textureType = MTLTextureType2DArray;
    td.arrayLength = 2;
    td.storageMode = MTLStorageModePrivate;
    td.usage = MTLTextureUsageShaderRead | MTLTextureUsagePixelFormatView;
    td.mipmapLevelCount = t.sourceLevels;
    id<MTLTexture> src = [dev newTextureWithDescriptor:td];
    td.mipmapLevelCount = 4;
    id<MTLTexture> dst = [dev newTextureWithDescriptor:td];
    if (!src || !dst) { fprintf(stderr, "SKIP unable to allocate BC7 arrays\n"); return Skip; }
    id<MTLBuffer> staging = [dev newBufferWithLength:len options:MTLResourceStorageModeShared];
    if (!staging.contents || staging.length < len) return 1;
    if (transfer(queue, src, dst, staging, planes, n, YES) ||
        transfer(queue, src, dst, staging, planes, n, NO) ||
        check(staging, planes, n, -1)) return 1;
    printf("BASELINE OK planes=%u\n", n);
    id<MTLTexture> a = src, b = dst;
    if (t.viewLevels) {
        NSRange levels = NSMakeRange(t.base, t.viewLevels);
        a = [src newTextureViewWithPixelFormat:src.pixelFormat textureType:MTLTextureType2D
                                       levels:levels slices:NSMakeRange(0, 1)];
        b = [dst newTextureViewWithPixelFormat:dst.pixelFormat textureType:MTLTextureType2D
                                       levels:levels slices:NSMakeRange(1, 1)];
        if (!a || !b) { fprintf(stderr, "SKIP BC7 mip view unavailable\n"); return Skip; }
    }
    id<MTLCommandBuffer> cmd = [queue commandBuffer];
    id<MTLBlitCommandEncoder> enc = [cmd blitCommandEncoder];
    if (!enc) return 1;
    [enc copyFromTexture:a sourceSlice:0 sourceLevel:0 toTexture:b destinationSlice:(t.viewLevels ? 0 : 1)
         destinationLevel:0 sliceCount:1 levelCount:1];
    [enc endEncoding];
    [cmd commit];
    [cmd waitUntilCompleted];
    if (cmd.status != MTLCommandBufferStatusCompleted || cmd.error) {
        fprintf(stderr, "FAIL copy status=%lu %s\n", (unsigned long)cmd.status,
                cmd.error.description.UTF8String ?: "no error text");
        return 1;
    }
    if (transfer(queue, src, dst, staging, planes, n, NO)) return 1;
    return check(staging, planes, n, (int)t.base);
}

int main(int argc, char **argv) {
    const unsigned total = sizeof cases / sizeof cases[0];
    char *end = NULL;
    long only = argc == 2 ? strtol(argv[1], &end, 10) : 0;
    if (argc > 2 || (argc == 2 && (*end || only < 1 || only > (long)total))) {
        fprintf(stderr, "usage: bc7-readback [1..7]\n");
        return 2;
    }
    setvbuf(stdout, NULL, _IONBF, 0);
    signal(SIGALRM, timeout);
    alarm(30);
    @autoreleasepool {
        id<MTLDevice> dev = MTLCreateSystemDefaultDevice();
        if (!dev || ![dev respondsToSelector:@selector(supportsBCTextureCompression)] ||
            ![dev supportsBCTextureCompression]) {
            fprintf(stderr, "SKIP no Metal device with BC compression\n");
            return Skip;
        }
        printf("DEVICE %s\n", dev.name.UTF8String ?: "unknown");
        id<MTLCommandQueue> queue = [dev newCommandQueue];
        if (!queue) return 1;
        unsigned passed = 0, skipped = 0;
        for (unsigned i = 0; i < total; ++i) {
            if (only && only != (long)i + 1) continue;
            Trial t = cases[i];
            printf("CASE %u width=%u srcLevels=%u mip=%u viewLevels=%u dstSlice=1\n",
                   i + 1, t.width, t.sourceLevels, t.base, t.viewLevels);
            @autoreleasepool {
                @try {
                    int rc = run(dev, queue, t);
                    if (rc == Skip) { ++skipped; continue; }
                    if (rc) return rc;
                    printf("PASS %u\n", i + 1);
                    ++passed;
                } @catch (NSException *e) {
                    fprintf(stderr, "FAIL exception %s\n", e.description.UTF8String ?: "unknown");
                    return 1;
                }
            }
        }
        printf("SUMMARY passed=%u skipped=%u\n", passed, skipped);
        return skipped ? Skip : 0;
    }
}
