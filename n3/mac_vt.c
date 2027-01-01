/* N3: synchronous, hardware-only Annex B decoder for macOS.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include "codec.h"
#include <VideoToolbox/VideoToolbox.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct av_decoder {
    int hevc, width, height, locked;
    unsigned number;
    CMVideoFormatDescriptionRef format;
    VTDecompressionSessionRef session;
    CVPixelBufferRef image;
};

static int failure(const char *operation, OSStatus status) {
    const char *why;
    switch (status) {
    case kVTCouldNotFindVideoDecoderErr: why = "no matching hardware decoder"; break;
    case kVTCouldNotCreateInstanceErr: why = "cannot instantiate decoder"; break;
    case kVTVideoDecoderNotAvailableNowErr: why = "decoder currently unavailable"; break;
    case kVTVideoDecoderUnsupportedDataFormatErr: why = "unsupported bitstream format"; break;
    case kVTVideoDecoderBadDataErr: why = "invalid compressed data"; break;
    case kVTVideoDecoderMalfunctionErr: why = "decoder malfunction"; break;
    case kVTVideoDecoderAuthorizationErr: why = "decoder access denied"; break;
    case kVTPropertyNotSupportedErr: why = "property unsupported"; break;
    default: why = "failed"; break;
    }
    fprintf(stderr, "VideoToolbox: %s: %s (status %d)\n", operation, why, (int)status);
    return -1;
}

av_decoder *av_decoder_open(int codec, int width, int height) {
    if ((codec != 0 && codec != 1) || width <= 0 || height <= 0 || (width | height) & 1) {
        fprintf(stderr, "VideoToolbox: invalid codec %d or NV12 size %dx%d\n", codec, width, height);
        return NULL;
    }
    if (!VTIsHardwareDecodeSupported(codec ? kCMVideoCodecType_HEVC : kCMVideoCodecType_H264)) {
        fprintf(stderr, "VideoToolbox: no hardware support for %s\n", codec ? "HEVC" : "H.264");
        return NULL;
    }
    av_decoder *d = calloc(1, sizeof(*d));
    if (!d) {
        perror("VideoToolbox: allocating decoder");
        return NULL;
    }
    d->hevc = codec;
    d->width = width;
    d->height = height;
    return d;
}

static void output(void *context, void *source, OSStatus status, VTDecodeInfoFlags flags,
                   CVImageBufferRef image, CMTime pts, CMTime duration) {
    (void)source;
    (void)pts;
    (void)duration;
    av_decoder *d = context;
    if (status) {
        failure("decode callback", status);
    } else if (!image || (flags & kVTDecodeInfo_FrameDropped)) {
        fprintf(stderr, "VideoToolbox: dropped frame %u (flags %#x)\n", d->number, (unsigned)flags);
    } else {
        d->image = CVPixelBufferRetain(image);
    }
}

static CFDictionaryRef attribute(CFTypeRef key, CFTypeRef value) {
    return CFDictionaryCreate(NULL, &key, &value, 1, &kCFTypeDictionaryKeyCallBacks,
                              &kCFTypeDictionaryValueCallBacks);
}

static void end_session(av_decoder *d) {
    if (d->session) {
        VTDecompressionSessionInvalidate(d->session);
        CFRelease(d->session);
        d->session = NULL;
    }
    if (d->format) {
        CFRelease(d->format);
        d->format = NULL;
    }
}

static int start_session(av_decoder *d, const uint8_t **sets, const size_t *sizes) {
    if (!sets[0] || !sets[1] || (d->hevc && !sets[2])) {
        fprintf(stderr, "VideoToolbox: first AU lacks %s\n", d->hevc ? "VPS/SPS/PPS" : "SPS/PPS");
        return -1;
    }
    OSStatus status = d->hevc ?
        CMVideoFormatDescriptionCreateFromHEVCParameterSets(NULL, 3, sets, sizes, 4, NULL, &d->format) :
        CMVideoFormatDescriptionCreateFromH264ParameterSets(NULL, 2, sets, sizes, 4, &d->format);
    if (status) return failure("creating format from parameter sets", status);

    int nv12 = kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange;
    CFNumberRef pixel = CFNumberCreate(NULL, kCFNumberIntType, &nv12);
    CFDictionaryRef attrs = pixel ? attribute(kCVPixelBufferPixelFormatTypeKey, pixel) : NULL;
    if (pixel) CFRelease(pixel);
    CFDictionaryRef spec = attribute(kVTVideoDecoderSpecification_RequireHardwareAcceleratedVideoDecoder,
                                     kCFBooleanTrue);
    VTDecompressionOutputCallbackRecord callback = { output, d };
    if (attrs && spec)
        status = VTDecompressionSessionCreate(NULL, d->format, spec, attrs, &callback, &d->session);
    else
        status = kVTAllocationFailedErr;
    if (attrs) CFRelease(attrs);
    if (spec) CFRelease(spec);
    if (status) return failure("creating hardware-only NV12 session", status);

    CFTypeRef hardware = NULL;
    status = VTSessionCopyProperty(d->session, kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder,
                                   NULL, &hardware);
    int verified = hardware == kCFBooleanTrue;
    if (hardware) CFRelease(hardware);
    if (status) return failure("querying hardware acceleration", status);
    if (!verified) {
        fprintf(stderr, "VideoToolbox: session did not confirm hardware acceleration\n");
        return -1;
    }
    return 0;
}

/* Find the 01 of either start code. Extra zero bytes belong to neither NAL. */
static const uint8_t *next_code(const uint8_t *p, const uint8_t *end) {
    if (end - p < 3) return end;
    p += 2;
    while ((p = memchr(p, 1, (size_t)(end - p)))) {
        if (!p[-1] && !p[-2]) return p;
        ++p;
    }
    return end;
}

static size_t pack(av_decoder *d, const uint8_t *data, size_t len, uint8_t *dst) {
    const uint8_t *sets[3] = { NULL };
    size_t sizes[3] = { 0 }, used = 0;
    const uint8_t *end = data + len, *code = data;
    while (code < end && !*code) ++code;
    if (code == end || code - data < 2 || *code != 1) goto invalid;
    while (code < end) {
        const uint8_t *nal = code + 1;
        code = next_code(nal, end);
        const uint8_t *stop = code;
        while (stop > nal && !stop[-1]) --stop;
        size_t n = (size_t)(stop - nal);
        if (n < (d->hevc ? 2u : 1u) || (*nal & 0x80)) goto invalid;
        int type = d->hevc ? (*nal >> 1) & 63 : *nal & 31;
        int index = type - (d->hevc ? 32 : 7);
        if (index >= 0 && index < (d->hevc ? 3 : 2)) {
            /* Later IDRs repeat the same parameter sets. Keep them out of the samples. */
            sets[index] = nal;
            sizes[index] = n;
        } else {
            uint32_t length = CFSwapInt32HostToBig((uint32_t)n);
            memcpy(dst + used, &length, 4);
            memcpy(dst + used + 4, nal, n);
            used += 4 + n;
        }
    }
    if (!used) goto invalid;
    if (!d->session && start_session(d, sets, sizes)) {
        end_session(d);
        return 0;
    }
    return used;
invalid:
    fprintf(stderr, "VideoToolbox: malformed Annex B AU at frame %u\n", d->number);
    return 0;
}

int av_decoder_submit(av_decoder *d, const unsigned char *data, size_t len, unsigned number) {
    if (d->image || !data || !len || len > 1024 * 1024) {
        fprintf(stderr, "VideoToolbox: frame %u: invalid AU size/data (%zu) or outstanding picture\n",
                number, len);
        return -1;
    }
    d->number = number;
    /* At most one extra length byte per NAL, each consuming at least four input bytes. */
    size_t capacity = len + len / 4;
    uint8_t *bytes = malloc(capacity);
    if (!bytes) {
        perror("VideoToolbox: allocating sample");
        return -1;
    }
    size_t size = pack(d, data, len, bytes);
    if (!size) {
        free(bytes);
        return -1;
    }
    CMBlockBufferRef block = NULL;
    OSStatus status = CMBlockBufferCreateWithMemoryBlock(NULL, bytes, capacity, kCFAllocatorMalloc,
                                                         NULL, 0, size, 0, &block);
    if (status) {
        free(bytes);
        return failure("creating compressed block", status);
    }
    CMSampleTimingInfo timing = { CMTimeMake(1, 60), CMTimeMake(number, 60), kCMTimeInvalid };
    CMSampleBufferRef sample = NULL;
    status = CMSampleBufferCreateReady(NULL, block, d->format, 1, 1, &timing, 1, &size, &sample);
    CFRelease(block);
    if (status) return failure("creating video sample", status);

    /* No asynchronous or temporal processing: the single callback completes before return. */
    status = VTDecompressionSessionDecodeFrame(d->session, sample, 0, NULL, NULL);
    CFRelease(sample);
    if (status) return failure("submitting video sample", status);
    return d->image ? 0 : -1;
}

int av_decoder_take(av_decoder *d, av_picture *p) {
    CVPixelBufferRef image = d->image;
    if (!image || d->locked) return 0;
    size_t w = CVPixelBufferGetWidth(image), h = CVPixelBufferGetHeight(image);
    OSType format = CVPixelBufferGetPixelFormatType(image);
    if (format != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange || CVPixelBufferGetPlaneCount(image) != 2 ||
        w != (size_t)d->width || h != (size_t)d->height) {
        fprintf(stderr, "VideoToolbox: frame %u: got %zux%zu format %#x, expected %dx%d NV12 video range\n",
                d->number, w, h, (unsigned)format, d->width, d->height);
        av_decoder_release(d);
        return -1;
    }
    CVReturn status = CVPixelBufferLockBaseAddress(image, kCVPixelBufferLock_ReadOnly);
    if (status) {
        av_decoder_release(d);
        return failure("locking pixel buffer", status);
    }
    d->locked = 1;
    size_t ys = CVPixelBufferGetBytesPerRowOfPlane(image, 0), uvs = CVPixelBufferGetBytesPerRowOfPlane(image, 1);
    const uint8_t *y = CVPixelBufferGetBaseAddressOfPlane(image, 0);
    const uint8_t *uv = CVPixelBufferGetBaseAddressOfPlane(image, 1);
    if (!y || !uv || ys < w || uvs < w || ys > INT_MAX || uvs > INT_MAX) {
        fprintf(stderr, "VideoToolbox: frame %u: invalid NV12 planes (strides %zu/%zu)\n", d->number, ys, uvs);
        av_decoder_release(d);
        return -1;
    }
    *p = (av_picture){ y, uv, (int)ys, (int)uvs, d->width, d->height, d->number };
    return 1;
}

void av_decoder_release(av_decoder *d) {
    if (!d->image) return;
    if (d->locked) {
        CVReturn status = CVPixelBufferUnlockBaseAddress(d->image, kCVPixelBufferLock_ReadOnly);
        if (status) failure("unlocking pixel buffer", status);
        d->locked = 0;
    }
    CVPixelBufferRelease(d->image);
    d->image = NULL;
}

void av_decoder_close(av_decoder *d) {
    if (!d) return;
    av_decoder_release(d);
    end_session(d);
    free(d);
}
