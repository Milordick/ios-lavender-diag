/*
 * The Redmi Note 7's video encoder as VideoToolbox sees it: H.264 and HEVC, registered in the process this library is loaded into
 * (mediaserverd). The work is done by sweet-vided (vided.c); pictures go there as numbers of their IOSurfaces.
 *
 * The method tables are VideoToolbox's private interface for encoders, as Apple's AppleVideoEncoder.bundle fills them.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <CoreMedia/CoreMedia.h>
#include <CoreVideo/CoreVideo.h>
#include <VideoToolbox/VideoToolbox.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include "vided.h"
#define LOG "/private/var/sweet-mediaserverd-video.log"
#include "hook.h"

typedef struct opaque_encoder *Encoder;
typedef struct opaque_session *Session;
typedef struct opaque_frame *Frame;
typedef uint32_t IOSurfaceID;
extern IOSurfaceID IOSurfaceGetID(IOSurfaceRef s);

struct base_class {
	unsigned long version;
	size_t size;
	Boolean (*equal)(Encoder, Encoder);
	OSStatus (*invalidate)(Encoder);
	void (*finalize)(Encoder);
	CFStringRef (*describe)(Encoder);
	OSStatus (*copy_property)(Encoder, CFStringRef, CFAllocatorRef, void *);
	OSStatus (*set_property)(Encoder, CFStringRef, CFTypeRef);
	void *more[3];
};
struct encoder_class {
	unsigned long version;
	OSStatus (*start)(Encoder, Session, CMVideoDimensions, CFDictionaryRef);
	OSStatus (*encode)(Encoder, Frame, CVPixelBufferRef, CMTime, CMTime, CFDictionaryRef, VTEncodeInfoFlags *);
	OSStatus (*complete)(Encoder, CMTime);
	OSStatus (*copy_supported)(Encoder, CFDictionaryRef *);
	OSStatus (*set_properties)(Encoder, CFDictionaryRef);
	OSStatus (*copy_serializable)(Encoder, CFDictionaryRef *);
	OSStatus (*prepare)(Encoder);
	void *more[8];
};
struct table { const void *reserved; const struct base_class *base; const struct encoder_class *encoder; };

extern void *VTVideoEncoderGetClassID(void);
extern OSStatus CMDerivedObjectCreate(CFAllocatorRef, const struct table *, void *, Encoder *);
extern void *CMBaseObjectGetDerivedStorage(Encoder);
extern OSStatus VTRegisterVideoEncoderWithInfo(CMVideoCodecType, CFDictionaryRef, OSStatus (*)(CMVideoCodecType, CFAllocatorRef, Encoder *));
extern OSStatus VTEncoderSessionSetPixelBufferAttributes(Session, CFDictionaryRef);
extern OSStatus VTEncoderSessionCreateVideoFormatDescription(Session, CMVideoCodecType, int32_t, int32_t, CFDictionaryRef, CMVideoFormatDescriptionRef *);
extern OSStatus VTEncoderSessionEmitEncodedFrame(Session, Frame, OSStatus, VTEncodeInfoFlags, CMSampleBufferRef);

#define PENDING 64
struct pending { bool used; Frame frame; CMTime at, lasts; CVPixelBufferRef picture; };
struct state {                                          /* made zero by CMDerivedObjectCreate */
	CMVideoCodecType codec;
	int32_t w, h;
	Session session;
	CFMutableDictionaryRef set;                     /* properties */
	pthread_mutex_t lock, line;
	pthread_cond_t change;
	pthread_t reader;
	int fd;                                         /* + 1; 0 = none */
	bool reads, dead, finished;
	uint32_t next;
	struct pending in[PENDING];
	CMVideoFormatDescriptionRef format;
	uint8_t sets[1024];
	uint32_t sets_size;
};

#define SAY(f, ...) note(f "\n", ##__VA_ARGS__)

static double
number(struct state *s, CFStringRef key, double otherwise)
{
	double v = otherwise;
	const CFTypeRef n = s->set != NULL ? CFDictionaryGetValue(s->set, key) : NULL;
	if (n != NULL && CFGetTypeID(n) == CFNumberGetTypeID()) {
		(void)CFNumberGetValue(n, kCFNumberDoubleType, &v);
	}
	return v;
}

static uint32_t
bits(struct state *s)
{
	const double fps = number(s, kVTCompressionPropertyKey_ExpectedFrameRate, 30);
	double b = number(s, kVTCompressionPropertyKey_AverageBitRate, 0);
	if (b < 10000) {
		b = (double)s->w * s->h * (fps > 1 ? fps : 30) * (s->codec == kCMVideoCodecType_HEVC ? 0.13 : 0.22);
	}
	return b > 60e6 ? 60000000u : (uint32_t)b;
}

static bool
all(int fd, void *p, size_t n, bool out)
{
	for (size_t at = 0; at < n;) {
		const ssize_t k = out ? write(fd, (char *)p + at, n - at) : read(fd, (char *)p + at, n - at);
		if (k <= 0 && !(k < 0 && errno == EINTR)) {
			return false;
		}
		at += k > 0 ? (size_t)k : 0;
	}
	return true;
}

static bool
tell(struct state *s, struct vid_head h)
{
	pthread_mutex_lock(&s->line);
	const bool ok = s->fd != 0 && all(s->fd - 1, &h, sizeof(h), true);
	pthread_mutex_unlock(&s->line);
	return ok;
}

/* ---- what comes back ---- */

static void
format(struct state *s, const uint8_t *sets, uint32_t n)
{
	const uint8_t *p[8];
	size_t len[8], count = 0;
	if (n == 0 || n > sizeof(s->sets) || (s->format != NULL && n == s->sets_size && memcmp(sets, s->sets, n) == 0)) {
		return;
	}
	for (uint32_t at = 0; at + 4 < n && count < 8;) {
		const uint32_t l = (uint32_t)sets[at] << 24 | (uint32_t)sets[at + 1] << 16 | (uint32_t)sets[at + 2] << 8 | sets[at + 3];
		if (l > n - at - 4) {
			break;
		}
		p[count] = sets + at + 4;
		len[count++] = l;
		at += 4 + l;
	}
	CMVideoFormatDescriptionRef plain = NULL, d = NULL;
	OSStatus e = s->codec == kCMVideoCodecType_HEVC ? CMVideoFormatDescriptionCreateFromHEVCParameterSets(NULL, count, p, len, 4, NULL, &plain) :
	    CMVideoFormatDescriptionCreateFromH264ParameterSets(NULL, count, p, len, 4, &plain);
	if (e != 0) {
		SAY("parameter sets: %d", (int)e);
		return;
	}
	CFMutableDictionaryRef x = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const CFTypeRef atoms = CMFormatDescriptionGetExtension(plain, kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms);
	if (atoms != NULL) {
		CFDictionarySetValue(x, kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms, atoms);
	}
	const struct { CFStringRef from, to; } colour[] = {
		{ kVTCompressionPropertyKey_ColorPrimaries, kCMFormatDescriptionExtension_ColorPrimaries },
		{ kVTCompressionPropertyKey_TransferFunction, kCMFormatDescriptionExtension_TransferFunction },
		{ kVTCompressionPropertyKey_YCbCrMatrix, kCMFormatDescriptionExtension_YCbCrMatrix },
	};
	for (int i = 0; i < 3; i++) {
		const CFTypeRef v = s->set != NULL ? CFDictionaryGetValue(s->set, colour[i].from) : NULL;
		if (v != NULL) {
			CFDictionarySetValue(x, colour[i].to, v);
		}
	}
	e = VTEncoderSessionCreateVideoFormatDescription(s->session, s->codec, s->w, s->h, x, &d);
	if (e != 0) {
		SAY("format description: %d", (int)e);
		d = (CMVideoFormatDescriptionRef)CFRetain(plain);
	}
	CFRelease(x);
	CFRelease(plain);
	if (s->format != NULL) {
		CFRelease(s->format);
	}
	s->format = d;
	memcpy(s->sets, sets, n);
	s->sets_size = n;
}

static void
emit(struct state *s, struct pending q, const struct vid_head *h, const uint8_t *data)
{
	const uint32_t skip = h->v[2] <= h->size ? h->v[2] : 0, n = h->size - skip;
	CMBlockBufferRef b = NULL;
	CMSampleBufferRef out = NULL;
	OSStatus e = h->v[0] != 0 ? kVTVideoEncoderMalfunctionErr : 0;
	if (e == 0) {
		format(s, data, skip);
		e = s->format == NULL ? kVTVideoEncoderMalfunctionErr : 0;
	}
	if (e == 0) {
		e = CMBlockBufferCreateWithMemoryBlock(NULL, NULL, n, NULL, NULL, 0, n, kCMBlockBufferAssureMemoryNowFlag, &b);
	}
	if (e == 0) {
		e = CMBlockBufferReplaceDataBytes(data + skip, b, 0, n);
	}
	if (e == 0) {
		const CMSampleTimingInfo t = { q.lasts, q.at, kCMTimeInvalid };
		const size_t size = n;
		e = CMSampleBufferCreate(NULL, b, true, NULL, NULL, s->format, 1, 1, &t, 1, &size, &out);
	}
	if (e == 0) {
		const CFArrayRef a = CMSampleBufferGetSampleAttachmentsArray(out, true);
		CFMutableDictionaryRef d = a != NULL && CFArrayGetCount(a) != 0 ? (CFMutableDictionaryRef)CFArrayGetValueAtIndex(a, 0) : NULL;
		if (d != NULL) {
			if (h->v[1] == 0) {
				CFDictionarySetValue(d, kCMSampleAttachmentKey_NotSync, kCFBooleanTrue);
			}
			CFDictionarySetValue(d, kCMSampleAttachmentKey_DependsOnOthers, h->v[1] ? kCFBooleanFalse : kCFBooleanTrue);
		}
	} else {
		SAY("a picture is lost: %d", (int)e);
	}
	(void)VTEncoderSessionEmitEncodedFrame(s->session, q.frame, e, 0, out);
	if (out != NULL) {
		CFRelease(out);
	}
	if (b != NULL) {
		CFRelease(b);
	}
}

static void *
reader(void *arg)
{
	struct state *s = arg;
	struct vid_head h;
	uint8_t *data = NULL;
	uint32_t room = 0;
	pthread_setname_np("sweet-venc");
	while (all(s->fd - 1, &h, sizeof(h), false)) {
		if (h.size > room) {
			free(data);
			data = malloc(room = h.size + 65536);
		}
		if (data == NULL && h.size != 0) {
			break;
		}
		if (!all(s->fd - 1, data, h.size, false)) {
			break;
		}
		struct pending q = { 0 };
		CVPixelBufferRef done = NULL;
		pthread_mutex_lock(&s->lock);
		struct pending *p = &s->in[h.tag % PENDING];
		if (h.kind == VID_TAKEN) {
			done = p->picture;
			p->picture = NULL;
		} else if (h.kind == VID_PICTURE && p->used) {
			q = *p;
		} else if (h.kind == VID_FINISH) {
			s->finished = true;
		}
		pthread_cond_broadcast(&s->change);
		pthread_mutex_unlock(&s->lock);
		if (done != NULL) {
			CVPixelBufferRelease(done);
		}
		if (q.used) {
			emit(s, q, &h, data);
			pthread_mutex_lock(&s->lock);
			p->used = false;
			pthread_cond_broadcast(&s->change);
			pthread_mutex_unlock(&s->lock);
		}
	}
	free(data);
	pthread_mutex_lock(&s->lock);
	s->dead = true;
	pthread_cond_broadcast(&s->change);
	pthread_mutex_unlock(&s->lock);
	for (int i = 0; i < PENDING; i++) {             /* nobody waits for ever */
		struct pending *p = &s->in[i];
		if (p->used) {
			(void)VTEncoderSessionEmitEncodedFrame(s->session, p->frame, kVTVideoEncoderMalfunctionErr, 0, NULL);
			p->used = false;
		}
		CVPixelBufferRelease(p->picture);
		p->picture = NULL;
	}
	return NULL;
}

/* ---- methods ---- */

static OSStatus
prepare(Encoder me)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	if (s->fd != 0) {
		return s->dead ? kVTVideoEncoderMalfunctionErr : 0;
	}
	const double fps = number(s, kVTCompressionPropertyKey_ExpectedFrameRate, 30);
	double keys = number(s, kVTCompressionPropertyKey_MaxKeyFrameInterval, 0);
	const double sec = number(s, kVTCompressionPropertyKey_MaxKeyFrameIntervalDuration, 0), f = fps > 1 && fps <= 240 ? fps : 30;
	if (sec > 0 && (keys < 1 || sec * f < keys)) {
		keys = sec * f;
	}
	const CFTypeRef only = s->set != NULL ? CFDictionaryGetValue(s->set, kVTCompressionPropertyKey_AllowTemporalCompression) : NULL;
	keys = only == kCFBooleanFalse ? 1 : keys < 1 ? f : keys > 600 ? 600 : keys;
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = VIDED_SOCKET };
	struct vid_head h = { VID_OPEN, 0, (uint32_t)keys, { (uint32_t)s->w, (uint32_t)s->h, (uint32_t)(f + 0.5),
	    s->codec == kCMVideoCodecType_HEVC ? 5 : 4, bits(s) } };
	const int fd = socket(AF_UNIX, SOCK_STREAM, 0), one = 1;
	(void)setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
	const bool ok = fd >= 0 && connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0 && all(fd, &h, sizeof(h), true) &&
	    all(fd, &h, sizeof(h), false) && h.v[0] == 0;
	SAY("%d x %d, %.0f a second, %u kbit/s, a key picture every %.0f: %s", s->w, s->h, f, bits(s) / 1000, keys, ok ? "ok" : "no encoder");
	if (!ok) {
		if (fd >= 0) {
			close(fd);
		}
		return kVTCouldNotFindVideoEncoderErr;
	}
	s->fd = fd + 1;
	s->reads = pthread_create(&s->reader, NULL, reader, s) == 0;
	return s->reads ? 0 : kVTAllocationFailedErr;
}

static OSStatus
start(Encoder me, Session session, CMVideoDimensions d, CFDictionaryRef spec)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	(void)spec;
	if (d.width < 128 || d.height < 96 || d.width > 1920 || d.height > 1920 || d.width * d.height > 1920 * 1088 || (d.width | d.height) & 1) {
		SAY("%d x %d is too much or too little", d.width, d.height);
		return kVTCouldNotFindVideoEncoderErr;
	}
	s->session = session;
	s->w = d.width;
	s->h = d.height;
	const int formats[2] = { kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange, kCVPixelFormatType_420YpCbCr8BiPlanarFullRange }, row = 64;
	CFNumberRef v[5] = { CFNumberCreate(NULL, kCFNumberIntType, &formats[0]), CFNumberCreate(NULL, kCFNumberIntType, &formats[1]),
		CFNumberCreate(NULL, kCFNumberIntType, &d.width), CFNumberCreate(NULL, kCFNumberIntType, &d.height), CFNumberCreate(NULL, kCFNumberIntType, &row) };
	CFArrayRef list = CFArrayCreate(NULL, (const void **)v, 2, &kCFTypeArrayCallBacks);
	CFDictionaryRef none = CFDictionaryCreate(NULL, NULL, NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const void *k[] = { kCVPixelBufferPixelFormatTypeKey, kCVPixelBufferWidthKey, kCVPixelBufferHeightKey, kCVPixelBufferBytesPerRowAlignmentKey,
		kCVPixelBufferIOSurfacePropertiesKey }, *x[] = { list, v[2], v[3], v[4], none };
	CFDictionaryRef a = CFDictionaryCreate(NULL, k, x, 5, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const OSStatus e = VTEncoderSessionSetPixelBufferAttributes(session, a);
	CFRelease(a);
	CFRelease(none);
	CFRelease(list);
	for (int i = 0; i < 5; i++) {
		CFRelease(v[i]);
	}
	SAY("%s, %d x %d: %d", s->codec == kCMVideoCodecType_HEVC ? "HEVC" : "H.264", s->w, s->h, (int)e);
	return e;
}

static OSStatus
encode(Encoder me, Frame frame, CVPixelBufferRef picture, CMTime at, CMTime lasts, CFDictionaryRef options, VTEncodeInfoFlags *flags)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	const IOSurfaceRef surface = CVPixelBufferGetIOSurface(picture);
	const OSStatus e = prepare(me);
	if (e != 0 || surface == NULL) {
		return e != 0 ? e : kVTParameterErr;
	}
	const bool key = options != NULL && CFDictionaryGetValue(options, kVTEncodeFrameOptionKey_ForceKeyFrame) == kCFBooleanTrue;
	pthread_mutex_lock(&s->lock);
	const uint32_t tag = s->next++;
	struct pending *p = &s->in[tag % PENDING];
	while (!s->dead && (p->used || p->picture != NULL)) {
		pthread_cond_wait(&s->change, &s->lock);
	}
	const bool dead = s->dead;
	if (!dead) {
		*p = (struct pending){ true, frame, at, lasts, CVPixelBufferRetain(picture) };
	}
	pthread_mutex_unlock(&s->lock);
	const uint64_t us = CMTIME_IS_NUMERIC(at) ? (uint64_t)CMTimeConvertScale(at, 1000000, kCMTimeRoundingMethod_Default).value : tag * 33333ull;
	if (dead || !tell(s, (struct vid_head){ VID_PICTURE, 0, tag, { IOSurfaceGetID(surface), (uint32_t)us, (uint32_t)(us >> 32), key } })) {
		return kVTVideoEncoderMalfunctionErr;   /* a picture already noted is given back by the reader's end */
	}
	if (flags != NULL) {
		*flags = kVTEncodeInfo_Asynchronous;
	}
	return 0;
}

static OSStatus
complete(Encoder me, CMTime until)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	(void)until;
	if (s->fd == 0) {
		return 0;
	}
	pthread_mutex_lock(&s->lock);
	s->finished = false;
	pthread_mutex_unlock(&s->lock);
	if (!tell(s, (struct vid_head){ .kind = VID_FINISH })) {
		return 0;
	}
	pthread_mutex_lock(&s->lock);
	while (!s->finished && !s->dead) {
		pthread_cond_wait(&s->change, &s->lock);
	}
	pthread_mutex_unlock(&s->lock);
	return 0;
}

static OSStatus
invalidate(Encoder me)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	if (s->reads) {
		(void)complete(me, kCMTimeInvalid);
		(void)shutdown(s->fd - 1, SHUT_RDWR);
		(void)pthread_join(s->reader, NULL);
		s->reads = false;
	}
	if (s->fd != 0) {
		close(s->fd - 1);
		s->fd = 0;
		s->dead = false;
	}
	s->session = NULL;
	return 0;
}

static void
finalize(Encoder me)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	(void)invalidate(me);
	if (s->format != NULL) {
		CFRelease(s->format);
	}
	if (s->set != NULL) {
		CFRelease(s->set);
	}
}

static OSStatus
set_property(Encoder me, CFStringRef key, CFTypeRef value)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	char k[80] = "?", v[120] = "?";
	(void)CFStringGetCString(key, k, sizeof(k), kCFStringEncodingUTF8);
	CFStringRef t = value != NULL ? CFStringCreateWithFormat(NULL, NULL, CFSTR("%@"), value) : NULL;
	if (t != NULL) {
		(void)CFStringGetCString(t, v, sizeof(v), kCFStringEncodingUTF8);
		CFRelease(t);
	}
	SAY("  %s = %s", k, v);
	if (value == NULL) {
		CFDictionaryRemoveValue(s->set, key);
	} else {
		CFDictionarySetValue(s->set, key, value);
	}
	if (s->fd != 0 && CFEqual(key, kVTCompressionPropertyKey_AverageBitRate)) {
		(void)tell(s, (struct vid_head){ .kind = VID_BITS, .v = { bits(s) } });
	}
	return 0;
}

static void
set_one(const void *k, const void *v, void *me)
{
	(void)set_property(me, k, v);
}

static OSStatus
set_properties(Encoder me, CFDictionaryRef d)
{
	if (d != NULL) {
		CFDictionaryApplyFunction(d, set_one, me);
	}
	return 0;
}

static OSStatus
copy_property(Encoder me, CFStringRef key, CFAllocatorRef a, void *out)
{
	struct state *s = CMBaseObjectGetDerivedStorage(me);
	CFTypeRef v = CFDictionaryGetValue(s->set, key);
	(void)a;
	if (v != NULL) {
		CFRetain(v);
	} else if (CFEqual(key, kVTCompressionPropertyKey_NumberOfPendingFrames)) {
		int n = 0;
		for (int i = 0; i < PENDING; i++) {
			n += s->in[i].used;
		}
		v = CFNumberCreate(NULL, kCFNumberIntType, &n);
	} else if (CFEqual(key, kVTCompressionPropertyKey_PixelBufferPoolIsShared) || CFEqual(key, kVTCompressionPropertyKey_AllowFrameReordering)) {
		v = CFRetain(kCFBooleanFalse);
	} else if (CFEqual(key, CFSTR("UsingHardwareAcceleratedVideoEncoder"))) {
		v = CFRetain(kCFBooleanTrue);
	} else {
		char k[80] = "?";
		(void)CFStringGetCString(key, k, sizeof(k), kCFStringEncodingUTF8);
		SAY("  asked for %s", k);
		return kVTPropertyNotSupportedErr;
	}
	*(CFTypeRef *)out = v;
	return 0;
}

static OSStatus
copy_supported(Encoder me, CFDictionaryRef *out)
{
	const CFStringRef numbers[] = { kVTCompressionPropertyKey_AverageBitRate, kVTCompressionPropertyKey_ExpectedFrameRate,
		kVTCompressionPropertyKey_MaxKeyFrameInterval, kVTCompressionPropertyKey_MaxKeyFrameIntervalDuration, kVTCompressionPropertyKey_Quality,
		kVTCompressionPropertyKey_MaxFrameDelayCount, kVTCompressionPropertyKey_SourceFrameCount, kVTCompressionPropertyKey_ExpectedDuration,
		CFSTR("SoftMinQuantizationParameter"), CFSTR("SoftMaxQuantizationParameter"), CFSTR("Priority") },
	    booleans[] = { kVTCompressionPropertyKey_RealTime, kVTCompressionPropertyKey_AllowFrameReordering,
		kVTCompressionPropertyKey_AllowTemporalCompression, kVTCompressionPropertyKey_AllowOpenGOP },
	    others[] = { kVTCompressionPropertyKey_ProfileLevel, kVTCompressionPropertyKey_H264EntropyMode, kVTCompressionPropertyKey_ColorPrimaries,
		kVTCompressionPropertyKey_TransferFunction, kVTCompressionPropertyKey_YCbCrMatrix, kVTCompressionPropertyKey_DataRateLimits,
		kVTCompressionPropertyKey_CleanAperture, kVTCompressionPropertyKey_PixelAspectRatio },
	    known[] = { kVTCompressionPropertyKey_NumberOfPendingFrames, kVTCompressionPropertyKey_PixelBufferPoolIsShared };
	CFMutableDictionaryRef d = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const void *k[] = { kVTPropertyReadWriteStatusKey, kVTPropertyShouldBeSerializedKey, kVTPropertyTypeKey },
	    *n[] = { kVTPropertyReadWriteStatus_ReadWrite, kCFBooleanTrue, kVTPropertyType_Number },
	    *b[] = { kVTPropertyReadWriteStatus_ReadWrite, kCFBooleanTrue, kVTPropertyType_Boolean },
	    *o[] = { kVTPropertyReadWriteStatus_ReadWrite, kCFBooleanTrue }, *r[] = { kVTPropertyReadWriteStatus_ReadOnly, kCFBooleanFalse };
	const struct { const CFStringRef *keys; size_t count; const void **values; CFIndex nvalues; } groups[] = {
		{ numbers, sizeof(numbers) / 8, n, 3 }, { booleans, sizeof(booleans) / 8, b, 3 }, { others, sizeof(others) / 8, o, 2 },
		{ known, sizeof(known) / 8, r, 2 },
	};
	(void)me;
	for (int g = 0; g < 4; g++) {
		CFDictionaryRef v = CFDictionaryCreate(NULL, k, groups[g].values, groups[g].nvalues, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
		for (size_t i = 0; i < groups[g].count; i++) {
			CFDictionarySetValue(d, groups[g].keys[i], v);
		}
		CFRelease(v);
	}
	*out = d;
	return 0;
}

static const struct base_class base = { .version = 1, .size = sizeof(struct state), .invalidate = invalidate, .finalize = finalize,
	.copy_property = copy_property, .set_property = set_property };
static const struct encoder_class methods = { .version = 3, .start = start, .encode = encode, .complete = complete,
	.copy_supported = copy_supported, .set_properties = set_properties, .prepare = prepare };
static const struct table table = { NULL, &base, &methods };

static OSStatus
make(CMVideoCodecType codec, CFAllocatorRef a, Encoder *out)
{
	Encoder me = NULL;
	const OSStatus e = CMDerivedObjectCreate(a, &table, VTVideoEncoderGetClassID(), &me);
	if (e == 0) {
		struct state *s = CMBaseObjectGetDerivedStorage(me);
		s->codec = codec;
		s->set = CFDictionaryCreateMutable(NULL, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
		(void)pthread_mutex_init(&s->lock, NULL);
		(void)pthread_mutex_init(&s->line, NULL);
		(void)pthread_cond_init(&s->change, NULL);
		*out = me;
	}
	return e;
}

void
sweet_venc(void)
{
	const int rating = 1000;
	CFNumberRef r = CFNumberCreate(NULL, kCFNumberIntType, &rating);
	const void *k[] = { CFSTR("CMClassImplementationID"), CFSTR("VTRating"), CFSTR("VTIsHardwareAccelerated"), CFSTR("VTCodecName"), CFSTR("VTEncoderName") },
	    *avc[] = { CFSTR("sweet.videoencoder.avc"), r, kCFBooleanTrue, CFSTR("H.264"), CFSTR("Venus H.264") },
	    *hevc[] = { CFSTR("sweet.videoencoder.hevc"), r, kCFBooleanTrue, CFSTR("HEVC"), CFSTR("Venus HEVC") };
	CFDictionaryRef a = CFDictionaryCreate(NULL, k, avc, 5, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	CFDictionaryRef h = CFDictionaryCreate(NULL, k, hevc, 5, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
	const OSStatus e = VTRegisterVideoEncoderWithInfo(kCMVideoCodecType_H264, a, make), f = VTRegisterVideoEncoderWithInfo(kCMVideoCodecType_HEVC, h, make);
	SAY("H.264 %d, HEVC %d", (int)e, (int)f);
	CFRelease(a);
	CFRelease(h);
	CFRelease(r);
}
