/*
 * sweet-vided: the video encoder of the Redmi Note 7 (Qualcomm's Venus) for iOS. Root daemon.
 *
 * The kernel (sweet_video.c, client 'swvd' of AppleH10CamIn) lends registers, memory and the calls that check and start the unit's
 * firmware; everything else is here: clocks, the way to memory, the firmware's message queues, and encoding. The firmware's files are
 * the phone's own (/private/var/sweet-venus.mdt, .b02 ... from its modem partition). Message numbers and layouts are facts of that
 * firmware's interface ("HFI" 3xx) as Linux's venus driver describes them.
 *
 * Programs give their pictures through a socket (vided.h); the encoder iOS sees is venc.c, inside mediaserverd. One encoder at a time.
 *
 * Test: a line "W H FPS PICTURES CODEC(4 or 5) KBIT" in /private/var/sweet-video-go encodes a moving pattern into /private/var/sweet-video.out.
 */
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOSurface/IOSurfaceRef.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>
#include "vided.h"

#define MMCC    0xc8c0000
#define SMMU    0xcd00000
#define VENUS   0xcc00000
#define CPU     (VENUS + 0xd2000)
#define WRAP    (VENUS + 0xe0000)
#define MEMORY  0x4000000                               /* 64 MB: enough for one encoder of 1920 x 1088 and its pictures */

/* launchd ends unknown programs at 6 MB, whatever their job says. Command 7, SET_MEMLIMIT_PROPERTIES {active, flags, inactive, flags} */
extern int memorystatus_control(uint32_t command, int32_t pid, uint32_t flags, void *buffer, size_t size);

static io_connect_t unit;
static uint8_t *memory, *queues;
static uint32_t memory_pa, memory_size, queues_pa, queues_size;
static __thread char reply[4096];

static void
say(const char *f, ...)
{
	static FILE *log;
	char t[600];
	va_list a;
	va_start(a, f);
	vsnprintf(t, sizeof(t), f, a);
	va_end(a);
	if (log == NULL) {
		log = fopen("/private/var/sweet-vided.log", "w");
	}
	if (log != NULL) {
		fprintf(log, "%10.3f %s\n", clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1e9, t);
		fflush(log);
	}
}

/* ---- the kernel's part ---- */

static const char *
command(const char *f, ...)
{
	char t[2048];
	va_list a;
	va_start(a, f);
	vsnprintf(t, sizeof(t), f, a);
	va_end(a);
	size_t n = sizeof(reply);
	const kern_return_t e = IOConnectCallStructMethod(unit, 0, t, strlen(t) + 1, reply, &n);
	if (e != 0) {
		snprintf(reply, sizeof(reply), "error %x", e);
	}
	return reply;
}

static uint32_t
rd(uint32_t pa)
{
	return (uint32_t)strtoul(command("r %x", pa), NULL, 16);
}

static void
put(char op, uint32_t n, const uint32_t *v)
{
	char t[2048];
	int at = snprintf(t, sizeof(t), "%c", op);
	for (uint32_t i = 0; i < n; i++) {
		at += snprintf(t + at, sizeof(t) - (size_t)at, " %x", v[i]);
	}
	if (strncmp(command("%s", t), "ok", 2) != 0) {
		say("%s: %s", t, reply);
	}
}
#define WR(...)  put('w', sizeof((uint32_t[]){ __VA_ARGS__ }) / 4, (uint32_t[]){ __VA_ARGS__ })
#define SET(...) put('s', sizeof((uint32_t[]){ __VA_ARGS__ }) / 4, (uint32_t[]){ __VA_ARGS__ })
#define CLR(...) put('c', sizeof((uint32_t[]){ __VA_ARGS__ }) / 4, (uint32_t[]){ __VA_ARGS__ })

static bool
until(uint32_t pa, uint32_t mask, uint32_t want, const char *what)
{
	uint32_t v = 0;
	for (int i = 0; i < 200; i++) {
		if (((v = rd(pa)) & mask) == want) {
			return true;
		}
	}
	say("%s: %08x", what, v);
	return false;
}

/* the hardware has written there, or is to read what is there */
static void
sync_memory(uint32_t off, uint32_t n)
{
	(void)IOConnectCallScalarMethod(unit, 4, (uint64_t[]){ off, n }, 2, NULL, NULL);
}

/* ---- power, clocks, the way to memory ---- */

/* the PLL is the camera's too (camd.c): whoever leaves last takes the vote back */
static void
pll(bool on)
{
	static int f = -1;
	if (f < 0) {
		f = open("/private/var/sweet-mmpll0.lock", O_RDWR | O_CREAT, 0644);
	}
	if (on) {
		(void)flock(f, LOCK_SH);
		SET(MMCC + 0x1f0, 1);                   /* our vote */
		usleep(300);                            /* its state is not read: some registers near it stop the phone */
	} else {
		if (flock(f, LOCK_EX | LOCK_NB) == 0) {
			CLR(MMCC + 0x1f0, 1);
		}
		(void)flock(f, LOCK_UN);
	}
}

static bool
branch(uint32_t off)
{
	SET(MMCC + off, 1);
	char t[24];
	snprintf(t, sizeof(t), "clock %x", off);
	return until(MMCC + off, 1u << 31, 0, t);
}

static bool
power(void)
{
	bool ok = strncmp(command("v 69786d6d 0 7a484b %x", 406000), "ok", 2) == 0;
	SET(MMCC + 0x5024, 1);                          /* the multimedia blocks' register bus; says that it is off, and works */
	CLR(MMCC + 0x1024, 1);
	ok = until(MMCC + 0x1024, 1u << 31, 1u << 31, "the unit's power") && ok;
	if (!ok) {
		return false;
	}
	pll(true);
	WR(MMCC + 0x1004, 1 << 8 | (2 * 2 - 1));        /* 808 MHz / 2 */
	SET(MMCC + 0x1000, 1);
	ok = until(MMCC + 0x1000, 1, 0, "the unit's clock") && ok;
	ok = branch(0x1028) && branch(0x1030) && branch(0x1034) && branch(0x118c) && ok;
	CLR(MMCC + 0x1040, 1);
	ok = until(MMCC + 0x1040, 1u << 31, 1u << 31, "the codec's power") && ok;
	ok = ok && branch(0x1048);
	/* its streams through the SMMU: physical addresses, by context 4 (as the camera's) */
	static const uint16_t streams[] = { 0x400, 0x401, 0x40a, 0x407, 0x40e, 0x40f, 0x408, 0x409, 0x40b, 0x40c, 0x40d, 0x410, 0x421, 0x428,
		0x429, 0x42b, 0x42c, 0x42d, 0x411, 0x431 };
	WR(SMMU + 0x1010, 0x10003, SMMU + 0x24000, 0);
	for (uint32_t i = 0; i < sizeof(streams) / 2; i++) {
		const uint32_t k = 8 + i;
		WR(SMMU + 0xc00 + 4 * k, 4, SMMU + 0x800 + 4 * k, 1u << 31 | streams[i]);
	}
	return ok;
}

/*
 * Between two encoders the unit keeps its power and its firmware, but its clocks stand still. The memory's clock is the brake for big
 * pictures: at the GPU's idle speed 1920 x 1080 comes out 20 times a second, at the full one 55 times.
 */
static bool
awake(bool on)
{
	bool ok = true;
	if (on) {
		(void)command("v 326b6c63 0 7a484b %x", 1804000);
		pll(true);
		SET(MMCC + 0x1000, 2);                  /* the clock's root runs while nothing below it does */
		ok = branch(0x1030) && branch(0x1034) && branch(0x118c) && branch(0x1028) && branch(0x1048);
		CLR(MMCC + 0x1000, 2);
	} else {
		CLR(MMCC + 0x1048, 1, MMCC + 0x1028, 1, MMCC + 0x118c, 1, MMCC + 0x1034, 1);
		pll(false);
		(void)command("v 326b6c63 0 7a484b 0");
	}
	return ok;
}

/* ---- firmware ---- */

static uint32_t
file(const char *name, uint32_t off, uint32_t most)
{
	FILE *f = fopen(name, "rb");
	const uint32_t n = f != NULL ? (uint32_t)fread(memory + off, 1, most, f) : 0;
	if (f != NULL) {
		fclose(f);
	}
	return n;
}

static bool
firmware(void)
{
	const uint32_t n = file("/private/var/sweet-venus.mdt", 0, 0x10000);
	uint8_t head[0x1000];
	if (n < 0x100 || memcmp(memory, "\177ELF", 4) != 0) {
		say("no firmware (/private/var/sweet-venus.mdt)");
		return false;
	}
	memcpy(head, memory, sizeof(head));
	if (strcmp(command("fi 0 %x", n), "ok") != 0) {
		say("the firmware's description: %s", reply);
		return false;
	}
	if (strcmp(command("fs"), "ok") != 0) {
		say("the firmware's place: %s", reply);
		return false;
	}
	uint32_t at, lowest = ~0u;
	uint16_t size, count;
	memcpy(&at, head + 28, 4);
	memcpy(&size, head + 42, 2);
	memcpy(&count, head + 44, 2);
	for (int pass = 0; pass < 2; pass++) {
		for (uint32_t i = 0; i < count && at + (i + 1) * size <= sizeof(head); i++) {
			uint32_t p[8];                  /* type, offset, virtual, physical, size in the file, in memory, flags, alignment */
			memcpy(p, head + at + i * size, sizeof(p));
			if (p[0] != 1 || (p[6] >> 24 & 7) == 2) {
				continue;
			}
			if (pass == 0) {
				lowest = p[3] < lowest ? p[3] : lowest;
				continue;
			}
			char name[64];
			snprintf(name, sizeof(name), "/private/var/sweet-venus.b%02u", i);
			if (p[4] == 0) {
				continue;
			}
			if (file(name, 0, memory_size) != p[4] || strcmp(command("fw %x 0 %x", p[3] - lowest, p[4]), "ok") != 0) {
				say("%s: %s", name, reply);
				return false;
			}
		}
	}
	if (strcmp(command("fa"), "ok") != 0) {
		say("starting the firmware: %s", reply);
		return false;
	}
	say("ranges of protected content: %s", command("fp"));
	return true;
}

/* ---- the queues: commands, messages, the firmware's own log ---- */

#define ROOM 0x20000
struct queue { uint32_t status, start, type, size, packet, dropped, rx_mark, tx_mark, rx_wanted, tx_wanted, rx_state, tx_state, rd, wr; };
static volatile struct queue *heads;

static void
barrier(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
set_queues(void)
{
	volatile uint32_t *t = (volatile uint32_t *)queues;
	for (uint32_t i = 0; i < 0x4000 / 4; i++) {
		t[i] = 0;
	}
	heads = (volatile struct queue *)(t + 6);
	t[1] = 6 * 4 + 3 * sizeof(struct queue);
	t[2] = 6 * 4;
	t[3] = sizeof(struct queue);
	t[4] = t[5] = 3;
	for (uint32_t i = 0; i < 3; i++) {
		heads[i].status = 1;
		heads[i].start = queues_pa + 0x4000 + i * ROOM;
		heads[i].type = 0x1010000 | i;
		heads[i].size = ROOM / 4;
		heads[i].rx_mark = heads[i].tx_mark = 1;
		heads[i].rx_wanted = i != 2;
	}
	t[0x3000 / 4] = 0x1000;                         /* where a crash leaves its text */
	barrier();
}

static bool
order(const uint32_t *p)
{
	static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;        /* pictures come and go on two threads */
	pthread_mutex_lock(&lock);
	volatile struct queue *q = &heads[0];
	volatile uint32_t *d = (volatile uint32_t *)(queues + 0x4000);
	const uint32_t n = p[0] / 4, rd_ = q->rd, wr = q->wr, left = wr >= rd_ ? ROOM / 4 - (wr - rd_) : rd_ - wr;
	if (left <= n) {
		pthread_mutex_unlock(&lock);
		say("no room for a command");
		return false;
	}
	for (uint32_t i = 0; i < n; i++) {
		d[(wr + i) % (ROOM / 4)] = p[i];
	}
	barrier();
	q->wr = (wr + n) % (ROOM / 4);
	barrier();
	if (q->rx_wanted) {
		WR(VENUS + 0xdf018, 1 << 15);
	}
	pthread_mutex_unlock(&lock);
	return true;
}

/* the next packet of queue 1 or 2, 0 if there is none */
static uint32_t
receive(uint32_t which, uint32_t *p, uint32_t most)
{
	volatile struct queue *q = &heads[which];
	volatile uint32_t *d = (volatile uint32_t *)(queues + 0x4000 + which * ROOM);
	const uint32_t rd_ = q->rd, wr = q->wr;
	if (rd_ == wr) {
		q->rx_wanted = which == 1;
		barrier();
		return 0;
	}
	barrier();
	const uint32_t n = d[rd_] / 4;
	if (n < 2 || n > ROOM / 4) {
		say("queue %u is broken", which);
		q->rd = wr;
		return 0;
	}
	for (uint32_t i = 0; i < n && i < most; i++) {
		p[i] = d[(rd_ + i) % (ROOM / 4)];
	}
	barrier();
	q->rd = (rd_ + n) % (ROOM / 4);
	q->rx_wanted = 0;
	barrier();
	if (q->tx_wanted) {
		WR(VENUS + 0xdf018, 1 << 15);
	}
	return n;
}

static void
firmware_log(void)
{
	uint32_t p[512];
	for (uint32_t n; (n = receive(2, p, 511)) != 0;) {
		p[n < 511 ? n : 511] = 0;
		if (p[1] == 0x20004) {                  /* size, kind, message type, text length, time (2) */
			char *t = (char *)(p + 6);
			t += strspn(t, "\r\n ");
			t[strcspn(t, "\r\n")] = 0;
			say("  firmware (%x): %s", p[2], t);
		}
	}
}

/* waits for the next message */
static uint32_t
message(uint32_t *p, uint32_t most, uint32_t ms)
{
	uint32_t n = receive(1, p, most);
	for (uint32_t t = 0; n == 0 && t <= ms;) {
		uint64_t in[3] = { WRAP + 0xc, 0x1c, 20 }, out[2] = { 0 };
		uint32_t k = 2;
		if (IOConnectCallScalarMethod(unit, 3, in, 3, out, &k) == 0) {
			WR(CPU + 0x1c, 1, WRAP + 0x14, (uint32_t)out[0]);
			t++;
		} else {
			t += 20;
		}
		n = receive(1, p, most);
	}
	firmware_log();
	return n;
}

/* ---- the unit ---- */

static bool
expect(uint32_t kind, uint32_t *p, uint32_t most, uint32_t ms, const char *what)
{
	for (uint32_t n; (n = message(p, most, ms)) != 0;) {
		if (p[1] == kind) {
			return true;
		}
		say("%s: meanwhile message %x (%u words) %08x %08x %08x %08x", what, p[1], n, p[2], p[3], p[4], p[5]);
		if (p[1] == 0x21001 && p[3] == 1) {
			break;
		}
	}
	volatile char *crash = (volatile char *)queues + 0x3004;
	char t[200];
	for (uint32_t i = 0; i < sizeof(t); i++) {
		t[i] = crash[i];
	}
	t[199] = 0;
	say("%s: no answer; state %08x, crash text \"%s\"", what, rd(CPU + 0x4c), t);
	return false;
}

static bool
start(void)
{
	uint32_t p[512];
	if (!power()) {
		return false;
	}
	say("unit's version %08x", rd(WRAP));
	if (!firmware()) {
		return false;
	}
	WR(VENUS + 0x80010, 0x1f001f, VENUS + 0x80018, 0x156, VENUS + 0x8001c, 0x156);
	set_queues();
	WR(CPU + 0x64, queues_pa & ~0xfffffu, CPU + 0x68, 0x100000, CPU + 0x54, queues_pa, CPU + 0x50, 1, CPU + 0x5c, queues_pa + 0x3000);
	WR(WRAP + 0x10, 8);
	WR(CPU + 0x48, 1);
	uint32_t v = 0;
	for (int i = 0; i < 200 && v == 0; i++) {
		usleep(1000);
		v = rd(CPU + 0x4c);
	}
	say("the firmware's state: %08x", v);
	if ((v & 0xff) != 1) {
		return false;
	}
	(void)order((uint32_t[]){ 12, 0x10001, 1 });
	(void)order((uint32_t[]){ 24, 0x10005, 1, 1, 0x18, 1 });         /* its log: errors */
	(void)order((uint32_t[]){ 20, 0x10005, 1, 5, 0 });               /* does not turn itself off */
	if (!expect(0x20001, p, 512, 1000, "start")) {
		return false;
	}
	say("the firmware runs: error %x, %u properties", p[2], p[3]);
	return p[2] == 0;
}

/* ---- an encoder ---- */

#define SESSION 0x5eb1
enum { IN = 1, OUT = 2, INS = 6, OUTS = 6 };
struct setup { uint32_t w, h, fps, codec, bits, idr; };         /* codec: 4 H.264, 5 HEVC; bits a second; pictures between key pictures */
static struct { uint32_t w, h, stride, rows, codec, nin, nout, in[INS], out[OUTS], in_size, out_size; bool busy[INS]; } enc;
static uint32_t used;                                           /* of the memory */

static uint32_t
room(uint32_t n)
{
	const uint32_t at = used;
	n = (n + 0xffff) & ~0xffffu;
	if (n > memory_size - used) {
		say("the memory is full (%u more)", n);
		return ~0u;
	}
	used += n;
	return at;
}

static void
property(uint32_t what, uint32_t n, const uint32_t *v)
{
	uint32_t p[24] = { (5 + n) * 4, 0x11001, SESSION, 1, what };
	memcpy(p + 5, v, n * 4);
	(void)order(p);
}
#define PROPERTY(what, ...) property(what, sizeof((uint32_t[]){ __VA_ARGS__ }) / 4, (uint32_t[]){ __VA_ARGS__ })

static bool
session_command(uint32_t kind, uint32_t answer, const char *what)
{
	uint32_t p[256];
	(void)order((uint32_t[]){ 12, kind, SESSION });
	if (!expect(answer, p, 256, 1000, what)) {
		return false;
	}
	if (p[3] != 0) {
		say("%s: error %x", what, p[3]);
	}
	return p[3] == 0;
}

/* what the encoder wants: {type, size, region, hold, least, number, contiguous, alignment} each */
static uint32_t
wants(uint32_t *w, uint32_t most)
{
	uint32_t p[256];
	(void)order((uint32_t[]){ 20, 0x211009, SESSION, 1, 0x202001 });
	if (!expect(0x221009, p, 256, 1000, "buffers wanted") || p[0] < 20) {
		return 0;
	}
	const uint32_t n = (p[0] - 20) / 32;
	memcpy(w, p + 5, (n < most ? n : most) * 32);
	return n < most ? n : most;
}

static bool
give_output(uint32_t i)
{
	return order((uint32_t[]){ 44, 0x211005, SESSION, 0, 0, enc.out_size, 0, i, memory_pa + enc.out[i], 0, 0 });
}

static bool
encoder_open(const struct setup *s)
{
	uint32_t p[256], w[16][8];
	used = 0;
	memset(&enc, 0, sizeof(enc));
	enc.w = s->w;
	enc.h = s->h;
	enc.codec = s->codec;
	enc.stride = (s->w + 127) & ~127u;
	enc.rows = (s->h + 31) & ~31u;
	const uint32_t half = (((s->h + 1) / 2) + 15) & ~15u;
	(void)order((uint32_t[]){ 20, 0x10007, SESSION, 1, s->codec == 5 ? 0x2000 : 2 });
	if (!expect(0x20006, p, 256, 1000, "session") || p[3] != 0) {
		say("session: error %x", p[3]);
		return false;
	}
	PROPERTY(0x1002, IN, 2, enc.stride, enc.rows, enc.stride, half);
	PROPERTY(0x1001, IN, s->w, s->h);
	PROPERTY(0x1001, OUT, s->w, s->h);
	PROPERTY(0x1003, IN, 2);                                /* NV12 */
	PROPERTY(0x2001, OUT, s->fps << 16);
	if (s->codec == 5) {
		PROPERTY(0x1005, 1, 0x80);                      /* main, level 5 */
	} else {
		PROPERTY(0x1005, 4, 0x2000);                    /* high, level 4.2 */
		PROPERTY(0x2005002, 2, 1);                      /* CABAC */
		PROPERTY(0x2005003, 3, 0, 0);
		PROPERTY(0x2005025, 1);
	}
	PROPERTY(0x2006003, s->idr - 1, 0);                     /* key pictures; no B pictures */
	PROPERTY(0x2006002, 1);
	PROPERTY(0x2005004, 0x1000003);                         /* variable bit rate; ...2 would leave pictures out */
	PROPERTY(0x2006001, s->bits, 0);
	PROPERTY(0x2006007, s->bits * 2, 0);
	PROPERTY(0x2005008, 10 * 0x10101, 48 * 0x10101, 0);     /* how coarse: one byte for each of I, P, B */
	PROPERTY(0x2006008, 1);                                 /* parameters before each key picture */
	uint32_t n = wants(&w[0][0], 16);
	for (uint32_t i = 0; i < n; i++) {
		say("  wants type %x: %u bytes, least %u, %u of them, alignment %x", w[i][0], w[i][1], w[i][4], w[i][5], w[i][7]);
		enc.nin = w[i][0] == IN ? w[i][5] : enc.nin;
		enc.nout = w[i][0] == OUT ? w[i][5] : enc.nout;
	}
	if (enc.nin == 0 || enc.nout == 0) {
		return false;
	}
	enc.nin = enc.nin > 4 ? enc.nin : 4;                    /* one more is drawn or copied while the unit works */
	enc.nout = enc.nout > 4 ? enc.nout : 4;
	enc.nin = enc.nin > INS ? INS : enc.nin;
	enc.nout = enc.nout > OUTS ? OUTS : enc.nout;
	PROPERTY(0x201001, IN, enc.nin);
	PROPERTY(0x201001, OUT, enc.nout);
	n = wants(&w[0][0], 16);
	for (uint32_t i = 0; i < n; i++) {
		for (uint32_t k = 0; k < w[i][5] && w[i][1] != 0; k++) {
			if ((w[i][0] == IN && k >= enc.nin) || (w[i][0] == OUT && k >= enc.nout)) {
				break;
			}
			if (w[i][0] == 0x1000002 || w[i][0] == 0x1000003 || w[i][0] == 0x1000004) {     /* extra data: not used */
				break;
			}
			const uint32_t at = room(w[i][1]);
			if (at == ~0u) {
				return false;
			}
			if (w[i][0] == IN) {
				enc.in[k] = at;
				enc.in_size = w[i][1];
			} else if (w[i][0] == OUT) {
				enc.out[k] = at;
				enc.out_size = w[i][1];
				(void)order((uint32_t[]){ 40, 0x11002, SESSION, OUT, w[i][1], 0, w[i][1], 1, memory_pa + at, 0 });
			} else {
				(void)order((uint32_t[]){ 36, 0x11002, SESSION, w[i][0], w[i][1], 0, w[i][1], 1, memory_pa + at });
			}
		}
	}
	say("  %u KB of memory; %u pictures of %u bytes, %u outputs of %u", used / 1024, enc.nin, enc.in_size, enc.nout, enc.out_size);
	if (enc.in_size < enc.stride * (enc.rows + half)) {
		say("pictures are too small");
		return false;
	}
	if (!session_command(0x211001, 0x221001, "loading") || !session_command(0x211002, 0x221002, "starting")) {
		return false;
	}
	for (uint32_t i = 0; i < enc.nout; i++) {
		(void)give_output(i);
	}
	return true;
}

static void
encoder_close(void)
{
	(void)session_command(0x211003, 0x221003, "stopping");
	(void)session_command(0x21100c, 0x22100a, "releasing");
	(void)session_command(0x10008, 0x20007, "ending");
}

static bool
give_input(uint32_t i, uint64_t us)
{
	sync_memory(enc.in[i], enc.in_size);
	enc.busy[i] = true;
	return order((uint32_t[]){ 64, 0x211004, SESSION, 0, (uint32_t)(us >> 32), (uint32_t)us, 0, 0, 0, enc.in_size, enc.in_size, 0, i,
	    memory_pa + enc.in[i], 0, 0 });
}

/* ---- test ---- */

static void
pattern(uint8_t *y, uint32_t w, uint32_t h, uint32_t stride, uint32_t rows, uint32_t t)
{
	uint8_t *c = y + stride * rows;
	for (uint32_t j = 0; j < h; j++) {
		for (uint32_t i = 0; i < w; i++) {
			const uint32_t dx = i - (t * 8) % w, dy = j - h / 3;
			y[j * stride + i] = dx < 96 && dy < 96 ? 235 : (uint8_t)(16 + (i * 200 / w + (j & 64 ? 20 : 0)));
		}
	}
	for (uint32_t j = 0; j < h / 2; j++) {
		for (uint32_t i = 0; i < w / 2; i++) {
			c[j * stride + 2 * i] = (uint8_t)(64 + 128 * i / (w / 2));
			c[j * stride + 2 * i + 1] = (uint8_t)(64 + 128 * j / (h / 2));
		}
	}
}

static void
test(const struct setup *s, uint32_t pictures)
{
	uint32_t p[256], given = 0, got = 0;
	uint64_t bytes = 0;
	if (!encoder_open(s)) {
		return;
	}
	FILE *f = fopen("/private/var/sweet-video.out", "wb");
	const bool fast = pictures >= 1000;                     /* the pictures are drawn once: for the unit's speed */
	for (uint32_t i = 0; i < enc.nin; i++) {
		pattern(memory + enc.in[i], s->w, s->h, enc.stride, enc.rows, i);
	}
	const uint64_t t0 = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
	while (got < pictures) {
		for (uint32_t i = 0; i < enc.nin && given < pictures; i++) {
			if (!enc.busy[i]) {
				if (!fast && given >= enc.nin) {
					pattern(memory + enc.in[i], s->w, s->h, enc.stride, enc.rows, given);
				}
				(void)give_input(i, (uint64_t)given * 1000000 / s->fps);
				given++;
			}
		}
		if (message(p, 256, 1000) == 0) {
			(void)expect(0, p, 256, 0, "a picture");
			break;
		}
		if (p[1] == 0x221007) {                 /* {error, offset, length, tag, address} */
			if (p[3] != 0) {
				say("a picture in: error %x", p[3]);
			}
			if (p[6] < enc.nin) {
				enc.busy[p[6]] = false;
			}
		} else if (p[1] == 0x221008) {          /* {time 2, error, flags, mark 2, statistics, offset, room, length, tags 2, kind, address} */
			const uint32_t i = p[14], n = p[12], off = p[10];
			if (got < 4 || p[5] != 0) {
				say("a picture out: error %x, flags %x, %u bytes at %u, kind %x, buffer %u", p[5], p[6], n, off, p[15], i);
			}
			if (i < enc.nout && n <= enc.out_size && off <= enc.out_size - n) {
				sync_memory(enc.out[i], (off + n + 0x3fff) & ~0x3fffu);
				if (f != NULL) {
					fwrite(memory + enc.out[i] + off, 1, n, f);
				}
				bytes += n;
				got += (p[6] & 0x80) == 0 && n != 0;       /* not the parameters alone */
				(void)give_output(i);
			}
		} else {
			say("message %x: %08x %08x %08x", p[1], p[3], p[4], p[5]);
			if (p[1] == 0x21001 && (p[3] == 1 || p[3] == 2)) {
				break;
			}
		}
	}
	const double ms = (clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - t0) / 1e6;
	say("%u of %u pictures of %u x %u, %llu bytes, %.0f ms: %.1f a second", got, pictures, s->w, s->h, bytes, ms, got * 1000 / ms);
	if (f != NULL) {
		fclose(f);
	}
	encoder_close();
}

/* ---- programs ---- */

static bool runs;                                       /* the firmware */
static pthread_mutex_t one = PTHREAD_MUTEX_INITIALIZER; /* encoder at a time */
static struct {
	int fd;
	pthread_mutex_t lock, line;                     /* of what follows; of the socket */
	pthread_cond_t change;
	uint32_t given, out;                            /* pictures */
	struct { uint64_t us; uint32_t tag; } in[16];   /* the time finds the tag again */
	bool over;                                      /* the unit does not go on */
} job = { .fd = -1, .lock = PTHREAD_MUTEX_INITIALIZER, .line = PTHREAD_MUTEX_INITIALIZER, .change = PTHREAD_COND_INITIALIZER };

/* the unit's state, for one program; keeps the mutex until idle() */
static bool
ready(void)
{
	for (int i = 0; pthread_mutex_trylock(&one) != 0; i++) {
		if (i == 300) {
			say("another program encodes");
			return false;
		}
		usleep(10000);
	}
	static bool once;
	if (!runs && once) {
		say("the firmware is started again: %s", command("fx"));
	}
	once = true;
	if (runs ? awake(true) : (runs = start() && awake(true))) {
		return true;
	}
	pthread_mutex_unlock(&one);
	return false;
}

static void
idle(void)
{
	(void)awake(false);
	pthread_mutex_unlock(&one);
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

static void
answer(struct vid_head h, const void *data)
{
	pthread_mutex_lock(&job.line);
	if (all(job.fd, &h, sizeof(h), true) && h.size != 0) {
		(void)all(job.fd, (void *)(uintptr_t)data, h.size, true);
	}
	pthread_mutex_unlock(&job.line);
}

/*
 * The unit puts 00 00 01 before each of its units; iOS wants lengths, and the parameter sets by themselves. Returns the bytes in TO,
 * the first *SETS of them are parameter sets.
 */
static uint32_t
units(const uint8_t *p, uint32_t n, uint8_t *to, uint32_t *sets)
{
	uint32_t at = 0;
	*sets = 0;
	for (int pass = 0; pass < 2; pass++) {
		uint32_t i = 0, from = ~0u;
		for (;; i++) {
			const bool end = i + 3 > n, mark = !end && p[i] == 0 && p[i + 1] == 0 && p[i + 2] == 1;
			if (!end && !mark) {
				continue;
			}
			uint32_t to_ = end ? n : i;
			while (from != ~0u && to_ > from && p[to_ - 1] == 0) {
				to_--;
			}
			if (from != ~0u && to_ > from) {
				const uint32_t len = to_ - from, k = enc.codec == 5 ? p[from] >> 1 & 63 : p[from] & 31;
				const bool set = enc.codec == 5 ? k >= 32 && k <= 34 : k == 7 || k == 8, skip = k == (enc.codec == 5 ? 35 : 9);
				if (set == (pass == 0) && !skip) {
					const uint8_t l[4] = { (uint8_t)(len >> 24), (uint8_t)(len >> 16), (uint8_t)(len >> 8), (uint8_t)len };
					memcpy(to + at, l, 4);
					memcpy(to + at + 4, p + from, len);
					at += 4 + len;
				}
			}
			if (end) {
				break;
			}
			from = i + 3;
			i += 2;
		}
		*sets = pass == 0 ? at : *sets;
	}
	return at;
}

/* what the unit says, while there is an encoder */
static void *
listener(void *arg)
{
	uint32_t p[256], late = 0, kept = 0;
	uint8_t *to = malloc(enc.out_size + 0x10000), sets[1024];
	(void)arg;
	for (;;) {
		pthread_mutex_lock(&job.lock);
		const bool stop = job.over || (job.fd < 0 && job.given == job.out);
		const uint32_t waiting = job.given - job.out;
		pthread_mutex_unlock(&job.lock);
		if (stop) {
			break;
		}
		if (message(p, 256, 20) == 0) {
			if (waiting != 0 && ++late > 100) {
				say("no answer for 2 seconds, state %08x; %u pictures did not come out", rd(CPU + 0x4c), waiting);
				runs = false;
				break;
			}
			continue;
		}
		late = 0;
		if (p[1] == 0x221007) {
			static uint32_t told;
			if (told++ < 6 || p[3] != 0) {
				say("  in: error %x, %x %x %x", p[3], p[4], p[5], p[6]);
			}
			pthread_mutex_lock(&job.lock);
			if (p[6] < enc.nin) {
				enc.busy[p[6]] = false;
			}
			pthread_cond_broadcast(&job.change);
			pthread_mutex_unlock(&job.lock);
		} else if (p[1] == 0x221008) {
			const uint32_t i = p[14], n = p[12], off = p[10];
			if (i >= enc.nout || n > enc.out_size || off > enc.out_size - n) {
				continue;
			}
			uint32_t k = 0, len = 0;
			if (n != 0) {
				sync_memory(enc.out[i], (off + n + 0x3fff) & ~0x3fffu);
				len = units(memory + enc.out[i] + off, n, to + kept, &k);
			}
			static uint32_t told;
			if (told++ < 6) {
				const uint8_t *b = memory + enc.out[i] + off;
				say("  out: %u bytes at %u, flags %x, error %x, kind %x, time %u, %u + %u; %02x%02x%02x%02x%02x", n, off, p[6], p[5], p[15], p[4], k,
				    len, b[0], b[1], b[2], b[3], b[4]);
			}
			const uint64_t us = (uint64_t)p[3] << 32 | p[4];
			uint32_t mark = ~0u;
			pthread_mutex_lock(&job.lock);
			for (uint32_t j = 0; j < 16; j++) {
				mark = job.in[j].us == us ? job.in[j].tag : mark;
			}
			pthread_mutex_unlock(&job.lock);
			if (kept != 0) {
				memcpy(to, sets, kept);
			}
			(void)give_output(i);
			if (n != 0 && k == len && p[5] == 0) {  /* parameter sets alone: they go with the next picture */
				kept = len <= sizeof(sets) ? len : 0;
				memcpy(sets, to, kept);
				continue;
			}
			answer((struct vid_head){ VID_PICTURE, kept + len, mark, { p[5] | (len == 0), kept + k != 0, kept + k } }, to);
			kept = 0;
			pthread_mutex_lock(&job.lock);
			job.out++;
			pthread_cond_broadcast(&job.change);
			pthread_mutex_unlock(&job.lock);
		} else if (p[1] == 0x21001) {
			say("event %x: %08x %08x", p[3], p[4], p[5]);
			if (p[3] == 1 || p[3] == 2) {
				runs = false;
				break;
			}
		}
	}
	free(to);
	pthread_mutex_lock(&job.lock);
	job.over = true;
	if (job.fd >= 0) {
		(void)shutdown(job.fd, SHUT_RDWR);      /* the program sees the end */
	}
	pthread_cond_broadcast(&job.change);
	pthread_mutex_unlock(&job.lock);
	return NULL;
}

/* 420v or 420f into input I; the unit writes nothing about the range, so everybody takes it for 420v */
static bool
copy(uint32_t id, uint32_t i)
{
	IOSurfaceRef s = IOSurfaceLookup(id);
	const uint32_t f = s != NULL ? IOSurfaceGetPixelFormat(s) : 0;
	if ((f != '420v' && f != '420f') || IOSurfaceGetWidth(s) < enc.w || IOSurfaceGetHeight(s) < enc.h) {
		say("surface %u: format %08x, %zu x %zu", id, f, s ? IOSurfaceGetWidth(s) : 0, s ? IOSurfaceGetHeight(s) : 0);
		if (s != NULL) {
			CFRelease(s);
		}
		return false;
	}
	(void)IOSurfaceLock(s, kIOSurfaceLockReadOnly, NULL);
	uint8_t *to = memory + enc.in[i];
	for (uint32_t plane = 0; plane < 2; plane++) {
		const uint8_t *from = IOSurfaceGetBaseAddressOfPlane(s, plane);
		const size_t row = IOSurfaceGetBytesPerRowOfPlane(s, plane);
		const uint32_t w = enc.w, m = plane == 0 ? 220 : 225;
		for (uint32_t y = 0; y < enc.h >> plane; y++) {
			uint8_t *restrict d = to + (size_t)y * enc.stride;
			const uint8_t *restrict q = from + y * row;
			if (f == '420v') {
				memcpy(d, q, w);
				continue;
			}
			for (uint32_t x = 0; x < w; x++) {
				d[x] = (uint8_t)(16 + (q[x] * m >> 8));
			}
		}
		to += enc.stride * enc.rows;
	}
	(void)IOSurfaceUnlock(s, kIOSurfaceLockReadOnly, NULL);
	CFRelease(s);
	return true;
}

static void *
program(void *arg)
{
	const int fd = (int)(intptr_t)arg;
	struct vid_head h;
	if (!all(fd, &h, sizeof(h), false) || h.kind != VID_OPEN || h.size != 0) {
		close(fd);
		return NULL;
	}
	const struct setup s = { h.v[0], h.v[1], h.v[2] ? h.v[2] : 30, h.v[3], h.v[4], h.tag ? h.tag : 30 };
	const bool fits = s.w >= 128 && s.h >= 96 && s.w <= 1920 && s.h <= 1920 && s.w * s.h <= 1920 * 1088 && !(s.w & 1) && !(s.h & 1) &&
	    (s.codec == 4 || s.codec == 5);
	if (!fits || !ready()) {
		say("%u x %u, codec %u: not possible", s.w, s.h, s.codec);
		h.v[0] = 1;
		(void)all(fd, &h, sizeof(h), true);
		close(fd);
		return NULL;
	}
	const bool open = encoder_open(&s);
	say("%s: %u x %u, %u a second, %u kbit/s, a key picture every %u: %s", s.codec == 5 ? "HEVC" : "H.264", s.w, s.h, s.fps, s.bits / 1000,
	    s.idr, open ? "ok" : "failed");
	job.fd = fd;
	job.given = job.out = 0;
	memset(job.in, 0xff, sizeof(job.in));
	job.over = !open;
	h.v[0] = !open;
	answer(h, NULL);
	pthread_t t;
	if (!open || pthread_create(&t, NULL, listener, NULL) != 0) {
		job.fd = -1;
		close(fd);
		if (runs) {
			encoder_close();
		}
		idle();
		return NULL;
	}
	const uint64_t t0 = clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
	while (all(fd, &h, sizeof(h), false) && h.size == 0) {
		if (h.kind == VID_BITS) {
			PROPERTY(0x2006001, h.v[0], 0);
		} else if (h.kind == VID_FINISH) {
			pthread_mutex_lock(&job.lock);
			while (!job.over && job.out != job.given) {
				pthread_cond_wait(&job.change, &job.lock);
			}
			pthread_mutex_unlock(&job.lock);
			answer(h, NULL);
		} else if (h.kind == VID_PICTURE) {
			uint32_t i = 0;
			pthread_mutex_lock(&job.lock);
			for (;; i = 0) {
				while (i < enc.nin && enc.busy[i]) {
					i++;
				}
				if (job.over || i < enc.nin) {
					break;
				}
				pthread_cond_wait(&job.change, &job.lock);
			}
			const bool over = job.over;
			pthread_mutex_unlock(&job.lock);
			const bool ok = !over && copy(h.v[0], i);
			answer((struct vid_head){ .kind = VID_TAKEN, .tag = h.tag }, NULL);
			if (!ok) {
				answer((struct vid_head){ .kind = VID_PICTURE, .tag = h.tag, .v = { 1 } }, NULL);
				continue;
			}
			if (h.v[3]) {
				PROPERTY(0x2006004, 1);
			}
			sync_memory(enc.in[i], enc.in_size);
			pthread_mutex_lock(&job.lock);
			enc.busy[i] = true;
			const uint64_t us = (uint64_t)h.v[2] << 32 | h.v[1];
			job.in[job.given % 16].us = us;
			job.in[job.given % 16].tag = h.tag;
			job.given++;
			pthread_mutex_unlock(&job.lock);
			(void)order((uint32_t[]){ 64, 0x211004, SESSION, 0, (uint32_t)(us >> 32), (uint32_t)us, 0, 0, 0, enc.in_size, enc.in_size,
			    0, i, memory_pa + enc.in[i], 0, 0 });
		}
	}
	pthread_mutex_lock(&job.lock);
	job.fd = -1;
	const uint32_t given = job.given;
	pthread_mutex_unlock(&job.lock);
	(void)pthread_join(t, NULL);
	const double sec = (clock_gettime_nsec_np(CLOCK_UPTIME_RAW) - t0) / 1e9;
	say("%u pictures in, %u out, %.1f s", given, job.out, sec);
	close(fd);
	if (runs) {
		encoder_close();
	}
	idle();
	return NULL;
}

static int
door(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = VIDED_SOCKET };
	const int f = socket(AF_UNIX, SOCK_STREAM, 0);
	(void)unlink(VIDED_SOCKET);
	if (f < 0 || bind(f, (struct sockaddr *)&a, sizeof(a)) != 0 || chmod(VIDED_SOCKET, 0666) != 0 || listen(f, 8) != 0) {
		say("the socket: error %d", errno);
	}
	return f;
}

int
main(void)
{
	int32_t limit[4] = { 200, 0, 200, 0 };
	if (memorystatus_control(7, getpid(), 0, limit, sizeof(limit)) != 0) {
		say("memory limit: not set");
	}
	io_service_t s = 0;
	for (int i = 0; i < 100 && s == 0; i++) {
		s = IOServiceGetMatchingService(0, IOServiceMatching("AppleH10CamIn"));
		if (s == 0) {
			sleep(1);
		}
	}
	const kern_return_t e = s ? IOServiceOpen(s, mach_task_self(), 0x73777664, &unit) : -1;
	if (e != 0) {
		say("no video unit: %x", e);
		sleep(600);
		return 1;
	}
	mach_vm_address_t at = 0;
	mach_vm_size_t n = 0;
	if (sscanf(command("m %x", MEMORY), "%x %x", &memory_pa, &memory_size) == 2 && memory_size != 0 &&
	    IOConnectMapMemory64(unit, 0, mach_task_self(), &at, &n, kIOMapAnywhere) == 0) {
		memory = (uint8_t *)at;
	}
	at = 0;
	const char *q = command("q");
	if (sscanf(q, "%x %x", &queues_pa, &queues_size) == 2 && queues_size >= 0x4000 + 3 * ROOM &&
	    IOConnectMapMemory64(unit, 1, mach_task_self(), &at, &n, kIOMapAnywhere) == 0) {
		queues = (uint8_t *)at;
	}
	say("memory: %x bytes at %x; queues: %x at %x; %s", memory_size, memory_pa, queues_size, queues_pa, memory && queues ? "ok" : "not usable");
	(void)signal(SIGPIPE, SIG_IGN);
	const int knock = door();
	for (; memory != NULL && queues != NULL;) {
		struct setup t = { 0 };
		uint32_t pictures = 0, kbit = 0;
		FILE *f = fopen("/private/var/sweet-video-go", "r");
		if (f != NULL && fscanf(f, "%u %u %u %u %u %u", &t.w, &t.h, &t.fps, &pictures, &t.codec, &kbit) == 6) {
			fclose(f);
			(void)remove("/private/var/sweet-video-go");
			sync();                         /* should the phone stop now, the test is not repeated */
			t.bits = kbit * 1000;
			t.idr = t.fps;
			say("starting");
			if (ready()) {
				if (t.w >= 128 && t.w <= 1920 && t.h >= 128 && t.h <= 1920 && t.fps != 0) {
					test(&t, pictures);
				}
				idle();
			}
			say("test over");
		} else if (f != NULL) {
			fclose(f);
		}
		struct pollfd w = { knock, POLLIN, 0 };
		if (poll(&w, 1, 1000) == 1) {
			const int fd = accept(knock, NULL, NULL);
			pthread_t th;
			if (fd >= 0 && (pthread_create(&th, NULL, program, (void *)(intptr_t)fd) != 0 || pthread_detach(th) != 0)) {
				close(fd);
			}
		}
	}
	sleep(600);
	return 1;
}
