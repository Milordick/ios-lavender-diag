/*
 * sweet-gpsd: Apple's gpsd drives Apple's own GPS chip; this one takes its place in launchd's jobs (Mach service com.apple.gpsd, as
 * root) and serves locationd from the modem's location service (QMI LOC, 0x10) over kernel 0341's SweetBaseband.
 * The envelope: XPC dictionaries with protobuf data, "gpsdRequest" in, "gpsdResponse" and "gpsdIndication" out (proto.gpsd, whose
 * descriptors Apple's programs carry). Positions and times are never written to the log: only states, counts and accuracies.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/time.h>
#include <mach/mach_time.h>
#include <dispatch/dispatch.h>
#include <IOKit/IOKitLib.h>

typedef void *xpc_object_t;
typedef void *xpc_connection_t;
extern const struct _xpc_type_s _xpc_type_dictionary, _xpc_type_connection, _xpc_type_error;
extern const struct _xpc_type_s *xpc_get_type(xpc_object_t);
extern const void *xpc_dictionary_get_data(xpc_object_t, const char *, size_t *);
extern xpc_object_t xpc_dictionary_create(const char *const *, xpc_object_t *, size_t);
extern void xpc_dictionary_set_data(xpc_object_t, const char *, const void *, size_t);
extern xpc_connection_t xpc_connection_create_mach_service(const char *, dispatch_queue_t, uint64_t);
extern void xpc_connection_set_event_handler(xpc_connection_t, void (^)(xpc_object_t)), xpc_connection_resume(xpc_connection_t);
extern void xpc_connection_set_target_queue(xpc_connection_t, dispatch_queue_t), xpc_connection_send_message(xpc_connection_t, xpc_object_t);
extern xpc_object_t xpc_retain(xpc_object_t);
extern void xpc_release(xpc_object_t);

#define LOC             0x10u
#define CLIENT          (13u << 8 | LOC)
#define SESSION         1
#define GPS_EPOCH_MS    315964800000ull

enum { RQ_START = 1, RQ_STOP = 2, RQ_PING = 32, RQ_EXIT = 36 };
enum { IN_PVTM = 1, IN_STATUS = 2, IN_STOPPED = 20, IN_STARTED = 22 };

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static xpc_connection_t client;
static io_connect_t modem;
static int running, fixes;
static uint64_t started_ns;

static uint64_t
now_ns(void)
{
	static mach_timebase_info_data_t tb;
	if (tb.denom == 0) {
		mach_timebase_info(&tb);
	}
	return (uint64_t)((__uint128_t)mach_continuous_time() * tb.numer / tb.denom);
}

/* ---- protobuf, the little that is needed ---- */
struct pb { uint8_t b[1024]; unsigned n; };
static void
pb_var(struct pb *p, uint64_t v)
{
	do {
		p->b[p->n++] = (uint8_t)((v & 0x7f) | (v > 0x7f ? 0x80 : 0));
		v >>= 7;
	} while (v != 0);
}
static void pb_int(struct pb *p, unsigned f, uint64_t v) { pb_var(p, f << 3); pb_var(p, v); }
static void pb_dbl(struct pb *p, unsigned f, double v) { pb_var(p, f << 3 | 1); memcpy(p->b + p->n, &v, 8); p->n += 8; }
static void pb_flt(struct pb *p, unsigned f, float v) { pb_var(p, f << 3 | 5); memcpy(p->b + p->n, &v, 4); p->n += 4; }
static void
pb_msg(struct pb *p, unsigned f, const struct pb *m)
{
	if (p->n + m->n + 8 <= sizeof(p->b)) {
		pb_var(p, f << 3 | 2);
		pb_var(p, m->n);
		memcpy(p->b + p->n, m->b, m->n);
		p->n += m->n;
	}
}

/* a number field of the outermost message */
static uint64_t
pb_get(const uint8_t *d, size_t n, unsigned want)
{
	uint64_t found = 0;
	for (size_t i = 0; i < n;) {
		uint64_t v[2] = { 0, 0 };
		int parts = 1;
		for (int k = 0; k < parts; k++) {
			for (int s = 0; i < n; s += 7) {
				uint8_t c = d[i++];
				if (s < 64) {
					v[k] |= (uint64_t)(c & 0x7f) << s;
				}
				if (c < 0x80) {
					break;
				}
			}
			if (k == 0 && ((v[0] & 7) == 0 || (v[0] & 7) == 2)) {
				parts = 2;
			}
		}
		switch (v[0] & 7) {
		case 0:
			if (v[0] >> 3 == want) {
				found = v[1];
			}
			break;
		case 1:
			i += 8;
			break;
		case 2:
			if (v[1] > n - i) {
				return found;
			}
			i += v[1];
			break;
		case 5:
			i += 4;
			break;
		default:
			return found;
		}
	}
	return found;
}

/* a message field of the outermost message; its length */
static size_t
pb_sub(const uint8_t *d, size_t n, unsigned want, const uint8_t **out)
{
	for (size_t i = 0; i < n;) {
		uint64_t v[2] = { 0, 0 };
		for (int k = 0; k < 2; k++) {
			for (int s = 0; i < n; s += 7) {
				uint8_t c = d[i++];
				if (s < 64) {
					v[k] |= (uint64_t)(c & 0x7f) << s;
				}
				if (c < 0x80) {
					break;
				}
			}
			if (k == 0 && (v[0] & 7) != 0 && (v[0] & 7) != 2) {
				i += (v[0] & 7) == 1 ? 8 : 4;
				break;
			}
		}
		if ((v[0] & 7) == 2) {
			if (v[1] > n - i) {
				return 0;
			}
			if (v[0] >> 3 == want) {
				*out = d + i;
				return (size_t)v[1];
			}
			i += v[1];
		}
	}
	return 0;
}

static void
tell(const char *key, const struct pb *p)
{
	pthread_mutex_lock(&lock);
	xpc_connection_t c = client;
	if (c != NULL) {
		xpc_retain(c);
	}
	pthread_mutex_unlock(&lock);
	if (c == NULL) {
		return;
	}
	xpc_object_t d = xpc_dictionary_create(NULL, NULL, 0);
	xpc_dictionary_set_data(d, key, p->b, p->n);
	xpc_connection_send_message(c, d);
	xpc_release(d);
	xpc_release(c);
}

static void
indicate(unsigned type, unsigned request, unsigned field, const struct pb *body, unsigned result)
{
	struct pb p = { .n = 0 };
	pb_int(&p, 1, type);
	if (request != 0) {
		pb_int(&p, 2, request);
	}
	pb_int(&p, 3, now_ns());
	if (body != NULL) {
		pb_msg(&p, field, body);
	} else if (field != 0) {
		pb_int(&p, field, result);
	}
	tell("gpsdIndication", &p);
}

/* ---- the modem ---- */
static uint8_t *
tlv(uint8_t *o, uint8_t t, const void *d, uint16_t n)
{
	*o++ = t;
	memcpy(o, &n, 2);
	memcpy(o + 2, d, n);
	return o + 2 + n;
}

static int
qmi(uint16_t id, const uint8_t *t, uint16_t n)
{
	static uint16_t txn;
	uint8_t m[256] = { 0 };
	uint64_t c = CLIENT;
	txn++;
	memcpy(m + 1, &txn, 2);
	memcpy(m + 3, &id, 2);
	memcpy(m + 5, &n, 2);
	memcpy(m + 7, t, n);
	return IOConnectCallMethod(modem, 0, &c, 1, m, 7u + n, NULL, NULL, NULL, NULL);
}

static void
give_time(void)
{
	struct timeval tv;
	uint8_t t[32], *o = t;
	gettimeofday(&tv, NULL);
	uint64_t ms = (uint64_t)tv.tv_sec * 1000 + (uint64_t)tv.tv_usec / 1000;
	uint32_t unc = 3000;
	if (tv.tv_sec < 1767225600) {                   /* the clock is not set */
		return;
	}
	o = tlv(o, 1, &ms, 8);
	o = tlv(o, 2, &unc, 4);
	qmi(0x38, t, (uint16_t)(o - t));
}

#define WORST_M 5000            /* worse than a cell tower's: no help to iOS, which weighs it against Wi-Fi positions */
static unsigned guesses;

static void
gps(int on)
{
	uint8_t t[64], *o = t, s = SESSION;
	if (on) {
		uint64_t events = 1 | 2 | 1 << 4 | 1 << 7;      /* positions, satellites, wants the time, engine on or off */
		uint32_t yes = 1, every = 1000, standalone = 4;
		o = tlv(t, 1, &events, 8);
		qmi(0x21, t, (uint16_t)(o - t));
		o = tlv(t, 1, &standalone, 4);                  /* no server: nothing about the place leaves the phone */
		qmi(0x4a, t, (uint16_t)(o - t));
		give_time();
		o = tlv(t, 1, &s, 1);
		o = tlv(o, 0x10, &yes, 4);                      /* again and again */
		o = tlv(o, 0x12, &yes, 4);                      /* rough ones too */
		o = tlv(o, 0x13, &every, 4);
		started_ns = now_ns();
		fixes = 0;
		guesses = 0;
		printf("start: %#x\n", qmi(0x22, t, (uint16_t)(o - t)));
	} else {
		o = tlv(t, 1, &s, 1);
		printf("stop: %#x, %d positions\n", qmi(0x23, t, (uint16_t)(o - t)), fixes);
	}
	running = on;
	fflush(stdout);
}

static double f64(const uint8_t *p) { double v; memcpy(&v, p, 8); return v; }
static float f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }
static uint32_t u32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }

static void
position(const uint8_t *const t[256])
{
	struct pb fix = { .n = 0 }, time = { .n = 0 }, pos = { .n = 0 }, vel = { .n = 0 };
	uint64_t ns = now_ns();
	if (t[0x10] == NULL || t[0x11] == NULL || t[0x01] == NULL || u32(t[0x01]) > 1) {
		return;
	}
	float circ = t[0x12] ? f32(t[0x12]) : 0, major = t[0x14] ? f32(t[0x14]) : circ, minor = t[0x13] ? f32(t[0x13]) : circ;
	if (circ == 0) {
		circ = major;
	}
	if (circ <= 0) {
		return;
	}
	if (circ > WORST_M) {                           /* the modem's guess before it hears satellites */
		if (guesses++ == 0) {
			printf("a guess, good to %.0f m: not passed on\n", circ);
			fflush(stdout);
		}
		return;
	}
	uint64_t utc = 0;
	if (t[0x25] != NULL) {
		memcpy(&utc, t[0x25], 8);
	}
	if (utc <= GPS_EPOCH_MS) {                      /* iOS would date it 1980 */
		return;
	}
	if (fixes++ == 0) {
		printf("with it: height %d, its accuracy %d, speed %d, course %d\n", t[0x1a] != NULL, t[0x1c] != NULL, t[0x18] != NULL, t[0x20] != NULL);
		printf("first position after %.0f s, good to %.0f m\n", (double)(ns - started_ns) / 1e9, circ);
		fflush(stdout);
	}
	unsigned leap = t[0x26] ? *t[0x26] : 18;
	pb_int(&time, 1, (utc - GPS_EPOCH_MS + leap * 1000ull) * 1000000ull);
	pb_flt(&time, 2, (t[0x28] ? f32(t[0x28]) : 10.0f) * 1e6f);
	pb_int(&time, 3, 1);
	pb_int(&time, 4, leap);
	pb_int(&time, 5, ns);
	pb_dbl(&time, 6, (double)ns / 1e9);
	pb_dbl(&time, 7, 0.01);
	pb_dbl(&pos, 1, f64(t[0x10]));
	pb_dbl(&pos, 2, f64(t[0x11]));
	/* locationd takes a position only with all of the fields 1 to 6 and 8 to 10, and with a height that has an accuracy */
	float up = t[0x1c] ? f32(t[0x1c]) : 50;
	pb_dbl(&pos, 3, t[0x1a] ? f32(t[0x1a]) : 0);
	pb_dbl(&pos, 4, t[0x1a] && t[0x1b] ? f32(t[0x1a]) - f32(t[0x1b]) : 0);
	pb_dbl(&pos, 5, t[0x1a] == NULL ? 1000 : up > 0 ? up : 50);
	pb_dbl(&pos, 6, major > 0 ? major : circ);
	pb_dbl(&pos, 7, minor > 0 ? minor : circ);
	pb_dbl(&pos, 8, t[0x15] ? f32(t[0x15]) : 0);
	pb_int(&pos, 9, 1);                             /* source, a bit mask: satellites */
	pb_int(&pos, 10, circ < 50 ? 75 : circ < 200 ? 50 : 25);
	pb_int(&pos, 12, t[0x1a] ? 5 : 4);
	if (t[0x18] != NULL) {
		pb_dbl(&vel, 1, f32(t[0x18]));
		pb_dbl(&vel, 2, t[0x19] ? f32(t[0x19]) : 2);
		pb_dbl(&vel, 3, t[0x1f] ? f32(t[0x1f]) : 0);
		pb_dbl(&vel, 4, t[0x1f] ? 2 : -1);              /* below 0: not known */
		pb_dbl(&vel, 5, t[0x20] ? f32(t[0x20]) : -1);
		pb_dbl(&vel, 6, t[0x20] == NULL ? -1 : t[0x21] ? f32(t[0x21]) : 45);
	}
	pb_msg(&fix, 1, &time);
	pb_msg(&fix, 2, &pos);
	if (vel.n != 0) {
		pb_msg(&fix, 3, &vel);
	}
	pb_int(&fix, 5, 3);                             /* filtered */
	indicate(IN_PVTM, 0, 4, &fix, 0);
}

static void
heard(const uint8_t *m, uint32_t n)
{
	const uint8_t *t[256] = { NULL };
	uint16_t len[256] = { 0 }, id;
	static uint32_t sats, said;
	/* the shortest each field may be that position() reads */
	static const uint8_t least[256] = { [1] = 4, [0x10] = 8, [0x11] = 8, [0x12] = 4, [0x13] = 4, [0x14] = 4, [0x15] = 4, [0x18] = 4, [0x19] = 4,
		[0x1a] = 4, [0x1b] = 4, [0x1c] = 4, [0x1f] = 4, [0x20] = 4, [0x21] = 4, [0x25] = 8, [0x26] = 1, [0x28] = 4 };
	if (n < 7) {
		return;
	}
	memcpy(&id, m + 3, 2);
	for (uint32_t i = 7; i + 3 <= n;) {
		uint16_t l;
		memcpy(&l, m + i + 1, 2);
		if (i + 3 + l > n) {
			break;
		}
		if (id != 0x24 || l >= least[m[i]]) {
			t[m[i]] = m + i + 3;
			len[m[i]] = l;
		}
		i += 3u + l;
	}
	if (m[0] == 2) {
		uint16_t bad = 0;
		if (t[2] != NULL && len[2] >= 4) {
			memcpy(&bad, t[2] + 2, 2);
		}
		printf("modem: answer to %#x: error %u\n", id, bad);
	} else if (id == 0x24) {
		if (t[1] != NULL && u32(t[1]) > 1) {
			printf("modem: session status %u\n", u32(t[1]));
		}
		if (running) {
			position(t);
		}
	} else if (id == 0x25) {
		/* satellites: a count, then 28 bytes each; the signal is the last float */
		uint32_t c = t[0x10] != NULL && len[0x10] >= 1 ? t[0x10][0] : 0, heard_n = 0, by[4] = { 0 }, up = 0;
		float best = 0;
		for (uint32_t i = 0; i < c && 1 + 28 * (i + 1) <= len[0x10]; i++) {
			float s = f32(t[0x10] + 1 + 28 * i + 24);
			heard_n += s > 0;
			best = s > best ? s : best;
			by[u32(t[0x10] + 1 + 28 * i + 11) & 3]++;       /* 1 idle, 2 searched, 3 followed */
			up += f32(t[0x10] + 1 + 28 * i + 16) > 0;       /* only a count: whether the modem knows the sky */
		}
		if (heard_n != sats || ++said >= 60) {
			printf("satellites: %u of %u heard, best %.0f dB; %u idle, %u searched, %u followed, %u known to be up; %u positions, %u guesses\n",
			    heard_n, c, best, by[1], by[2], by[3], up, (unsigned)fixes, guesses);
			sats = heard_n;
			said = 0;
		}
	} else if (id == 0x28) {
		give_time();
	} else if (id == 0x2b) {
		printf("modem: engine %s\n", t[1] != NULL && len[1] >= 4 && u32(t[1]) == 1 ? "on" : "off");
	} else if (t[1] != NULL && len[1] >= 4) {
		printf("modem: tells %#x: status %u\n", id, u32(t[1]));
	}
	fflush(stdout);
}

static void *
reader(void *arg)
{
	static uint8_t m[8192];
	uint64_t in[3] = { ~0u, 0, 0 }, out[4];
	uint32_t outs = 4;
	size_t size = 4096;
	(void)arg;
	uint32_t seq = IOConnectCallMethod(modem, 1, in, 3, NULL, 0, out, &outs, m, &size) == 0 ? (uint32_t)out[1] : 0;
	for (;;) {
		in[0] = seq;
		in[1] = 0;
		in[2] = 5000;
		outs = 4;
		size = 4096;
		if (IOConnectCallMethod(modem, 1, in, 3, NULL, 0, out, &outs, m, &size) != 0) {
			sleep(1);
			continue;
		}
		if (out[0] >= out[1] || out[3] == 0) {
			continue;
		}
		seq = (uint32_t)out[0] + 1;
		if ((out[2] & 0xff) == LOC && ((out[2] >> 8 & 0xf) == CLIENT >> 8 || m[0] == 4) && size >= 7) {
			heard(m, (uint32_t)size);
		}
	}
	return NULL;
}

static void
status(unsigned type)
{
	struct pb s = { .n = 0 };
	pb_int(&s, 1, now_ns());
	pb_int(&s, 2, now_ns());
	pb_int(&s, 3, 1);
	pb_int(&s, 4, 0);
	pb_int(&s, 5, (uint64_t)running);
	indicate(IN_STATUS, type, 9, &s, 0);
}

static void
request(const uint8_t *d, size_t n)
{
	unsigned type = (unsigned)pb_get(d, n, 3);
	struct pb r = { .n = 0 };
	static uint8_t seen[256];
	if (type < 256 && seen[type] < 3) {
		const uint8_t *e = NULL;
		size_t en = type == RQ_EXIT ? pb_sub(d, n, 26, &e) : 0;
		seen[type]++;
		printf("locationd asks: %u (%zu bytes)", type, n);
		if (en != 0) {
			const uint8_t *why = NULL;
			size_t wn = pb_sub(e, en, 1, &why);
			printf(", why: %.*s", (int)(wn < 160 ? wn : 160), wn != 0 ? (const char *)why : "");
		}
		printf("\n");
		fflush(stdout);
	}
	pb_int(&r, 1, type);
	pb_int(&r, 2, now_ns());
	pb_int(&r, 3, 1);
	tell("gpsdResponse", &r);
	if (type == RQ_START) {
		gps(1);
		indicate(IN_STARTED, type, 22, NULL, 1);
	} else if (type == RQ_STOP) {
		gps(0);
		indicate(IN_STOPPED, type, 20, NULL, 1);
	} else if (type == RQ_PING) {
		status(type);
	} else if (type == RQ_EXIT) {
		/* it means it: locationd waits for a new gpsd, which launchd starts at its next message */
		if (running) {
			gps(0);
		}
		dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 100000000), dispatch_get_main_queue(), ^{ exit(0); });
	}
}

int
main(void)
{
	pthread_t th;
	io_service_t s = IOServiceGetMatchingService(0, IOServiceMatching("SweetBaseband"));
	kern_return_t e = s == 0 ? -1 : IOServiceOpen(s, mach_task_self(), 0, &modem);
	printf("modem: %#x\n", e);
	fflush(stdout);
	if (e != 0) {
		sleep(10);
		return 1;
	}
	pthread_create(&th, NULL, reader, NULL);
	static dispatch_queue_t q;
	q = dispatch_queue_create("gpsd", NULL);
	xpc_connection_t c = xpc_connection_create_mach_service("com.apple.gpsd", q, 1);
	xpc_connection_set_event_handler(c, ^(xpc_object_t peer) {
		if (xpc_get_type(peer) != &_xpc_type_connection) {
			return;
		}
		pthread_mutex_lock(&lock);
		if (client != NULL) {
			xpc_release(client);
		}
		client = xpc_retain(peer);
		pthread_mutex_unlock(&lock);
		xpc_connection_set_target_queue(peer, q);
		xpc_connection_set_event_handler(peer, ^(xpc_object_t m) {
			size_t n = 0;
			const void *d;
			if (xpc_get_type(m) == &_xpc_type_error) {
				if (running) {                  /* locationd is gone: do not go on using power */
					gps(0);
				}
				exit(0);                        /* launchd starts a fresh one for the next locationd */
			} else if (xpc_get_type(m) == &_xpc_type_dictionary && (d = xpc_dictionary_get_data(m, "gpsdRequest", &n)) != NULL) {
				request(d, n);
			}
		});
		xpc_connection_resume(peer);
		/* locationd waits 20 s for a first status, and only then says what it wants */
		status(0);
		printf("locationd is connected\n");
		fflush(stdout);
	});
	xpc_connection_resume(c);
	dispatch_main();
}
