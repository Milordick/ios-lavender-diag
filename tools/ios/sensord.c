/*
 * sweet-sensord (root): the phone's motion and light sensors. They hang on the ADSP, whose sensor manager answers QMI messages; the
 * kernel (0377) hands those through over the control socket "com.sweet.qrtr". The ADSP first wants its registry (which sensors there
 * are, on which pins, their calibration) from a server on this side: the phone's own file, copied to /private/var/sweet-sns.reg.
 * Only when it has that does the sensor manager appear.
 * iOS gets them as input services of the kernel (0378) with the usages of Apple's own (page 0xff00: 3 accelerometer, 9 gyroscope,
 * 10 compass, 4 ambient light, 8 proximity: 0384; and page 0x20, 138: which way up, worked out here, 0379), over the same socket: CoreMotion and CoreBrightness look for these. A sensor only runs while
 * somebody in iOS has asked for its reports.
 * Apple's motion coprocessor is stood in for too (page 0xff0c, 0386): attitude and compass heading (fusion.h), steps (steps.h).
 * Log: sensors and states. "sweet-sensord show": values too.
 */
#include <pthread.h>
#include <errno.h>
#include <mach/mach_time.h>
#include <math.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include "fusion.h"
#include "steps.h"

/* kernel control sockets; the iOS SDK leaves these out */
struct ctl_info { uint32_t ctl_id; char ctl_name[96]; };
struct sockaddr_ctl { uint8_t sc_len, sc_family; uint16_t ss_sysaddr; uint32_t sc_id, sc_unit, sc_reserved[5]; };
#define CTLIOCGINFO     _IOWR('N', 3, struct ctl_info)
#define SYSPROTO_CONTROL 2
#define AF_SYS_CONTROL  2

enum { K_DATA = 1, K_SERVER = 4, K_GONE = 5, K_SENSOR = 16, K_VALUES = 17 };          /* the socket's datagrams: {kind, x, y, z} and bytes */

#define REG_SERVICE     0x10fu
#define REG_INSTANCE    2u                              /* version 2, instance 0 */
#define REG_GROUP_READ  0x04u
#define SMGR_SERVICE    0x100u
#define SMGR_ALL        0x05u
#define SMGR_ONE        0x06u
#define SMGR_BUFFER     0x21u
#define SMGR_REPORT     0x22u

/* where the registry's groups are in the file: {group, offset, size}; the numbers are the format's, the same on every phone */
static const uint16_t groups[][3] = {
	{ 0, 0x0000, 0x18 }, { 10, 0x0800, 0x18 }, { 1000, 0x0a00, 3 }, { 1010, 0x0c00, 3 }, { 1020, 0x0d00, 3 }, { 1040, 0x0100, 0x80 },
	{ 2000, 0x0200, 0x10 }, { 2002, 0x0400, 0x18 }, { 2050, 0x1100, 0x0c }, { 2620, 0x0e00, 0x24 }, { 2630, 0x0f00, 0x18 },
	{ 2640, 0x1000, 0x0a }, { 2670, 0x1500, 0x10 }, { 2690, 0x1700, 0x100 }, { 2692, 0x1800, 0x100 }, { 2693, 0x1900, 0x100 },
	{ 2694, 0x1a00, 0x100 }, { 2695, 0x1b00, 0x100 }, { 2696, 0x1c00, 0x100 }, { 2698, 0x2700, 0x100 }, { 2699, 0x2d00, 0x100 },
	{ 2700, 0x1d00, 0xe0 }, { 2800, 0x1f00, 0x22 }, { 2900, 0x2000, 4 }, { 2910, 0x2100, 4 }, { 2920, 0x2200, 4 }, { 2930, 0x2300, 4 },
	{ 2940, 0x2400, 0x24 }, { 2950, 0x2500, 8 }, { 2960, 0x2800, 4 }, { 3000, 0x2e00, 0x100 }, { 3010, 0x3100, 0x100 },
	{ 3020, 0x3500, 0x100 }, { 3040, 0x3a00, 0x14 }, { 3070, 0x3c00, 0x0c }, { 3080, 0x3f00, 0x5a }, { 3090, 0x6000, 0x14 },
	{ 3400, 0x6100, 0x1c },
};

static uint8_t reg[0x8000];
static uint32_t reg_n;
static int port = -1;
static uint32_t smgr;                                   /* the sensor manager's port, 0: not there */
static uint16_t txn = 1;
static bool show;
static struct sensor { uint8_t id; char type[17]; uint16_t rate; uint32_t reports; } sensors[16];
static unsigned nsensors;

#define FUSED(n)    (0xff0cu << 16 | (n))               /* page 0xff0c: what several sensors say together (kernel 0386) */
#define INNER(n)    (0xffffu << 16 | (n))               /* not a service: a sensor for the fused ones */
#define ORIENTATION 138                                 /* of page 0x20: 1 portrait, 2 upside down, 3 and 4 landscape, 5 face up, 6 face down */
static struct service {
	const char *type, *product;
	uint8_t kind, report;                           /* the sensor's data type; added to its number: which report this is */
	uint32_t usage, us;                             /* us: iOS's report interval, 0: nobody wants it */
	uint16_t hz;                                    /* as asked of the sensor manager */
} services[] = {
	{ "ACCEL", "Accelerometer", 0, 0, 3, 0, 0 },
	{ "GYRO", "Gyroscope", 0, 0, 9, 0, 0 },
	{ "MAG", "Compass", 0, 0, 10, 0, 0 },
	{ "PROX_LIGHT", "Ambient light", 1, 0x80, 4, 0, 0 },
	{ "PROX_LIGHT", "Proximity", 0, 0, 8, 0, 0 },
	{ "ACCEL", "Device orientation", 0, 0x80, ORIENTATION, 0, 0 },
	{ "ACCEL", "accelerometer for motion", 0, 0x40, INNER(3), 0, 0 },
	{ "MAG", "compass for motion", 0, 0x40, INNER(10), 0, 0 },
	{ "GYRO", "gyroscope for motion", 0, 0x40, INNER(9), 0, 0 },
	{ "ACCEL", "accelerometer for steps", 0, 0xc0, INNER(1), 1000000 / STEP_HZ, 0 },
	{ "", "Motion coprocessor", 0, 0, FUSED(1), 0, 0 },
	{ "", "Motion 9 axes", 0, 0, FUSED(4), 0, 0 },
	{ "", "Motion 6 axes", 0, 0, FUSED(5), 0, 0 },
	{ "", "Motion 3 axes", 0, 0, FUSED(7), 0, 0 },
	{ "", "Compass heading", 0, 0, FUSED(8), 0, 0 },
};
#define NSERVICES (sizeof(services) / sizeof(services[0]))

static void
say(const char *f, ...)
{
	va_list a;
	struct timespec t;
	clock_gettime(CLOCK_UPTIME_RAW, &t);
	printf("%6ld.%03ld ", (long)t.tv_sec, t.tv_nsec / 1000000);
	va_start(a, f);
	vprintf(f, a);
	va_end(a);
	putchar('\n');
	fflush(stdout);
}

static uint16_t g16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t g32(const uint8_t *p) { return g16(p) | (uint32_t)g16(p + 2) << 16; }

static bool
tell(uint32_t kind, uint32_t x, uint32_t y, const void *d, size_t n)
{
	uint8_t b[16 + 512];
	uint32_t h[4] = { kind, x, y, 0 };
	if (n > 512) {
		return false;
	}
	memcpy(b, h, 16);
	if (n != 0) {
		memcpy(b + 16, d, n);
	}
	for (int i = 0; i < 100; i++) {
		if (send(port, b, 16 + n, 0) == (ssize_t)(16 + n)) {
			return true;
		}
		if (errno != ENOBUFS && errno != EAGAIN) {
			break;
		}
		usleep(10000);
	}
	say("send: error %d", errno);
	return false;
}

/* ---- QMI: {type, transaction, message, length} and TLVs ---- */
struct msg { uint8_t b[512]; size_t n; };

static void
m_start(struct msg *m, uint8_t type, uint16_t t, uint16_t id)
{
	uint8_t h[7] = { type, (uint8_t)t, (uint8_t)(t >> 8), (uint8_t)id, (uint8_t)(id >> 8), 0, 0 };
	memcpy(m->b, h, 7);
	m->n = 7;
}

static void
m_tlv(struct msg *m, uint8_t type, const void *d, size_t n)
{
	if (m->n + 3 + n > sizeof(m->b)) {
		return;
	}
	m->b[m->n] = type;
	m->b[m->n + 1] = (uint8_t)n;
	m->b[m->n + 2] = (uint8_t)(n >> 8);
	memcpy(m->b + m->n + 3, d, n);
	m->n += 3 + n;
}

static bool
m_send(struct msg *m, uint32_t to)
{
	m->b[5] = (uint8_t)(m->n - 7);
	m->b[6] = (uint8_t)((m->n - 7) >> 8);
	return tell(K_DATA, to, 0, m->b, m->n);
}

static const uint8_t *
tlv(const uint8_t *d, size_t n, uint8_t type, size_t *len)
{
	for (size_t i = 7; i + 3 <= n && i + 3 + g16(d + i + 1) <= n; i += 3 + g16(d + i + 1)) {
		if (d[i] == type) {
			*len = g16(d + i + 1);
			return d + i + 3;
		}
	}
	return NULL;
}

/* ---- the registry ---- */
static void
registry(uint32_t from, const uint8_t *d, size_t n)
{
	uint16_t t = g16(d + 1), id = g16(d + 3);
	size_t l = 0;
	const uint8_t *v = tlv(d, n, 1, &l);
	struct msg m;
	m_start(&m, 2, t, id);
	if (id == REG_GROUP_READ && v != NULL && l >= 2) {
		uint16_t g = g16(v), at = 0, size = 0;
		for (size_t i = 0; i < sizeof(groups) / sizeof(groups[0]); i++) {
			if (groups[i][0] == g) {
				at = groups[i][1];
				size = groups[i][2];
			}
		}
		if (g >= 3300 && g < 3330) {
			at = (uint16_t)(0x4200 + 0x100 * (g - 3300));
			size = 0x0e;
		}
		bool ok = size != 0 && (uint32_t)at + size <= reg_n;
		uint8_t r[2] = { ok ? 0 : 1, 0 }, b[2 + 0x100] = { (uint8_t)size, (uint8_t)(size >> 8) };
		say("registry: group %u: %u bytes%s", g, size, ok ? "" : ", NOT THERE");
		m_tlv(&m, 2, r, 2);
		m_tlv(&m, 3, v, 2);
		if (ok) {
			memcpy(b + 2, reg + at, size);
		}
		m_tlv(&m, 4, b, ok ? 2 + size : 2);
	} else {
		uint8_t r[2] = { 1, 0 };
		say("registry: message 0x%x, %zu bytes: refused", id, n);
		m_tlv(&m, 2, r, 2);
	}
	(void)m_send(&m, from);
}

/* ---- the sensor manager ---- */
static void
ask(uint16_t id, const void *d, size_t n)
{
	struct msg m;
	m_start(&m, 0, txn++, id);
	if (n != 0) {
		m_tlv(&m, 1, d, n);
	}
	(void)m_send(&m, smgr);
}

static struct sensor *
sensor(uint8_t id)
{
	for (unsigned i = 0; i < nsensors; i++) {
		if (sensors[i].id == id) {
			return &sensors[i];
		}
	}
	return NULL;
}

/* reports as iOS wants them, or none; the sensor's own top speed is the limit */
static void
run(struct service *v)
{
	struct sensor *s = NULL;
	for (unsigned i = 0; i < nsensors; i++) {
		if (strcmp(sensors[i].type, v->type) == 0) {
			s = &sensors[i];
		}
	}
	if (s == NULL || s->rate == 0 || smgr == 0) {
		return;
	}
	uint32_t hz = v->us == 0 ? 0 : (1000000 + v->us / 2) / v->us;
	if (v->usage == ORIENTATION && hz != 0) {
		hz = 10;                                /* iOS says only that it wants it: "every 1 us" */
	}
	hz = v->us != 0 && hz == 0 ? 1 : hz > s->rate ? s->rate : hz > 100 ? 100 : hz;
	if (hz == v->hz) {
		return;
	}
	struct msg m;
	uint8_t id = s->id | v->report, action = hz ? 1 : 2;
	uint32_t rate = v->usage == INNER(1) ? 1 << 16 : hz << 16;      /* steps: the ADSP collects, one package a second (slower than that it sends none) */
	uint8_t item[9] = { 1, s->id, v->kind, 3, 0, (uint8_t)hz, (uint8_t)(hz >> 8), 1, 0 };
	say("%s: %u samples a second", v->product, hz);
	m_start(&m, 0, txn++, SMGR_BUFFER);
	m_tlv(&m, 1, &id, 1);
	m_tlv(&m, 2, &action, 1);
	m_tlv(&m, 3, &rate, 4);
	m_tlv(&m, 4, item, 9);
	(void)m_send(&m, smgr);
	v->hz = (uint16_t)hz;
}

/*
 * Which way up the phone is, from what pulls it in g: a change counts when it is clear and has lasted for three reports.
 * Returns 0 when there is nothing new.
 */
static int up, up_next, up_times;
static int near = -1;           /* the proximity sensor's last word since iOS asked for it */

static int
orientation(double x, double y, double z)
{
	double n = sqrt(x * x + y * y + z * z), flat = up >= 5 ? 0.85 : 0.92;
	int o = 0;
	if (n < 0.75 || n > 1.25) {
		return 0;                               /* it is being moved */
	}
	if (fabs(z) > flat * n) {
		o = z < 0 ? 5 : 6;
	} else if (fabs(y) > 1.3 * fabs(x)) {
		o = y < 0 ? 1 : 2;
	} else if (fabs(x) > 1.3 * fabs(y)) {
		o = x < 0 ? 3 : 4;
	}
	up_times = o == up_next ? up_times + 1 : 1;
	up_next = o;
	if (o == 0 || o == up || up_times < 3) {
		return 0;
	}
	return up = o;
}

/*
 * The sensors' axes are north-east-down for a phone lying on its back (x to its top, y to its right, z into the table), in m/s2 of
 * what holds it, rad/s, gauss. iOS: x to the right, y to the top, z out of the screen; g of what pulls it, degrees/s, microtesla.
 */
/* ---- the fused services: fusion.h, and the reports of Apple's motion coprocessor ---- */

#define COMPASS_FILE "/private/var/sweet-compass-cal"   /* what the phone itself adds to the magnetic field, for the next start */
static struct fusion fused;
static double fused_at;                                 /* time of the last gyroscope sample, s */
static bool fused_on;

static double
seconds(void)
{
	struct timespec t;
	clock_gettime(CLOCK_UPTIME_RAW, &t);
	return (double)t.tv_sec + t.tv_nsec / 1e9;
}

static void
fused_put(uint8_t *b, size_t at, const double *v, int n)
{
	for (int i = 0; i < n; i++) {
		float f = (float)v[i];
		memcpy(b + at + 4 * i, &f, 4);
	}
}

/* at most once a minute, when north is known well and the value has changed; never with "show", which runs beside the real one */
static void
fused_save(double now, double sure)
{
	static double at = -60, last[3];
	const double *b = fused.s + 3;
	if (show || now - at < 60 || sure > 5 || fabs(b[0] - last[0]) + fabs(b[1] - last[1]) + fabs(b[2] - last[2]) < 3) {
		return;
	}
	FILE *f = fopen(COMPASS_FILE, "w");
	if (f != NULL) {
		fprintf(f, "%.1f %.1f %.1f\n", b[0], b[1], b[2]);
		fclose(f);
		say("compass: own field %.0f %.0f %.0f uT, north to %.0f degrees", b[0], b[1], b[2], sure);
	}
	at = now;
	memcpy(last, b, sizeof(last));
}

/* the services somebody listens to, each at its own pace, after a sample of the gyroscope */
static void
fused_send(double now)
{
	static double due[NSERVICES];
	double q[4], R[3][3], north = fu_north(&fused, q), sure = fu_sure(&fused), user[3], a = sure > 45 ? -1 : sure < 5 ? 5 : sure;
	const int8_t level = sure < 6 ? 2 : sure < 15 ? 1 : sure < 45 ? 0 : -1;
	fu_matrix(fused.q, R);
	for (int i = 0; i < 3; i++) {
		user[i] = fused.pull[i] + R[2][i];              /* without what always pulls down */
	}
	/* bits: accelerometer corrects tilt, compass corrects yaw, bias known, attitude there, gyroscope and compass calibrated, north */
	const uint16_t ok = 1 << 2 | 1 << 4 | 1 << 8 | (fused.rest > 0 || fused.age > 10 ? 1 << 9 : 0),
	    ok9 = (uint16_t)(ok | (level > 0 ? 1 << 3 | 1 << 10 | 1 << 13 : 0));
	for (unsigned i = 0; i < NSERVICES; i++) {
		struct service *v = &services[i];
		uint8_t b[0x58];
		if (v->usage >> 16 != 0xff0c || v->usage == FUSED(1) || v->us == 0 || now < due[i]) {
			continue;
		}
		due[i] = (now - due[i] > 1 ? now : due[i]) + v->us / 1e6 - 0.001;
		memset(b, 0, sizeof(b));
		if (v->usage == FUSED(5) || v->usage == FUSED(7)) {
			b[0] = v->usage == FUSED(5) ? 3 : 4;
			memcpy(b + 1, &ok, 2);
			fused_put(b, 0x0c, fused.q, 4);
			fused_put(b, 0x1c, fused.rate, 3);
			fused_put(b, 0x28, user, 3);
			(void)tell(K_VALUES, v->usage, 0, b, 0x34);
			continue;
		}
		b[0] = 2;
		b[1] = (uint8_t)level;
		memcpy(b + 2, &ok9, 2);
		fused_put(b, 0x10, fused.mag, 3);
		fused_put(b, 0x1c, q, 4);
		fused_put(b, 0x2c, fused.rate, 3);
		fused_put(b, 0x38, user, 3);
		fused_put(b, 0x44, &north, 1);
		fused_put(b, 0x48, &a, 1);
		fused_put(b, 0x4c, fused.s + 3, 3);
		(void)tell(K_VALUES, v->usage, 0, b, 0x58);
	}
	static int was = -2;
	if (level != was) {
		say("compass: accuracy level %d (north to %.0f degrees)", level, sure);
		was = level;
	}
	fused_save(now, sure);
}

/* the sensors under them run while somebody listens */
static void
fused_run(void)
{
	uint32_t motion = 0, north = 0;
	for (unsigned i = 0; i < NSERVICES; i++) {
		if (services[i].usage >> 16 == 0xff0c && services[i].usage != FUSED(1) && services[i].us != 0) {
			motion = 10000;
			north |= services[i].usage == FUSED(4) || services[i].usage == FUSED(8) ? 50000 : 0;
		}
	}
	if (motion != 0 && !fused_on) {
		double b[3] = { 0, 0, 0 };
		FILE *f = fopen(COMPASS_FILE, "r");
		bool known = f != NULL && fscanf(f, "%lf %lf %lf", &b[0], &b[1], &b[2]) == 3;
		if (f != NULL) {
			fclose(f);
		}
		double gyro[3];
		memcpy(gyro, fused.bias, sizeof(gyro));
		fu_start(&fused, known ? b : NULL, known ? 8 : 100);
		memcpy(fused.bias, gyro, sizeof(gyro));         /* that one stays */
		fused_at = 0;
	}
	fused_on = motion != 0;
	for (unsigned i = 0; i < NSERVICES; i++) {
		if (services[i].usage >> 16 == 0xffff && services[i].usage != INNER(1)) {
			services[i].us = services[i].usage == INNER(10) ? north : motion;
			run(&services[i]);
		}
	}
}

/* ---- steps: steps.h, always; the report is number 4 of Apple's motion coprocessor ---- */

static struct steps walked;

/*
 * Which time of ours is which of the motion coprocessor's: its report 0xb0, {u64 mach time, u64 its own clock, us}. The camera
 * service waits for the first one without end (CMMotionManager's setSidebandTimeSyncHandler:) and never closes the camera without
 * it. Our reports have no clock of their own, so it is the time since start.
 */
static void
clocks_send(void)
{
	uint8_t b[17] = { 0xb0 };
	const uint64_t mach = mach_absolute_time(), us = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000;
	memcpy(b + 1, &mach, 8);
	memcpy(b + 9, &us, 8);
	(void)tell(K_VALUES, FUSED(1), 0, b, sizeof(b));
}

/* after each package of samples */
static void
steps_send(void)
{
	static uint32_t told;
	if (walked.count == told) {
		return;
	}
	const double stride = st_stride(walked.cadence);
	const double v[] = { walked.cadence > 0 ? 1 / (stride * walked.cadence) : 0, walked.active }, beat = walked.cadence;
	const uint32_t more = walked.count - told, first = (uint32_t)(fmin(walked.t - walked.first, 2000) * 1e6),
	    late = (uint32_t)((walked.t - walked.last) * 1e6);
	uint8_t b[0x40] = { 4, (uint8_t)(stride * 100) };
	memcpy(b + 4, &walked.count, 4);
	fused_put(b, 0x1c, v, 2);                       /* pace, s/m; time walked, s */
	b[0x24] = more > 255 ? 255 : (uint8_t)more;
	fused_put(b, 0x28, &beat, 1);
	memcpy(b + 0x2c, &first, 4);                    /* the walk's first step and the last one, us ago */
	memcpy(b + 0x30, &late, 4);
	(void)tell(K_VALUES, FUSED(1), 0, b, sizeof(b));
	if (show || told == 0) {
		say("steps: %u, %.1f a second", walked.count, walked.cadence);
	}
	told = walked.count;
}

static void
fused_sample(uint32_t usage, const double *o)
{
	static double mag_at;
	double now = seconds();
	if (usage == INNER(3)) {
		fu_accel(&fused, o);
	} else if (usage == INNER(10)) {
		fu_mag(&fused, o, now - mag_at > 1 ? 0.05 : now - mag_at);
		mag_at = now;
	} else {
		double w[3] = { o[0] / DEG, o[1] / DEG, o[2] / DEG };
		fu_gyro(&fused, w, fused_at == 0 ? 0.01 : now - fused_at);
		fused_at = now;
		if (fused.up) {
			fused_send(now);
		}
	}
}

static void
give(struct service *v, const int32_t *q)
{
	double x = q[0] / 65536.0, y = q[1] / 65536.0, z = q[2] / 65536.0;
	double o[3] = { 0, 0, 0 };
	int32_t w[3];
	if (v->us == 0) {
		return;
	}
	switch (v->usage >> 16 == 0xffff ? v->usage & 0xffff : v->usage) {
	case ORIENTATION:
		w[0] = orientation(-y / 9.80665, -x / 9.80665, z / 9.80665);
		w[1] = w[2] = 0;
		if (w[0] != 0) {
			(void)tell(K_VALUES, v->usage, 0, w, sizeof(w));
			if (show) {
				say("%s: %d", v->product, w[0]);
			}
		}
		return;
	case 1:
	case 3:
		o[0] = -y / 9.80665;
		o[1] = -x / 9.80665;
		o[2] = z / 9.80665;
		break;
	case 9:
		o[0] = y * 57.29578;
		o[1] = x * 57.29578;
		o[2] = -z * 57.29578;
		break;
	case 10:
		o[0] = y * 100;
		o[1] = x * 100;
		o[2] = -z * 100;
		break;
	case 8:                                                 /* 0: nothing near; iOS hears of changes only */
		w[0] = q[0] != 0;
		if (near != w[0]) {
			near = w[0];
			w[1] = w[2] = 0;
			(void)tell(K_VALUES, v->usage, 0, w, sizeof(w));
			say("%s: %s", v->product, near ? "near" : "far");
		}
		return;
	case 4:
		o[0] = (x < 0 ? 0 : x) / 65536;     /* a whole number, not 16.16 */
		static int lux = -1000;                         /* the last one in the log: a new one when it is twice or half that */
		const int now = (int)(o[0] * 65536);
		if (now > 2 * lux + 5 || 2 * now + 5 < lux) {
			say("%s: %d lux", v->product, now);
			lux = now;
		}
		break;
	}
	if (v->usage == INNER(1)) {
		st_sample(&walked, o[0], o[1], o[2]);
		return;
	}
	if (v->usage >> 16 == 0xffff) {
		fused_sample(v->usage, o);
		return;
	}
	for (int i = 0; i < 3; i++) {
		w[i] = (int32_t)(o[i] * 65536);
	}
	(void)tell(K_VALUES, v->usage, 0, w, sizeof(w));
}

static void
manager(const uint8_t *d, size_t n)
{
	uint16_t id = g16(d + 3);
	size_t l = 0, rl = 0;
	const uint8_t *r = tlv(d, n, 2, &rl), *v;
	if (id != SMGR_REPORT && (r == NULL || rl < 2 || r[0] != 0)) {
		say("sensors: message 0x%x: refused, %u %u", id, r && rl ? r[0] : 0, r && rl > 1 ? r[1] : 0);
	}
	if (id == SMGR_ALL && (v = tlv(d, n, 3, &l)) != NULL && l >= 1) {
		size_t i = 1;
		nsensors = 0;
		for (unsigned k = 0; k < v[0] && i + 2 <= l && i + 2 + v[i + 1] <= l && nsensors < 16; k++) {
			struct sensor *s = &sensors[nsensors++];
			size_t tl = v[i + 1] < 16 ? v[i + 1] : 16;
			memset(s, 0, sizeof(*s));
			s->id = v[i];
			memcpy(s->type, v + i + 2, tl);
			say("sensors: number %u is %s", s->id, s->type);
			i += 2 + v[i + 1];
		}
		for (unsigned k = 0; k < nsensors; k++) {
			ask(SMGR_ONE, &sensors[k].id, 1);
		}
	} else if (id == SMGR_ONE && (v = tlv(d, n, 3, &l)) != NULL && l >= 1) {
		size_t i = 1;
		for (unsigned k = 0; k < v[0] && i + 3 <= l; k++) {
			uint8_t sid = v[i], kind = v[i + 1], a = v[i + 2];
			if (i + 4 + a > l || i + 4 + a + v[i + 3 + a] + 18 > l) {
				break;
			}
			uint8_t b = v[i + 3 + a];
			const uint8_t *e = v + i + 4 + a + b;
			struct sensor *s = sensor(sid);
			say("sensors: %u.%u %.*s of %.*s: at most %u Hz, %u uA, range 0x%x, step 0x%x", sid, kind, a, v + i + 3, b,
			    v + i + 4 + a, g16(e + 4), g16(e + 8), g32(e + 10), g32(e + 14));
			if (s != NULL && kind == 0) {
				s->rate = g16(e + 4);
				for (unsigned j = 0; j < NSERVICES; j++) {
					if (strcmp(services[j].type, s->type) == 0) {
						services[j].hz = 0;
						run(&services[j]);      /* wanted before it was there */
					}
				}
			}
			i += 4 + a + b + 18;
		}
	} else if (id == SMGR_BUFFER) {
		v = tlv(d, n, 0x11, &l);
		if (show) {
			say("sensors: reports asked for: %d", v == NULL ? -1 : v[0]);
		}
	} else if (id == SMGR_REPORT && (v = tlv(d, n, 1, &l)) != NULL && l >= 1) {
		struct sensor *s = sensor(v[0] & 0x3f);
		uint8_t report = v[0] & 0xc0;
		v = tlv(d, n, 3, &l);
		if (s == NULL || v == NULL) {
			return;
		}
		for (unsigned k = 0; k < v[0] && 1 + 16 * (k + 1) <= l; k++) {
			const uint8_t *x = v + 1 + 16 * k;
			if (show && s->reports < 40) {
				say("%s: %.4f %.4f %.4f (%u %u %u)", s->type, (int32_t)g32(x) / 65536.0, (int32_t)g32(x + 4) / 65536.0,
				    (int32_t)g32(x + 8) / 65536.0, x[12], x[13], g16(x + 14));
			}
			s->reports++;
			for (unsigned j = 0; j < NSERVICES; j++) {
				if (services[j].report == report && strcmp(services[j].type, s->type) == 0) {
					int32_t q[3] = { (int32_t)g32(x), (int32_t)g32(x + 4), (int32_t)g32(x + 8) };
					give(&services[j], q);
				}
			}
		}
		if (report == 0xc0) {
			steps_send();
			clocks_send();                          /* once a second, with the package that comes anyway */
		}
	}
}

static void *
receive(void *arg)
{
	(void)arg;
	struct ctl_info ci = { .ctl_name = "com.sweet.qrtr" };
	struct sockaddr_ctl a = { .sc_len = sizeof(a), .sc_family = PF_SYSTEM, .ss_sysaddr = AF_SYS_CONTROL };
	int f = open("/private/var/sweet-sns.reg", O_RDONLY);
	ssize_t got = f < 0 ? -1 : read(f, reg, sizeof(reg));
	reg_n = got > 0 ? (uint32_t)got : 0;
	say("registry file: %u bytes", reg_n);
	if (reg_n == 0) {
		sleep(60);              /* launchd would start it again at once */
		exit(1);
	}
	close(f);
	port = socket(PF_SYSTEM, SOCK_DGRAM, SYSPROTO_CONTROL);
	if (port < 0 || ioctl(port, CTLIOCGINFO, &ci) != 0 || (a.sc_id = ci.ctl_id, connect(port, (struct sockaddr *)&a, sizeof(a)) != 0)) {
		say("no message socket: %d", errno);
		sleep(60);
		exit(1);
	}
	(void)tell(K_SERVER, REG_SERVICE, REG_INSTANCE, NULL, 0);
	for (unsigned i = 0; i < NSERVICES; i++) {
		if (services[i].usage >> 16 == 0xffff) {
			continue;
		}
		if (!tell(K_SENSOR, services[i].usage, 0, services[i].product, strlen(services[i].product))) {
			say("%s: iOS did not take it", services[i].product);
		}
	}
	for (;;) {
		uint8_t b[4096];
		ssize_t n = recv(port, b, sizeof(b), 0);
		uint32_t h[4];
		if (n <= 0) {
			say("the socket ended: %d", errno);
			sleep(5);
			exit(1);
		}
		if (n < 16) {
			continue;
		}
		memcpy(h, b, 16);
		if (h[0] == K_SERVER && h[1] == SMGR_SERVICE) {
			say("the sensor manager is there: instance 0x%x, port %u", h[2], h[3]);
			smgr = h[3];
			ask(SMGR_ALL, NULL, 0);
		} else if (h[0] == K_GONE && h[1] == SMGR_SERVICE) {
			say("the sensor manager is gone");
			smgr = 0;
		} else if (h[0] == K_SENSOR) {
			for (unsigned i = 0; i < NSERVICES; i++) {
				if (services[i].usage == h[1]) {
					if (services[i].us != h[2]) {
						say("%s: iOS wants it every %u us", services[i].product, h[2]);
					}
					services[i].us = h[2];
					if (h[1] == ORIENTATION) {
						up = up_next = up_times = 0;    /* whoever asks wants to hear it */
					}
					if (h[1] == 8) {
						near = -1;
					}
					if (h[1] >> 16 == 0xff0c) {
						fused_run();
						break;
					}
					run(&services[i]);
				}
			}
		} else if (h[0] == K_DATA && n >= 16 + 7) {
			if (b[16] == 0) {
				registry(h[1], b + 16, (size_t)n - 16);
			} else if (h[1] == smgr) {
				manager(b + 16, (size_t)n - 16);
			}
		}
	}
}

int
main(int argc, char **argv)
{
	pthread_t t;
	show = argc > 1 && strcmp(argv[1], "show") == 0;
	pthread_create(&t, NULL, receive, NULL);
	for (;;) {
		pause();
	}
}
