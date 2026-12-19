/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * sensorweb - serve plots of the SensorPush, air-quality and CO2 readings.
 *
 * A single-threaded HTTP server with no dependencies beyond libc. It serves
 * one HTML page with a card per sensor: the sensor's name and latest reading
 * as the title, then one chart drawn as inline SVG. What a chart shows
 * depends on the sensor's kind:
 *  - SensorPush sensors (readings.csv): temperature on the left axis and
 *    relative humidity on the right.
 *  - The SPS30 air-quality board (air.csv): PM2.5 mass concentration on one
 *    axis that starts at zero.
 * Tiles at the top pick the range:
 *
 *   /?r=3h    every reading
 *   /?r=24h   2-minute averages   (the default)
 *   /?r=7d    15-minute averages
 *   /?r=30d   1-hour averages
 *   /?r=1y    12-hour averages
 *   /?r=all   the whole file in 12-hour averages, several per point once
 *             it spans more than MAX_BINS half-days
 *
 * Each range has at most about one point per pixel of chart width. Averaged
 * ranges also draw a faint band from each bin's lowest to highest reading,
 * so short peaks stay visible at their true height.
 *
 * A little inline JavaScript adds scrubbing: while the pointer is over a
 * chart, a crosshair marks the nearest point and the chart's title row
 * shows that point's values and time in place of the averages. Pressing the
 * battery voltage in a card's heading switches the card between its readings
 * and the voltage over time; the choice lasts for the browser session. The
 * script also reloads the page every minute.
 *
 * Build:  make  (or cc -std=gnu99 -O2 -o build/sensorweb src/sensorweb.c)
 * Run:    ./sensorweb [-f readings.csv] [-a air.csv] [-c co2.csv] [-n sensors.csv]
 *                     [-p 8080] [-b 0.0.0.0]
 *         Without -a there is no air-quality card.
 *         Listens on all interfaces by default; -b 127.0.0.1 limits it to
 *         this machine. There is no authentication.
 *
 * Data handling:
 *  - readings.csv (time,address,name,temp_c,rh_pct,rssi, as written by
 *    ht1scan, plus rows appended later by ht1fill for times when ht1scan
 *    missed a sensor, which are older than the rows before them, and rows
 *    from ht1fill with a seventh field, battery_v; a sensor's newest
 *    battery voltage is shown in its card heading, and all of them are kept
 *    for its voltage chart) and
 *    air.csv (time,pm1,pm2_5,pm4,pm10,temp_c,pressure_hpa,rh_pct, as
 *    written by sps30log; only pm2_5 is plotted) are append-only. Rows may
 *    come in any time order. Each is read whole at startup; each connection then
 *    reads only the lines appended since. If a file is replaced or shrinks,
 *    it is read again from scratch.
 *  - Every sensor has up to two series, a and b, stored the same way.
 *  - Per sensor: a ring of the last RAW_CAP readings (3h), fixed ring
 *    buffers of bins for 24h, 7d and 30d, and one bin per half-day for the
 *    whole history (1y, all), which grows by about 15 KB per year. A bin
 *    holds the sum, count, minimum and maximum of its readings.
 *  - ht1scan writes a row only when a value changes, so a steady sensor
 *    leaves empty bins (sps30log writes one row a minute); the last average is carried across up to CARRY_SECS
 *    of empty bins before the line shows a gap.
 *  - A card is a name: the readings logged under that name, by whichever
 *    sensors logged them. Temperature/humidity sensors and the CO2 meter
 *    share a card when their names match (the CO2 curve then comes from
 *    the meter alone); the air-quality card is separate. Renaming a sensor
 *    in sensors.csv moves only its next readings to the new name. Cards
 *    whose name is not in sensors.csv (-n) go in a collapsed "Former
 *    names" section at the bottom of the page.
 *  - A reading may lack some of its card's series (an HT1 reading has no
 *    CO2); each series keeps its own count, so a missing value is a gap.
 *  - All arithmetic is integer (values in hundredths), so no FPU is needed.
 */

#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <limits.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#define MAX_SENSORS 64
#define CARRY_SECS  1800
#define GAP         INT_MIN
#define RAW_SECS    (3L * 3600)
#define RAW_CAP     1024                /* readings kept for the 3h range */
#define RING_SECS   (30L * 86400)       /* older rows only feed half-day bins */
#define HALF_SECS   43200
#define MAX_BINS    732                 /* bins per chart for 1y and all */
#define MAX_POINTS  (2 * RAW_CAP)       /* raw readings plus gap markers */

enum { R3H, R24H, R7D, R30D, R1Y, RALL, NRANGES };
enum { KIND_RAW, KIND_RING, KIND_HALF };

struct range {
	const char *key;     /* query value */
	const char *label;   /* tile text */
	int kind;
	int secs;            /* bin width (ring ranges) */
	int nbins;           /* bins in the window (ring ranges, 1y) */
};

static const struct range ranges[NRANGES] = {
	{ "3h", "3H", KIND_RAW, 0, 0 },
	{ "24h", "24H", KIND_RING, 120, 720 },
	{ "7d", "7D", KIND_RING, 900, 672 },
	{ "30d", "30D", KIND_RING, 3600, 720 },
	{ "1y", "1Y", KIND_HALF, HALF_SECS, 732 },
	{ "all", "ALL", KIND_HALF, HALF_SECS, 0 },
};

#define NRINGS 3                        /* rings for R24H, R7D, R30D */
#define RING_OF(r) ((r) - R24H)

/*
 * Chart geometry in SVG user units. Sized near a desktop card's width, so
 * text there shows at about its CSS size; narrower screens scale the whole
 * chart down and the stylesheet enlarges the chart text to compensate.
 */
#define CW 560                          /* total width */
#define CH 400                          /* total height */
#define PL 52                           /* plot left (temperature labels) */
#define PR 52                           /* right margin (humidity labels) */
#define PT 32                           /* plot top (title above) */
#define PB 28                           /* bottom margin (x labels) */
#define PW (CW - PL - PR)
#define PH (CH - PT - PB)

#define MAXSER 3                        /* series per sensor */

/* Sums, counts and extremes of each series' values in some readings. */
struct agg {
	int64_t sum[MAXSER];
	uint32_t n;                  /* readings */
	uint32_t cnt[MAXSER];        /* readings that had each series */
	int32_t min[MAXSER], max[MAXSER];
};

struct bin {
	int32_t id;          /* time / bin width; a slot is valid only if it matches */
	struct agg a;
};

struct raw {
	time_t t;
	int32_t v[MAXSER];
};

/*
 * What a sensor measures, and how its chart is labelled and drawn. Series
 * a has the left axis, b the right one, and c a second axis right of b.
 */
struct kind {
	const char *css;             /* card class, which sets the series colours */
	const char *aria;            /* chart description */
	int nseries;                 /* 1 to MAXSER */
	int zero;                    /* series a's axis includes zero */
	const char *name[MAXSER];    /* written before values; NULL for none */
	const char *unit[MAXSER];    /* written after values */
	const char *column[MAXSER];  /* averages-table headings */
	int dec[MAXSER];             /* decimals shown */
	int min_span;                /* least extent of series a's axis, in hundredths */
	int dots;                    /* mark each reading with a dot */
};

static const struct kind kind_ht = {
	"ht", "Temperature and relative humidity", 2, 0,
	{ NULL, NULL }, { "°C", "%RH" }, { "Temp °C", "RH %" }, { 1, 1 }, 0, 0,
};

static const struct kind kind_pm = {
	"pm", "PM2.5 mass concentration", 1, 1,
	{ "PM2.5", NULL }, { "µg/m³", NULL }, { "PM2.5 µg/m³", NULL }, { 1 }, 0, 0,
};

static const struct kind kind_co2 = {
	"co2", "Temperature, relative humidity and CO2", 3, 0,
	{ NULL, NULL, "CO₂" }, { "°C", "%RH", "ppm" }, { "Temp °C", "RH %", "CO₂ ppm" }, { 1, 1, 0 }, 0, 0,
};

static const struct kind kind_volt = {
	"volt", "Battery voltage", 1, 0,
	{ NULL }, { "V" }, { "Battery V" }, { 2 }, 10, 1,
};

static const char series_id[MAXSER] = { 'a', 'b', 'c' };

struct source;

/* A battery voltage reading. */
struct volt {
	time_t t;
	int v;               /* hundredths of a volt */
};

struct sensor {
	const struct kind *kind;
	char name[64];       /* the name its readings were logged under */
	time_t last_time;
	int last_v[MAXSER];  /* newest value of each series, GAP if none */
	int last_sp;         /* the newest reading came from readings.csv */
	struct volt *volts;  /* battery voltages in time order */
	int nvolts, capvolts;
	struct bin *rings[NRINGS];
	struct raw raw[RAW_CAP];
	int raw_head, raw_n;
	struct agg *half;    /* half[i] is half-day h0 + i */
	int32_t h0;
	int nhalf, caphalf;
};

static struct sensor *sensors[MAX_SENSORS];
static int nsensors;

/* An input file, its read position, and the parser for its lines. */
struct source {
	const char *path;    /* NULL: not used */
	void (*ingest)(struct source *src, char *line, time_t now);
	long offset;         /* -1: not read yet */
	dev_t dev;
	ino_t ino;
};

static void ingest_ht(struct source *src, char *line, time_t now);
static void ingest_air(struct source *src, char *line, time_t now);
static void ingest_co2(struct source *src, char *line, time_t now);

enum { SRC_HT, SRC_AIR, SRC_CO2, NSOURCES };

static struct source sources[NSOURCES] = {
	{ "readings.csv", ingest_ht, -1, 0, 0 },
	{ NULL, ingest_air, -1, 0, 0 },
	{ NULL, ingest_co2, -1, 0, 0 },
};

/* ---- calendar --------------------------------------------------------- */

/* Day number of a calendar date, counted from 1970-01-01 (proleptic Gregorian). */
static int32_t days_from_civil(int y, int m, int d)
{
	int era, yoe, doy, doe;

	y -= m <= 2;
	era = (y >= 0 ? y : y - 399) / 400;
	yoe = y - era * 400;
	doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return (int32_t)era * 146097 + doe - 719468;
}

static void civil_from_days(int32_t z, int *y, int *m, int *d)
{
	int era, doe, yoe, doy, mp;

	z += 719468;
	era = (z >= 0 ? z : z - 146096) / 146097;
	doe = z - era * 146097;
	yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
	doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
	mp = (5 * doy + 2) / 153;
	*d = doy - (153 * mp + 2) / 5 + 1;
	*m = mp < 10 ? mp + 3 : mp - 9;
	*y = yoe + era * 400 + (*m <= 2);
}

/* Half-day number (2 per local calendar day; odd = afternoon) of t. */
static int32_t local_half(time_t t)
{
	struct tm tm;

	localtime_r(&t, &tm);
	return days_from_civil(tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday) * 2 + (tm.tm_hour >= 12);
}

/* Local time at which half-day h starts. */
static time_t half_start(int32_t h)
{
	struct tm tm;
	int y, m, d;

	civil_from_days(h / 2, &y, &m, &d);
	memset(&tm, 0, sizeof tm);
	tm.tm_year = y - 1900;
	tm.tm_mon = m - 1;
	tm.tm_mday = d;
	tm.tm_hour = h % 2 ? 12 : 0;
	tm.tm_isdst = -1;
	return mktime(&tm);
}

/* ---- CSV parsing ------------------------------------------------------ */

/* Splits a CSV line in place into at most max fields; handles quoted fields. */
static int split_csv(char *s, char **f, int max)
{
	int n = 0;

	while (n < max) {
		if (*s == '"') {
			char *out = ++s;
			f[n++] = out;
			while (*s) {
				if (*s == '"') {
					if (s[1] == '"') {
						*out++ = '"';
						s += 2;
						continue;
					}
					s++;
					break;
				}
				*out++ = *s++;
			}
			*out = '\0';
			if (*s != ',')
				break;
			s++;
		} else {
			f[n++] = s;
			while (*s && *s != ',' && *s != '\n' && *s != '\r')
				s++;
			if (*s != ',') {
				*s = '\0';
				break;
			}
			*s++ = '\0';
		}
	}
	return n;
}

/*
 * Parses local time "YYYY-MM-DDTHH:MM:SS" into a timestamp and a half-day
 * number. mktime() is called once per distinct hour; rows within the same
 * hour reuse its result.
 */
static int parse_time(const char *s, time_t *out, int32_t *half)
{
	static char hour_key[14];
	static time_t hour_base = (time_t)-1;
	int y, mo, d, h, mi, se;

	if (sscanf(s, "%4d-%2d-%2dT%2d:%2d:%2d", &y, &mo, &d, &h, &mi, &se) != 6)
		return 0;
	if (hour_base == (time_t)-1 || memcmp(s, hour_key, 13) != 0) {
		struct tm tm;

		memset(&tm, 0, sizeof tm);
		tm.tm_year = y - 1900;
		tm.tm_mon = mo - 1;
		tm.tm_mday = d;
		tm.tm_hour = h;
		tm.tm_isdst = -1;
		hour_base = mktime(&tm);
		if (hour_base == (time_t)-1)
			return 0;
		memcpy(hour_key, s, 13);
	}
	*out = hour_base + mi * 60 + se;
	*half = days_from_civil(y, mo, d) * 2 + (h >= 12);
	return 1;
}

/* Parses a decimal such as "-12.3" or "57.08" into hundredths, within int32. */
static int parse_centi(const char *s, int *out)
{
	long v = 0;
	int neg = 0, digits = 0, i;

	if (*s == '-') {
		neg = 1;
		s++;
	}
	while (*s >= '0' && *s <= '9' && v < 10000000) {
		v = v * 10 + (*s++ - '0');
		digits++;
	}
	if (!digits)
		return 0;
	v *= 100;
	if (*s == '.') {
		s++;
		for (i = 0; i < 2 && *s >= '0' && *s <= '9'; i++)
			v += (*s++ - '0') * (i == 0 ? 10 : 1);
	}
	if (neg)
		v = -v;
	if (v < -INT32_MAX || v > INT32_MAX)
		return 0;
	*out = (int)v;
	return 1;
}

/* ---- ingest ----------------------------------------------------------- */

/* Drops every card and marks every file unread. */
static void reset_all(void)
{
	int i, k;

	for (i = 0; i < nsensors; i++) {
		for (k = 0; k < NRINGS; k++)
			free(sensors[i]->rings[k]);
		free(sensors[i]->half);
		free(sensors[i]->volts);
		free(sensors[i]);
	}
	nsensors = 0;
	for (i = 0; i < NSOURCES; i++)
		sources[i].offset = -1;
}

/*
 * The card for `name` that can hold readings of `kind`: air quality has
 * cards of its own; temperature/humidity readings and CO2-meter readings
 * share one, which takes the CO2 kind once it has a CO2-meter reading.
 */
static struct sensor *get_sensor(const struct kind *kind, const char *name)
{
	struct sensor *s;
	int i, k;

	for (i = 0; i < nsensors; i++) {
		s = sensors[i];
		if (strcmp(s->name, name) != 0 || (s->kind == &kind_pm) != (kind == &kind_pm))
			continue;
		if (kind->nseries > s->kind->nseries)
			s->kind = kind;
		return s;
	}
	if (nsensors == MAX_SENSORS || !(s = calloc(1, sizeof *s)))
		return NULL;
	for (k = 0; k < NRINGS; k++) {
		s->rings[k] = calloc((size_t)ranges[R24H + k].nbins, sizeof *s->rings[k]);
		if (!s->rings[k]) {
			while (k--)
				free(s->rings[k]);
			free(s);
			return NULL;
		}
	}
	s->kind = kind;
	snprintf(s->name, sizeof s->name, "%s", name);
	for (k = 0; k < MAXSER; k++)
		s->last_v[k] = GAP;
	sensors[nsensors++] = s;
	return s;
}

/* v: MAXSER values, GAP for a series the reading lacks */
static void agg_add(struct agg *g, const int *v)
{
	int i;

	if (g->n == UINT32_MAX)
		return;
	for (i = 0; i < MAXSER; i++) {
		if (v[i] == GAP)
			continue;
		if (g->cnt[i] == 0 || v[i] < g->min[i])
			g->min[i] = v[i];
		if (g->cnt[i] == 0 || v[i] > g->max[i])
			g->max[i] = v[i];
		g->sum[i] += v[i];
		g->cnt[i]++;
	}
	g->n++;
}

static void agg_merge(struct agg *a, const struct agg *b)
{
	int i;

	if (!b->n)
		return;
	if (!a->n) {
		*a = *b;
		return;
	}
	for (i = 0; i < MAXSER; i++) {
		if (!b->cnt[i])
			continue;
		if (!a->cnt[i] || b->min[i] < a->min[i]) a->min[i] = b->min[i];
		if (!a->cnt[i] || b->max[i] > a->max[i]) a->max[i] = b->max[i];
		a->sum[i] += b->sum[i];
		a->cnt[i] += b->cnt[i];
	}
	a->n += b->n;
}

static void add_ring(struct sensor *s, time_t t, const int *v)
{
	int k;

	for (k = 0; k < NRINGS; k++) {
		const struct range *rg = &ranges[R24H + k];
		int32_t id = (int32_t)(t / rg->secs);
		struct bin *bn = &s->rings[k][id % rg->nbins];

		if (bn->id > id)
			continue;       /* older than this ring reaches back */
		if (bn->id != id) {
			memset(bn, 0, sizeof *bn);
			bn->id = id;
		}
		agg_add(&bn->a, v);
	}
}

/* Adds a reading to half-day h, growing the half-day array as needed. */
static void add_half(struct sensor *s, int32_t h, const int *v)
{
	if (s->nhalf == 0) {
		s->h0 = h;
	} else if (h < s->h0) {
		int shift = s->h0 - h;
		if (s->nhalf + shift > s->caphalf) {
			struct agg *nh = realloc(s->half, (size_t)(s->nhalf + shift + 64) * sizeof *nh);
			if (!nh)
				return;
			s->half = nh;
			s->caphalf = s->nhalf + shift + 64;
		}
		memmove(s->half + shift, s->half, (size_t)s->nhalf * sizeof *s->half);
		memset(s->half, 0, (size_t)shift * sizeof *s->half);
		s->nhalf += shift;
		s->h0 = h;
	}
	if (h - s->h0 >= s->nhalf) {
		int need = h - s->h0 + 1;
		if (need > s->caphalf) {
			int cap = need + need / 2 + 64;
			struct agg *nh = realloc(s->half, (size_t)cap * sizeof *nh);
			if (!nh)
				return;
			s->half = nh;
			s->caphalf = cap;
		}
		memset(s->half + s->nhalf, 0, (size_t)(need - s->nhalf) * sizeof *s->half);
		s->nhalf = need;
	}
	agg_add(&s->half[h - s->h0], v);
}

/*
 * Adds a reading to the raw ring, keeping the ring in time order: readings
 * filled in later by ht1fill arrive after newer ones.
 */
static void add_raw(struct sensor *s, time_t t, const int *v)
{
	int i, k;

	if (s->raw_n == RAW_CAP) {
		if (t < s->raw[s->raw_head].t)
			return;
		s->raw_head = (s->raw_head + 1) % RAW_CAP;
		s->raw_n--;
	}
	for (i = s->raw_n++; i > 0 && s->raw[(s->raw_head + i - 1) % RAW_CAP].t > t; i--)
		s->raw[(s->raw_head + i) % RAW_CAP] = s->raw[(s->raw_head + i - 1) % RAW_CAP];
	s->raw[(s->raw_head + i) % RAW_CAP].t = t;
	for (k = 0; k < MAXSER; k++)
		s->raw[(s->raw_head + i) % RAW_CAP].v[k] = v[k];
}

/* Adds one reading (time t in half-day h) to sensor s. */
/* v holds MAXSER values, GAP for those the reading lacks. */
static void add_reading(struct sensor *s, time_t t, int32_t h, const int *v, time_t now)
{
	int k;

	if (t >= s->last_time) {
		s->last_time = t;
		for (k = 0; k < MAXSER; k++)
			if (v[k] != GAP)
				s->last_v[k] = v[k];
	}
	add_half(s, h, v);
	if (t >= now - RING_SECS)
		add_ring(s, t, v);
	if (t >= now - RAW_SECS)
		add_raw(s, t, v);
}

/* Adds a battery voltage, keeping the array in time order. */
static void add_volt(struct sensor *s, time_t t, int volt)
{
	int i;

	if (s->nvolts == s->capvolts) {
		int cap = s->capvolts * 2 + 64;
		struct volt *nv = realloc(s->volts, (size_t)cap * sizeof *nv);
		if (!nv)
			return;
		s->volts = nv;
		s->capvolts = cap;
	}
	for (i = s->nvolts++; i > 0 && s->volts[i - 1].t > t; i--)
		s->volts[i] = s->volts[i - 1];
	s->volts[i].t = t;
	s->volts[i].v = volt;
}

/* readings.csv: time,address,name,temp_c,rh_pct,rssi[,battery_v] */
static void ingest_ht(struct source *src, char *line, time_t now)
{
	char *fld[7];
	struct sensor *s;
	time_t t;
	int32_t h;
	int n, v[MAXSER] = { 0, 0, GAP }, volt;

	if ((n = split_csv(line, fld, 7)) < 5 || !parse_time(fld[0], &t, &h))
		return;
	if (!parse_centi(fld[3], &v[0]) || !parse_centi(fld[4], &v[1]))
		return;
	if (v[0] < -4000)               /* below the sensors' range: not a measurement */
		return;
	(void)src;
	s = get_sensor(&kind_ht, fld[2][0] ? fld[2] : fld[1]);
	if (!s)
		return;
	if (t >= s->last_time)
		s->last_sp = 1;
	add_reading(s, t, h, v, now);
	if (n >= 7 && parse_centi(fld[6], &volt))
		add_volt(s, t, volt);
}

/* air.csv: time,pm1,pm2_5,pm4,pm10,temp_c,pressure_hpa,rh_pct; one sensor */
static void ingest_air(struct source *src, char *line, time_t now)
{
	char *fld[8];
	struct sensor *s;
	time_t t;
	int32_t h;
	int v[MAXSER] = { 0, GAP, GAP };

	(void)src;
	if (split_csv(line, fld, 8) < 3 || !parse_time(fld[0], &t, &h) || !parse_centi(fld[2], &v[0]))
		return;
	s = get_sensor(&kind_pm, "Air quality");
	if (s)
		add_reading(s, t, h, v, now);
}

/* co2.csv: time,temp_c,rh_pct,co2_ppm[,name]; rows without a name are "CO₂ meter" */
static void ingest_co2(struct source *src, char *line, time_t now)
{
	char *fld[5];
	int n;
	struct sensor *s;
	time_t t;
	int32_t h;
	int v[MAXSER];

	if ((n = split_csv(line, fld, 5)) < 4 || !parse_time(fld[0], &t, &h) || !parse_centi(fld[1], &v[0]) ||
	    !parse_centi(fld[2], &v[1]) || !parse_centi(fld[3], &v[2]))
		return;
	(void)src;
	s = get_sensor(&kind_co2, n == 5 && fld[4][0] ? fld[4] : "CO₂ meter");
	if (!s)
		return;
	if (t >= s->last_time)
		s->last_sp = 0;
	add_reading(s, t, h, v, now);
}

/*
 * Brings the data up to date with one input file: reads complete lines
 * appended since the last call. When the file is replaced or shorter than
 * the saved position, every card is dropped and every file is read again
 * (a card can hold readings from several files); returns 1 then, -1 if
 * the file is unreadable, else 0.
 */
static int update_source(struct source *src, time_t now)
{
	char line[512];
	struct stat st;
	FILE *f;

	if (stat(src->path, &st) != 0)
		return -1;
	if (src->offset >= 0 && (st.st_dev != src->dev || st.st_ino != src->ino || st.st_size < src->offset)) {
		reset_all();
		return 1;
	}
	if (src->offset >= 0 && st.st_size == src->offset)
		return 0;

	f = fopen(src->path, "r");
	if (!f)
		return -1;
	if (src->offset < 0) {
		src->dev = st.st_dev;
		src->ino = st.st_ino;
	} else {
		fseek(f, src->offset, SEEK_SET);
	}
	src->offset = ftell(f);

	while (fgets(line, sizeof line, f)) {
		size_t len = strlen(line);

		if (len && line[len - 1] != '\n') {
			int c;
			if (feof(f))
				break;          /* incomplete last line: read it next time */
			while ((c = fgetc(f)) != EOF && c != '\n')
				;               /* overlong line: skip it */
			src->offset = ftell(f);
			continue;
		}
		src->ingest(src, line, now);
		src->offset = ftell(f);
	}
	fclose(f);
	return 0;
}

/* Updates every input file; returns the first one that is unreadable, or NULL. */
static const struct source *update(time_t now)
{
	const struct source *bad = NULL;
	int i;

	int pass, again = 1;

	for (pass = 0; pass < 3 && again; pass++) {
		again = 0;
		bad = NULL;
		for (i = 0; i < NSOURCES && !again; i++) {
			int r = sources[i].path ? update_source(&sources[i], now) : 0;

			if (r == 1)
				again = 1;
			else if (r < 0 && !bad)
				bad = &sources[i];
		}
	}
	return bad;
}

/* ---- series ----------------------------------------------------------- */

/* What one page plots: the window [start, start + span) and how it is binned. */
struct view {
	int r;
	time_t start;
	long span;           /* seconds */
	long width;          /* seconds per bin; 0 for raw readings */
	int n;               /* bins (binned ranges) */
	int32_t first_id;    /* ring ranges: id of the first bin */
	int32_t h0;          /* half-day ranges: half-day of the first bin */
	int group;           /* half-day ranges: half-days per bin */
};

/*
 * Points to plot. x is seconds from the view start (a bin's centre); a GAP
 * in t breaks the line. Band values are GAP where a bin had no readings. A
 * point with `edge` set only carries the line to the side of the plot: it has
 * no dot and scrubbing skips it.
 */
static struct {
	int n;
	long x[MAX_POINTS];
	char edge[MAX_POINTS];
	int v[MAXSER][MAX_POINTS];
	int lo[MAXSER][MAX_POINTS], hi[MAXSER][MAX_POINTS];
} pts;

static int avg_of(int64_t sum, long n)
{
	return (int)((sum + (sum >= 0 ? n / 2 : -(n / 2))) / n);
}

/* v: MAXSER values (GAP where missing), or NULL for a gap in all */
static void push(long x, const int *v, const struct agg *g)
{
	int i = pts.n++, k;

	pts.x[i] = x;
	pts.edge[i] = 0;
	for (k = 0; k < MAXSER; k++) {
		pts.v[k][i] = v ? v[k] : GAP;
		pts.lo[k][i] = g && g->cnt[k] ? g->min[k] : GAP;
		pts.hi[k][i] = g && g->cnt[k] ? g->max[k] : GAP;
	}
}

/* Raw readings in the view; a gap longer than CARRY_SECS breaks the line. */
static void build_raw(const struct sensor *s, const struct view *v)
{
	time_t prev = 0;
	int i;

	pts.n = 0;
	for (i = 0; i < s->raw_n; i++) {
		const struct raw *e = &s->raw[(s->raw_head + i) % RAW_CAP];

		if (e->t < v->start || e->t > v->start + v->span)
			continue;
		if (pts.n && e->t - prev > CARRY_SECS)
			push((long)(prev - v->start), NULL, NULL);
		push((long)(e->t - v->start), e->v, NULL);
		prev = e->t;
	}
}

/* Bin averages and ranges; empty bins carry the last average for CARRY_SECS. */
static void build_bins(const struct sensor *s, const struct view *v)
{
	int i, k, carry_max = (int)(CARRY_SECS / v->width), carry[MAXSER], last[MAXSER], out[MAXSER];

	if (carry_max < 1)
		carry_max = 1;
	for (k = 0; k < MAXSER; k++)
		carry[k] = INT_MAX / 2;
	pts.n = 0;
	for (i = 0; i < v->n; i++) {
		struct agg a;

		memset(&a, 0, sizeof a);
		if (ranges[v->r].kind == KIND_HALF) {
			int32_t h;
			for (h = v->h0 + (int32_t)i * v->group; h < v->h0 + (int32_t)(i + 1) * v->group; h++)
				if (h >= s->h0 && h < s->h0 + s->nhalf)
					agg_merge(&a, &s->half[h - s->h0]);
		} else {
			const struct range *rg = &ranges[v->r];
			int32_t id = v->first_id + i;
			const struct bin *b = &s->rings[RING_OF(v->r)][id % rg->nbins];
			if (b->id == id)
				a = b->a;
		}
		for (k = 0; k < MAXSER; k++) {
			if (a.cnt[k]) {
				last[k] = avg_of(a.sum[k], (long)a.cnt[k]);
				carry[k] = 0;
			} else {
				carry[k]++;
			}
			out[k] = carry[k] <= carry_max ? last[k] : GAP;
		}
		push(i * v->width + v->width / 2, out, a.n ? &a : NULL);
	}
}

static void push_edge(long x, int volt)
{
	int val[MAXSER] = { volt, GAP, GAP };

	push(x, val, NULL);
	pts.edge[pts.n - 1] = 1;
}

/*
 * Battery voltages in the view. If v->width is 0, single readings, with the
 * line running in from the reading before the view and on at the newest
 * voltage to the view's end; else the average and range of each bin that
 * has any.
 */
static void build_volts(const struct sensor *s, const struct view *v)
{
	struct agg a;
	long bin = -1;
	int i;

	pts.n = 0;
	memset(&a, 0, sizeof a);
	for (i = 0; i < s->nvolts && pts.n < MAX_POINTS - 2; i++) {
		int val[MAXSER] = { s->volts[i].v, GAP, GAP };
		long x = (long)(s->volts[i].t - v->start), b;

		if (x < 0 || x > v->span)
			continue;
		if (!v->width) {
			if (!pts.n && i > 0) {
				const struct volt *p = &s->volts[i - 1];
				long x0 = (long)(p->t - v->start);

				push_edge(0, p->v + (int)((val[0] - p->v) * -x0 / (x - x0)));
			}
			push(x, val, NULL);
			continue;
		}
		b = x / v->width < v->n ? x / v->width : v->n - 1;
		if (b != bin && a.n) {
			int avg[MAXSER] = { avg_of(a.sum[0], (long)a.n), GAP, GAP };

			push(bin * v->width + v->width / 2, avg, &a);
			memset(&a, 0, sizeof a);
		}
		bin = b;
		agg_add(&a, val);
	}
	if (a.n) {
		int avg[MAXSER] = { avg_of(a.sum[0], (long)a.n), GAP, GAP };

		push(bin * v->width + v->width / 2, avg, &a);
	}
	if (!v->width && s->nvolts) {
		int newest = s->volts[s->nvolts - 1].v;

		if (!pts.n)
			push_edge(0, newest);
		push_edge(v->span, newest);
	}
}

/* ---- output helpers --------------------------------------------------- */

static void esc(FILE *o, const char *s)
{
	for (; *s; s++) {
		switch (*s) {
		case '&': fputs("&amp;", o); break;
		case '<': fputs("&lt;", o); break;
		case '>': fputs("&gt;", o); break;
		case '"': fputs("&quot;", o); break;
		case '\'': fputs("&#39;", o); break;
		default: fputc(*s, o);
		}
	}
}

/* Prints hundredths with the given number of decimals (0..2), rounding. */
static void centi(FILE *o, int v, int dec)
{
	int neg = v < 0, scale = dec == 0 ? 100 : dec == 1 ? 10 : 1;
	long a = neg ? -(long)v : v;

	a = (a + scale / 2) / scale;
	if (neg && a)
		fputc('-', o);
	if (dec == 0)
		fprintf(o, "%ld", a);
	else if (dec == 1)
		fprintf(o, "%ld.%ld", a / 10, a % 10);
	else
		fprintf(o, "%ld.%02ld", a / 100, a % 100);
}

/* Narrow no-break space: separates a number from its unit. */
#define NNBSP "\xe2\x80\xaf"

/* Writes series i of kind kd as "[name ]prefix value unit", e.g. "avg 16.5 °C"; GAP as "–". */
static void quantity(FILE *o, const struct kind *kd, int i, const char *prefix, int v)
{
	if (v == GAP) {
		if (kd->name[i]) {
			esc(o, kd->name[i]);
			fputc(' ', o);
		}
		fputs(prefix, o);
		fputs("–", o);
		return;
	}
	if (kd->name[i]) {
		esc(o, kd->name[i]);
		fputc(' ', o);
	}
	fputs(prefix, o);
	centi(o, v, kd->dec[i]);
	fputs(NNBSP, o);
	esc(o, kd->unit[i]);
}

static long floor_div(long a, long b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }
static long ceil_div(long a, long b) { return -floor_div(-a, b); }

static const char *const month_abbr[12] = {
	"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
};

/*
 * Whether local time tm gets an x-axis tick for range r, and its label:
 * 3h every half hour, 24h every 3 hours, 7d every midnight, 30d every
 * Monday midnight.
 */
static int x_tick(int r, const struct tm *tm, char *label, size_t size)
{
	if (r == R3H)
		return tm->tm_min % 30 == 0 ? (int)strftime(label, size, "%H:%M", tm) : 0;
	if (tm->tm_min != 0)
		return 0;
	if (r == R24H) {
		if (tm->tm_hour % 3)
			return 0;
		return (int)strftime(label, size, "%H:00", tm);
	}
	if (tm->tm_hour != 0)
		return 0;
	if (r == R7D)
		return (int)strftime(label, size, "%a %d", tm);
	if (tm->tm_wday != 1)
		return 0;
	return (int)strftime(label, size, "%b %d", tm);
}

static void x_tick_mark(FILE *o, long px, const char *label)
{
	fprintf(o, "<line class=\"tk\" x1=\"%ld\" x2=\"%ld\" y1=\"%d\" y2=\"%d\"/>",
	        px, px, PT + PH, PT + PH + 4);
	fprintf(o, "<text class=\"ax\" x=\"%ld\" y=\"%d\">%s</text>", px, CH - 4, label);
}

static long plot_x(const struct view *v, long secs)
{
	return PL + secs * PW / v->span;
}

static void x_ticks(FILE *o, const struct view *v)
{
	if (ranges[v->r].kind == KIND_HALF) {
		/* first of each month (year in January); only 1 January past 400 days */
		int32_t span = (int32_t)v->n * v->group, h;

		for (h = v->h0 + (v->h0 & 1); h <= v->h0 + span; h += 2) {
			char label[16];
			int y, m, d;

			civil_from_days(h / 2, &y, &m, &d);
			if (d != 1 || (span > 800 && m != 1))
				continue;
			if (m == 1)
				snprintf(label, sizeof label, "%d", y);
			else
				snprintf(label, sizeof label, "%s", month_abbr[m - 1]);
			x_tick_mark(o, PL + (long)(h - v->h0) * PW / span, label);
		}
		return;
	}
	{
		/* half-hour steps so local hours and midnights are found in any time zone */
		time_t h, end = v->start + v->span;

		for (h = v->start - v->start % 1800 + 1800; h <= end; h += 1800) {
			struct tm tm;
			char label[16];

			localtime_r(&h, &tm);
			if (x_tick(v->r, &tm, label, sizeof label))
				x_tick_mark(o, plot_x(v, (long)(h - v->start)), label);
		}
	}
}

struct scale {
	long y0, y1, step;
	int dec;              /* decimals for tick labels */
};

/*
 * Smallest tick step, from min_step up, at which [mn, mx] spans at most
 * max_iv intervals.
 */
static void fit_scale(int mn, int mx, long max_iv, int min_step, struct scale *sc)
{
	static const int steps[] = { 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000,
	                             100000, 200000, 500000 };
	size_t i;

	for (i = 0; i < sizeof steps / sizeof steps[0]; i++) {
		sc->step = steps[i];
		if (sc->step < min_step)
			continue;
		if (ceil_div(mx, sc->step) - floor_div(mn, sc->step) <= max_iv)
			break;
	}
	sc->y0 = floor_div(mn, sc->step) * sc->step;
	sc->y1 = ceil_div(mx, sc->step) * sc->step;
	if (sc->y1 == sc->y0) {
		sc->y0 -= sc->step;
		sc->y1 += sc->step;
	}
	sc->dec = sc->step >= 100 ? 0 : sc->step >= 10 ? 1 : 2;
}

static long scale_y(const struct scale *sc, long v)
{
	return PT + (sc->y1 - v) * PH / (sc->y1 - sc->y0);
}

/* Extent of line and band values, and the time-weighted mean of the line. */
static int stats(const int *v, const int *lo, const int *hi, int *mn, int *mx, int *avg)
{
	long sum = 0, cnt = 0;
	int i;

	*mn = INT_MAX;
	*mx = INT_MIN;
	for (i = 0; i < pts.n; i++) {
		if (v[i] == GAP)
			continue;
		if (v[i] < *mn) *mn = v[i];
		if (v[i] > *mx) *mx = v[i];
		if (lo[i] != GAP && lo[i] < *mn) *mn = lo[i];
		if (hi[i] != GAP && hi[i] > *mx) *mx = hi[i];
		sum += v[i];
		cnt++;
	}
	if (!cnt)
		return 0;
	*avg = (int)floor_div(sum * 2 + cnt, 2 * cnt);
	return 1;
}

static void line_path(FILE *o, const struct view *v, const char *cls, const int *val, const struct scale *sc)
{
	int i, pen = 0;

	fprintf(o, "<path class=\"ln %s\" d=\"", cls);
	for (i = 0; i < pts.n; i++) {
		if (val[i] == GAP) {
			pen = 0;
			continue;
		}
		fprintf(o, "%c%ld %ld", pen ? 'L' : 'M', plot_x(v, pts.x[i]), scale_y(sc, val[i]));
		pen = 1;
	}
	fputs("\"/>", o);
}

static void dots(FILE *o, const struct view *v, const int *val, const struct scale *sc)
{
	int i;

	for (i = 0; i < pts.n; i++)
		if (val[i] != GAP && !pts.edge[i])
			fprintf(o, "<circle class=\"dot\" cx=\"%ld\" cy=\"%ld\" r=\"3\"/>",
			        plot_x(v, pts.x[i]), scale_y(sc, val[i]));
}

/* Min-max band: one closed shape per run of bins that have readings. */
static void band_path(FILE *o, const struct view *v, const char *cls, const int *lo, const int *hi,
                      const struct scale *sc)
{
	int i = 0, j, k, any = 0;

	while (i < pts.n) {
		if (lo[i] == GAP) {
			i++;
			continue;
		}
		for (j = i; j < pts.n && lo[j] != GAP; j++)
			;
		if (!any) {
			fprintf(o, "<path class=\"band %s\" d=\"", cls);
			any = 1;
		}
		for (k = i; k < j; k++)
			fprintf(o, "%c%ld %ld", k == i ? 'M' : 'L', plot_x(v, pts.x[k]), scale_y(sc, hi[k]));
		for (k = j - 1; k >= i; k--)
			fprintf(o, "L%ld %ld", plot_x(v, pts.x[k]), scale_y(sc, lo[k]));
		fputc('Z', o);
		i = j;
	}
	if (any)
		fputs("\"/>", o);
}

/*
 * One chart per sensor: series a on the left axis, b on the right and c on
 * a second axis right of b, each axis's labels in its curve's colour.
 * Charts with series c are one axis column wider. The other scales use as
 * many intervals as series a's, so all ticks sit on the same grid lines.
 * Dashed lines mark each series' time-weighted mean, which the title row
 * states (c's in the middle); scrubbing replaces that row's text and shows
 * the time in the middle of the row, or at the top of the plot when c's
 * mean is there.
 */
static void chart(FILE *o, const struct view *v, const struct kind *kd)
{
	int mn[MAXSER], mx[MAXSER], avg[MAXSER], have[MAXSER], ns = kd->nseries, i;
	struct scale sc[MAXSER];
	long k, y;

	fprintf(o, "<svg class=\"chart\" viewBox=\"0 0 %d %d\" role=\"img\" aria-label=\"%s\">",
	        ns > 2 ? CW + PR : CW, CH, kd->aria);
	for (i = 0; i < ns; i++) {
		have[i] = stats(pts.v[i], pts.lo[i], pts.hi[i], &mn[i], &mx[i], &avg[i]);
		if (!have[i]) {
			mn[i] = mx[i] = 0;      /* a series with no data in the view is left out */
			avg[i] = GAP;
		}
	}
	if (!have[0]) {
		fprintf(o, "<text class=\"ax\" x=\"%d\" y=\"%d\">no data</text></svg>\n",
		        PL + PW / 2, PT + PH / 2);
		return;
	}
	if (kd->zero && mn[0] > 0)
		mn[0] = 0;
	if (mx[0] - mn[0] < kd->min_span) {
		mn[0] -= (kd->min_span - (mx[0] - mn[0])) / 2;
		mx[0] = mn[0] + kd->min_span;
	}

	fit_scale(mn[0], mx[0], 5, kd->dec[0] == 2 ? 1 : kd->dec[0] ? 10 : 100, &sc[0]);
	k = (sc[0].y1 - sc[0].y0) / sc[0].step;
	for (i = 1; i < ns; i++) {
		fit_scale(mn[i], mx[i], k, kd->dec[i] ? 10 : 100, &sc[i]);
		sc[i].y1 = sc[i].y0 + k * sc[i].step;
	}

	fprintf(o, "<text class=\"ct a\" x=\"%d\" y=\"18\">", PL);
	quantity(o, kd, 0, "avg ", avg[0]);
	fputs("</text>", o);
	if (ns > 1) {
		fprintf(o, "<text class=\"ct b ae\" x=\"%d\" y=\"18\">", PL + PW);
		quantity(o, kd, 1, "avg ", avg[1]);
		fputs("</text>", o);
	}
	if (ns > 2) {
		fprintf(o, "<text class=\"ct c am\" x=\"%d\" y=\"18\">", PL + PW / 2);
		quantity(o, kd, 2, "avg ", avg[2]);
		fputs("</text>", o);
	}
	fprintf(o, "<text class=\"ct m\" x=\"%d\" y=\"%d\"></text>", PL + PW / 2, ns > 2 ? PT + 14 : 18);

	for (y = 0; y <= k; y++) {
		long py = scale_y(&sc[0], sc[0].y0 + y * sc[0].step);
		fprintf(o, "<line class=\"gr\" x1=\"%d\" x2=\"%d\" y1=\"%ld\" y2=\"%ld\"/>", PL, PL + PW, py, py);
		fprintf(o, "<text class=\"ax ay ya\" x=\"%d\" y=\"%ld\">", PL - 6, py + 5);
		centi(o, (int)(sc[0].y0 + y * sc[0].step), sc[0].dec);
		fputs("</text>", o);
		for (i = 1; i < ns; i++) {
			if (!have[i])
				continue;
			fprintf(o, "<text class=\"ax yr y%c\" x=\"%d\" y=\"%ld\">", series_id[i],
			        PL + PW + 6 + (i - 1) * PR, py + 5);
			centi(o, (int)(sc[i].y0 + y * sc[i].step), sc[i].dec);
			fputs("</text>", o);
		}
	}
	x_ticks(o, v);

	for (i = ns - 1; i >= 0; i--) {
		char cls[2] = { series_id[i], 0 };
		if (have[i])
			band_path(o, v, cls, pts.lo[i], pts.hi[i], &sc[i]);
	}
	for (i = 0; i < ns; i++) {
		if (!have[i])
			continue;
		y = scale_y(&sc[i], avg[i]);
		fprintf(o, "<line class=\"avg %c\" x1=\"%d\" x2=\"%d\" y1=\"%ld\" y2=\"%ld\"/>",
		        series_id[i], PL, PL + PW, y, y);
		if (i > 0) {
			char cls[2] = { series_id[i], 0 };
			line_path(o, v, cls, pts.v[i], &sc[i]);
		}
	}
	line_path(o, v, "a", pts.v[0], &sc[0]);
	if (kd->dots && !v->width)
		dots(o, v, pts.v[0], &sc[0]);
	fprintf(o, "<line class=\"xh\" x1=\"0\" x2=\"0\" y1=\"%d\" y2=\"%d\" visibility=\"hidden\"/>",
	        PT, PT + PH);
	fputs("</svg>\n", o);
}

static void data_attr(FILE *o, const char *name, const int *v)
{
	int i;

	fprintf(o, " data-%s=\"", name);
	for (i = 0; i < pts.n; i++) {
		if (i)
			fputc(',', o);
		if (v[i] != GAP && !pts.edge[i])
			fprintf(o, "%d", v[i]);
	}
	fputc('"', o);
}

/* The plotted points as data attributes, from which the script scrubs. */
static void chart_data(FILE *o, const struct view *v, const struct kind *kd)
{
	int j, k;

	fprintf(o, " data-start=\"%ld\" data-span=\"%ld\" data-w=\"%ld\" data-x=\"",
	        (long)v->start, v->span, v->width);
	for (j = 0; j < pts.n; j++)
		fprintf(o, j ? ",%ld" : "%ld", pts.x[j]);
	fputc('"', o);
	for (k = 0; k < kd->nseries; k++) {
		char id[2] = { series_id[k], 0 };

		data_attr(o, id, pts.v[k]);
		fprintf(o, " data-u%c=\"", series_id[k]);
		esc(o, kd->unit[k]);
		fputc('"', o);
		if (kd->name[k]) {
			fprintf(o, " data-n%c=\"", series_id[k]);
			esc(o, kd->name[k]);
			fputc('"', o);
		}
		if (kd->dec[k] != 1)
			fprintf(o, " data-d%c=\"%d\"", series_id[k], kd->dec[k]);
	}
}

static void table_row(FILE *o, const char *label, const struct agg *a, const struct kind *kd)
{
	int i;

	fprintf(o, "<tr><td>%s</td>", label);
	for (i = 0; i < kd->nseries; i++) {
		fputs("<td>", o);
		if (a->cnt[i])
			centi(o, avg_of(a->sum[i], (long)a->cnt[i]), kd->dec[i]);
		else
			fputs("–", o);
		fputs("</td>", o);
	}
	fprintf(o, "<td>%lu</td></tr>", (unsigned long)a->n);
}

/*
 * Averages table, newest first: hourly for 3h and 24h, daily for 7d and
 * 30d (both from the 1-hour ring), monthly for 1y and all (from the
 * half-day bins).
 */
static void avg_table(FILE *o, const struct sensor *s, const struct view *v, time_t now)
{
	const struct kind *kd = s->kind;
	int hourly = v->r == R3H || v->r == R24H;
	struct agg acc;
	char label[32] = "";
	int cur = -1, i;

	memset(&acc, 0, sizeof acc);
	fprintf(o, "<details><summary>%s averages</summary><table><thead><tr><th>%s</th>",
	        hourly ? "Hourly" : ranges[v->r].kind == KIND_HALF ? "Monthly" : "Daily",
	        hourly ? "Hour" : ranges[v->r].kind == KIND_HALF ? "Month" : "Day");
	for (i = 0; i < kd->nseries; i++) {
		fputs("<th>", o);
		esc(o, kd->column[i]);
		fputs("</th>", o);
	}
	fputs("<th>Readings</th></tr></thead><tbody>", o);

	if (ranges[v->r].kind == KIND_HALF) {
		int32_t h, first = v->h0, last = v->h0 + (int32_t)v->n * v->group - 1;

		if (first < s->h0)
			first = s->h0;
		if (last > s->h0 + s->nhalf - 1)
			last = s->h0 + s->nhalf - 1;
		for (h = last; h >= first; h--) {
			int y, m, d;

			civil_from_days(h / 2, &y, &m, &d);
			if (y * 12 + m != cur) {
				if (cur >= 0)
					table_row(o, label, &acc, kd);
				cur = y * 12 + m;
				snprintf(label, sizeof label, "%s %d", month_abbr[m - 1], y);
				memset(&acc, 0, sizeof acc);
			}
			agg_merge(&acc, &s->half[h - s->h0]);
		}
	} else {
		const struct bin *hb = s->rings[RING_OF(R30D)];
		int32_t last = (int32_t)(now / 3600), id;
		int hours = v->r == R3H ? 3 : v->r == R24H ? 24 : v->r == R7D ? 7 * 24 : 30 * 24;

		for (id = last; id > last - hours; id--) {
			const struct bin *b = &hb[id % ranges[R30D].nbins];
			struct agg none;
			time_t t = (time_t)id * 3600;
			struct tm tm;

			memset(&none, 0, sizeof none);
			localtime_r(&t, &tm);
			if (hourly) {
				strftime(label, sizeof label, "%H:%M", &tm);
				table_row(o, label, b->id == id ? &b->a : &none, kd);
				continue;
			}
			if (tm.tm_yday != cur) {
				if (cur >= 0)
					table_row(o, label, &acc, kd);
				cur = tm.tm_yday;
				strftime(label, sizeof label, "%a %b %d", &tm);
				memset(&acc, 0, sizeof acc);
			}
			if (b->id == id)
				agg_merge(&acc, &b->a);
		}
	}
	if (!hourly && cur >= 0)
		table_row(o, label, &acc, kd);
	fputs("</tbody></table></details>\n", o);
}

static const char page_head[] =
"<!DOCTYPE html>\n<html lang=\"en\"><head><meta charset=\"utf-8\">\n"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">\n"
"<title>Sensors</title>\n<style>\n"
":root{color-scheme:light;--bg:#f6f6f6;--surface:#fff;--text:#191919;--text2:#666;"
"--grid:#e6e6e6;--axis:#8a8a8a;--temp:#f47230;--rh:#257de0;--temp-text:#c2521b;--rh-text:#1b64be;"
"--pm:#8a4fd8;--pm-text:#6d3bb5;--co2:#2a9d5c;--co2-text:#1d7a45;--volt:#b8860b;--volt-text:#8a6508;"
"--border:#e2e2e2;--sel:#191919;--seltext:#fff}\n"
"@media (prefers-color-scheme:dark){:root{color-scheme:dark;--bg:#111;--surface:#191919;"
"--text:#efefef;--text2:#9c9c9c;--grid:#2c2c2c;--axis:#7a7a7a;--temp:#e76624;--rh:#338ced;"
"--temp-text:#f08a55;--rh-text:#519ced;--pm:#a479ee;--pm-text:#b896f2;--co2:#3dbb76;"
"--co2-text:#62d394;--volt:#d4a72c;--volt-text:#e0b94f;--border:#2a2a2a;"
"--sel:#efefef;--seltext:#191919}}\n"
"*{box-sizing:border-box}body{margin:0;padding:16px;background:var(--bg);color:var(--text);"
"font:14px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}\n"
".ranges{display:grid;grid-auto-flow:column;grid-auto-columns:1fr;gap:8px;margin:0 0 16px}\n"
".ranges a{padding:8px 4px;border:1px solid var(--border);border-radius:8px;"
"background:var(--surface);color:var(--text);text-align:center;text-decoration:none;font-weight:600;"
"font-variant-numeric:tabular-nums}\n"
".ranges a:hover{border-color:var(--axis)}\n"
".ranges a[aria-current]{background:var(--sel);border-color:var(--sel);color:var(--seltext)}\n"
".grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(min(100%,560px),1fr));gap:16px}\n"
"details.former{margin-top:24px}details.former>summary{cursor:pointer;color:var(--text2);"
"font-size:14px;margin-bottom:12px}\n"
".card{background:var(--surface);border:1px solid var(--border);border-radius:8px;padding:12px 14px;"
"--ca:var(--temp);--ca-text:var(--temp-text);--cb:var(--rh);--cb-text:var(--rh-text)}\n"
".card.pm{--ca:var(--pm);--ca-text:var(--pm-text)}\n"
".card.co2{--cc:var(--co2);--cc-text:var(--co2-text)}\n"
".card h2{font-size:16px;margin:0 0 6px;font-weight:700}\n"
".card h2 .cur{font-weight:600;font-variant-numeric:tabular-nums}"
".card h2 .at{color:var(--text2);font-weight:400;font-size:13px}\n"
".card .volt{--ca:var(--volt);--ca-text:var(--volt-text)}.dot{fill:var(--ca)}\n"
".card h2 .bat{float:right;margin:-3px -6px 0 4px;padding:5px 6px;border:0;border-radius:6px;background:none;"
"color:var(--text2);font-family:inherit;font-size:12px;line-height:1.4;font-weight:400;font-variant-numeric:tabular-nums;cursor:pointer}"
".card h2 .bat:hover{background:var(--grid)}"
".card h2 .bat[aria-pressed=true]{color:var(--volt-text);font-weight:600;background:var(--grid)}\n"
"svg.chart{display:block;width:100%;height:auto;touch-action:pan-y}\n"
".ct{fill:var(--text2);font-size:14px;font-weight:600;font-variant-numeric:tabular-nums}"
".ct.m{text-anchor:middle;font-weight:400}"
".ax{fill:var(--axis);font-size:12px;text-anchor:middle;font-variant-numeric:tabular-nums}.ay{text-anchor:end}\n"
".gr{stroke:var(--grid);stroke-width:1}.tk{stroke:var(--axis);stroke-width:1}\n"
".band{stroke:none;opacity:.18}.band.a{fill:var(--ca)}.band.b{fill:var(--cb)}.band.c{fill:var(--cc)}\n"
".ln{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}"
".ln.a{stroke:var(--ca)}.ln.b{stroke:var(--cb)}.ln.c{stroke:var(--cc)}\n"
".xh{stroke:var(--text2);stroke-width:1}\n"
".avg{stroke-width:1;stroke-dasharray:4 3;opacity:.8}.avg.a{stroke:var(--ca)}.avg.b{stroke:var(--cb)}"
".avg.c{stroke:var(--cc)}"
".ae{text-anchor:end}.am{text-anchor:middle}.yr{text-anchor:start}\n"
".ya,.ct.a{fill:var(--ca-text)}.yb,.ct.b{fill:var(--cb-text)}.yc,.ct.c{fill:var(--cc-text)}\n"
"details{margin-top:6px;color:var(--text2)}table{border-collapse:collapse;margin-top:6px;"
"font-variant-numeric:tabular-nums;color:var(--text)}td,th{padding:2px 10px;text-align:right}"
"th{color:var(--text2);font-weight:500}\n"
"@media (max-width:600px){body{padding:8px}.ranges{margin-bottom:10px}.grid{gap:10px}"
".card{padding:8px 10px}.ct{font-size:19px}.ax{font-size:17px}}\n"
"</style></head><body>\n";

/* printf format: the arguments fill in the chart geometry */
static const char page_script[] =
"<script>\n"
"(function(){\n"
"var L=%d,PW=%d,hover=false;\n"
"var DAYS=['Sun','Mon','Tue','Wed','Thu','Fri','Sat'],"
"MON=['Jan','Feb','Mar','Apr','May','Jun','Jul','Aug','Sep','Oct','Nov','Dec'];\n"
"function p2(x){return ('0'+x).slice(-2)}\n"
"function D(t){return new Date(t*1000)}\n"
"function hm(t){var d=D(t);return p2(d.getHours())+':'+p2(d.getMinutes())}\n"
"function hms(t){return hm(t)+':'+p2(D(t).getSeconds())}\n"
"function wd(t){var d=D(t);return DAYS[d.getDay()]+' '+d.getDate()}\n"
"function dm(t){var d=D(t);return d.getDate()+' '+MON[d.getMonth()]}\n"
"function dmy(t){return dm(t)+' '+D(t).getFullYear()}\n"
"function v(x,d){return x===null?'–':(x/100).toFixed(d)}\n"
/* the time a point stands for: a reading's time, or its bin's interval */
"function when(c,w,span){var a=c-w/2,b=a+w;\n"
" if(!w)return span>90000?wd(c)+' '+hm(c):hms(c);\n"
" if(w<43200)return (span>90000?wd(a)+' ':'')+hm(a)+'–'+hm(b);\n"
" if(w===43200)return wd(a+60)+' '+MON[D(a+60).getMonth()]+(D(a+60).getHours()<12?' AM':' PM');\n"
" return dm(a+60)+' – '+dmy(b-60)}\n"
"document.querySelectorAll('.card,.volt').forEach(function(c){\n"
" var svg=c.querySelector('svg.chart');if(!svg||!c.dataset.x)return;\n"
" var p=function(s){return s.split(',').map(function(x){return x===''?null:+x})};\n"
" var ds=c.dataset,X=p(ds.x),S=[],VBW=svg.viewBox.baseVal.width;\n"
" ['a','b','c'].forEach(function(k){var t=svg.querySelector('.ct.'+k);if(ds[k]===undefined||!t)return;\n"
"  S.push({v:p(ds[k]),t:t,t0:t.textContent,n:ds['n'+k],u:ds['u'+k],d:ds['d'+k]===undefined?1:+ds['d'+k]})});\n"
" if(!S.length)return;\n"
" var A=S[0].v,n=A.length,start=+ds.start,span=+ds.span,w=+ds.w;\n"
" var mt=svg.querySelector('.ct.m'),xh=svg.querySelector('.xh');\n"
/* the same layout as quantity() in C: [name ]value unit */
" function q(x,s){return (s.n?s.n+' ':'')+v(x,s.d)+'\\u202f'+s.u}\n"
" function hide(){S.forEach(function(s){s.t.textContent=s.t0});mt.textContent='';xh.setAttribute('visibility','hidden');hover=false}\n"
" svg.addEventListener('pointermove',function(e){\n"
"  var r=svg.getBoundingClientRect(),x=(e.clientX-r.left)*VBW/r.width,tp=(x-L)*span/PW,j=-1,best=Infinity;\n"
"  for(var i=0;i<n;i++){if(A[i]===null)continue;var d=Math.abs(X[i]-tp);if(d<best){best=d;j=i}}\n"
"  if(j<0){hide();return}\n"
"  hover=true;var bx=L+X[j]*PW/span;\n"
"  xh.setAttribute('x1',bx);xh.setAttribute('x2',bx);xh.setAttribute('visibility','visible');\n"
"  S.forEach(function(s){s.t.textContent=q(s.v[j],s)});mt.textContent=when(start+X[j],w,span);\n"
" });\n"
" svg.addEventListener('pointerleave',hide);\n"
"});\n"
"document.querySelectorAll('button.bat').forEach(function(b){\n"
" var c=b.closest('.card'),key='volt:'+b.dataset.name;\n"
" function show(on){b.setAttribute('aria-pressed',on);c.querySelector('.main').hidden=on;c.querySelector('.volt').hidden=!on}\n"
" if(sessionStorage.getItem(key))show(true);\n"
" b.addEventListener('click',function(){var on=b.getAttribute('aria-pressed')!=='true';show(on);\n"
"  if(on)sessionStorage.setItem(key,'1');else sessionStorage.removeItem(key)});\n"
"});\n"
"setInterval(function(){if(!hover&&!document.querySelector('details[open]'))location.reload()},60000);\n"
"})();\n</script>\n";

static const char *display_name(const struct sensor *s)
{
	return s->name;
}

/* Orders sensors by name, ignoring case; ties by kind. */
static int by_name(const void *a, const void *b)
{
	const struct sensor *x = *(struct sensor *const *)a, *y = *(struct sensor *const *)b;
	int c = strcasecmp(x->name, y->name);

	return c ? c : strcmp(x->kind->css, y->kind->css);
}

static void make_view(struct view *v, int r, time_t now)
{
	const struct range *rg = &ranges[r];

	memset(v, 0, sizeof *v);
	v->r = r;
	if (rg->kind == KIND_RAW) {
		v->span = RAW_SECS;
		v->start = now - v->span;
	} else if (rg->kind == KIND_RING) {
		v->n = rg->nbins;
		v->width = rg->secs;
		v->first_id = (int32_t)(now / rg->secs) + 1 - v->n;
		v->start = (time_t)v->first_id * rg->secs;
		v->span = (long)v->n * v->width;
	} else {
		int32_t today = local_half(now), span;
		int i;

		v->h0 = today - (rg->nbins - 1);
		if (r == RALL) {
			v->h0 = today;
			for (i = 0; i < nsensors; i++)
				if (sensors[i]->nhalf && sensors[i]->h0 < v->h0)
					v->h0 = sensors[i]->h0;
		}
		span = today - v->h0 + 1;
		v->group = (span + MAX_BINS - 1) / MAX_BINS;
		v->n = (span + v->group - 1) / v->group;
		v->h0 = today + 1 - v->n * v->group;
		v->width = (long)HALF_SECS * v->group;
		v->start = half_start(v->h0);
		v->span = (long)v->n * v->width;
	}
}

/* ---- current names --------------------------------------------------- */

#define MAX_CURRENT 64

static const char *names_path = "sensors.csv";
static char current[MAX_CURRENT][64];
static int ncurrent;

/* Reads the names column of the names file (address,name lines). */
static void load_current_names(void)
{
	FILE *f = fopen(names_path, "r");
	char line[160];

	ncurrent = 0;
	if (!f)
		return;
	while (ncurrent < MAX_CURRENT && fgets(line, sizeof line, f)) {
		char *name = strchr(line, ','), *end;

		if (!name || name - line != 17 || line[2] != ':')
			continue;   /* header or malformed line */
		name++;
		while (*name == ' ')
			name++;
		end = name + strlen(name);
		while (end > name && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' '))
			*--end = '\0';
		snprintf(current[ncurrent++], sizeof current[0], "%s", name);
	}
	fclose(f);
}

/*
 * A card is current if its name is in the names file; the air-quality
 * card, which has no entry there, always is. The others are former names.
 */
static int is_current(const struct sensor *s)
{
	int i;

	if (s->kind == &kind_pm)
		return 1;
	for (i = 0; i < ncurrent; i++)
		if (strcmp(current[i], s->name) == 0)
			return 1;
	return 0;
}

/* Writes one sensor's card for range r. */
static void card(FILE *o, struct sensor *s, struct view *v, int r, time_t now)
{
	const struct kind *kd = s->kind;
	long ago = (long)(now - s->last_time);
	struct tm lt;
	char when[32];
	int k, bat = s->nvolts && s->last_sp;   /* a SensorPush logs here */

	if (ranges[r].kind == KIND_RAW)
		build_raw(s, v);
	else
		build_bins(s, v);

	fprintf(o, "<section class=\"card %s\"", kd->css);
	chart_data(o, v, kd);
	fputs("><h2>", o);
	if (bat) {
		const struct volt *b = &s->volts[s->nvolts - 1];

		localtime_r(&b->t, &lt);
		strftime(when, sizeof when, "%a %b %d %H:%M", &lt);
		fprintf(o, "<button type=\"button\" class=\"bat\" aria-pressed=\"false\" data-name=\"");
		esc(o, s->name);
		fprintf(o, "\" title=\"battery voltage, read %s\">%d.%02d" NNBSP "V</button>",
		        when, b->v / 100, b->v % 100);
	}
	esc(o, display_name(s));
	fputs(" <span class=\"cur\">", o);
	for (k = 0; k < kd->nseries; k++) {
		if (k)
			fputs(" · ", o);
		quantity(o, kd, k, "", s->last_v[k]);
	}
	localtime_r(&s->last_time, &lt);
	strftime(when, sizeof when, ago >= 86400 ? "%a %b %d %H:%M" : "%H:%M:%S", &lt);
	fprintf(o, "</span> <span class=\"at\">at %s", when);
	if (ago >= 600 && ago < 86400)
		fprintf(o, " (%ld min ago)", ago / 60);
	fputs("</span></h2>\n", o);
	fputs("<div class=\"main\">\n", o);
	chart(o, v, kd);
	avg_table(o, s, v, now);
	fputs("</div>\n", o);
	if (bat) {
		struct view vv = *v;

		/* voltages come hours apart: bins only help in the longest ranges */
		if (ranges[r].kind != KIND_HALF)
			vv.width = 0;
		build_volts(s, &vv);
		fputs("<div class=\"volt\" hidden", o);
		chart_data(o, &vv, &kind_volt);
		fputs(">\n", o);
		chart(o, &vv, &kind_volt);
		fputs("</div>\n", o);
	}
	fputs("</section>\n", o);
}

static void page(FILE *o, int r, time_t now)
{
	struct sensor *order[MAX_SENSORS];
	const struct source *bad = update(now);
	struct view v;
	int i, k, shown = 0;

	make_view(&v, r, now);
	fputs(page_head, o);
	fputs("<nav class=\"ranges\">", o);
	for (k = 0; k < NRANGES; k++)
		fprintf(o, "<a href=\"/?r=%s\"%s>%s</a>", ranges[k].key,
		        k == r ? " aria-current=\"page\"" : "", ranges[k].label);
	fputs("</nav>\n", o);
	if (bad) {
		fputs("<p>Cannot read ", o);
		esc(o, bad->path);
		fputs(".</p>", o);
	}

	for (i = 0; i < nsensors; i++)
		order[i] = sensors[i];
	qsort(order, (size_t)nsensors, sizeof order[0], by_name);

	load_current_names();
	for (k = 0; k < 2; k++) {
		int n = 0;

		for (i = 0; i < nsensors; i++) {
			struct sensor *s = order[i];

			if (s->last_time < v.start || is_current(s) != !k)
				continue;           /* nothing in this range, or the other group */
			if (n++ == 0)
				fputs(k ? "<details class=\"former\"><summary>Former names</summary>\n<div class=\"grid\">\n"
				        : "<div class=\"grid\">\n", o);
			card(o, s, &v, r, now);
		}
		if (n)
			fputs(k ? "</div>\n</details>\n" : "</div>\n", o);
		shown += n;
	}
	if (!bad && shown == 0)
		fputs("<p>No readings in this range.</p>", o);
	fprintf(o, page_script, PL, PW);
	fputs("</body></html>\n", o);
}

/* ---- HTTP ------------------------------------------------------------- */

/* Range index for a request target such as "/", "/?r=7d"; -1 if not the page. */
static int route(const char *target)
{
	const char *q;
	int k;

	if (strcmp(target, "/") == 0)
		return R24H;
	if (strncmp(target, "/?", 2) != 0)
		return -1;
	q = strstr(target, "r=");
	if (!q)
		return R24H;
	q += 2;
	for (k = 0; k < NRANGES; k++) {
		size_t n = strlen(ranges[k].key);
		if (strncmp(q, ranges[k].key, n) == 0 && (q[n] == '\0' || q[n] == '&'))
			return k;
	}
	return R24H;
}

static void serve(int c)
{
	char req[2048], target[256];
	size_t len = 0;
	/* browsers open connections ahead of time and send the request later */
	struct timeval tv = { 30, 0 };
	FILE *o;
	int r = -1;

	setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
	setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
	while (len < sizeof req - 1) {
		ssize_t n = read(c, req + len, sizeof req - 1 - len);
		if (n <= 0)
			break;
		len += (size_t)n;
		req[len] = '\0';
		if (strstr(req, "\r\n\r\n") || strstr(req, "\n\n"))
			break;
	}
	req[len] = '\0';
	if (len == 0) {
		/* no request arrived: answering would leave a stale reply for a later request */
		close(c);
		return;
	}
	o = fdopen(c, "w");
	if (!o) {
		close(c);
		return;
	}
	if (sscanf(req, "GET %255s", target) == 1)
		r = route(target);
	if (r >= 0) {
		fputs("HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
		      "Cache-Control: no-store\r\nConnection: close\r\n\r\n", o);
		page(o, r, time(NULL));
	} else if (strncmp(req, "GET ", 4) == 0) {
		fputs("HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nnot found\n", o);
	} else {
		fputs("HTTP/1.1 405 Method Not Allowed\r\nAllow: GET\r\nConnection: close\r\n\r\n", o);
	}
	fclose(o);
}

int main(int argc, char **argv)
{
	const char *bind_addr = "0.0.0.0";   /* all interfaces */
	struct sockaddr_in sa;
	int port = 8080, fd, one = 1, i;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-f") == 0 && i + 1 < argc)
			sources[SRC_HT].path = argv[++i];
		else if (strcmp(argv[i], "-a") == 0 && i + 1 < argc)
			sources[SRC_AIR].path = argv[++i];
		else if (strcmp(argv[i], "-c") == 0 && i + 1 < argc)
			sources[SRC_CO2].path = argv[++i];
		else if (strcmp(argv[i], "-n") == 0 && i + 1 < argc)
			names_path = argv[++i];
		else if (strcmp(argv[i], "-p") == 0 && i + 1 < argc)
			port = atoi(argv[++i]);
		else if (strcmp(argv[i], "-b") == 0 && i + 1 < argc)
			bind_addr = argv[++i];
		else {
			fprintf(stderr, "usage: %s [-f readings.csv] [-a air.csv] [-c co2.csv] [-n sensors.csv] "
			        "[-p port] [-b address]\n", argv[0]);
			return 2;
		}
	}
	signal(SIGPIPE, SIG_IGN);
	signal(SIGCHLD, SIG_IGN);   /* children are reaped automatically */

	fd = socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) {
		perror("socket");
		return 1;
	}
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
	memset(&sa, 0, sizeof sa);
	sa.sin_family = AF_INET;
	sa.sin_port = htons((uint16_t)port);
	if (inet_pton(AF_INET, bind_addr, &sa.sin_addr) != 1) {
		fprintf(stderr, "bad address: %s\n", bind_addr);
		return 2;
	}
	if (bind(fd, (struct sockaddr *)&sa, sizeof sa) < 0 || listen(fd, 8) < 0) {
		perror("bind/listen");
		return 1;
	}
	{
		const struct source *bad = update(time(NULL));

		if (bad)
			fprintf(stderr, "warning: cannot read %s yet\n", bad->path);
	}
	fprintf(stderr, "serving http://%s:%d/ (%d sensors loaded)\n", bind_addr, port, nsensors);

	for (;;) {
		int c = accept(fd, NULL, NULL);
		if (c < 0) {
			if (errno != EINTR)
				perror("accept");
			continue;
		}
		/*
		 * The parent keeps the data current; each connection is served by a
		 * forked child holding a copy-on-write snapshot, so a client that
		 * connects without sending a request cannot stall the others.
		 */
		update(time(NULL));
		switch (fork()) {
		case 0:
			close(fd);
			serve(c);
			_exit(0);
		case -1:
			serve(c);
			break;
		default:
			close(c);
		}
	}
}
