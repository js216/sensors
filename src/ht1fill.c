/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * ht1fill - record SensorPush battery voltages and fill gaps in readings.csv
 * from the history stored in the sensors.
 *
 * A SensorPush HT1 or HT.w takes a reading every minute and keeps them in
 * its flash memory (one to two weeks' worth). This program connects to every sensor
 * that has rows in readings.csv from the look-back period, reads its
 * battery voltage, and appends one row with the sensor's newest stored
 * reading and that voltage. It also looks in readings.csv for stretches of
 * more than GAP_SECS without a row from a sensor, downloads the sensor's
 * history back to the oldest one, and appends a row for every stored minute
 * that falls inside a gap. Rows already in the file close the gaps they
 * fill, so running it again adds nothing twice. It is meant to run now and
 * then, e.g. from a systemd timer.
 *
 * It talks to bluetoothd over the D-Bus system bus, so it runs as an
 * ordinary user. While it works with a sensor it marks the device trusted
 * (Device1.Trusted), which keeps ht1scan from removing the device object,
 * and clears the mark afterwards. A sensor bluetoothd has no object for is
 * connected with Adapter1.ConnectDevice, one of bluetoothd's experimental
 * interfaces ("Experimental = true" in /etc/bluetooth/main.conf).
 *
 * The sensors' GATT service (UUIDs ef0900xx-11d6-42ba-93b8-9dd7ec090aa9):
 *   ef090002  read    revision: 4 bytes on an HT1, 7 on an HT.w
 *   ef090007  read    battery: uint16 LE; on an HT1 an ADC reading, of
 *                     which the low 15 bits are the voltage in units of
 *                     3.6 V / 1024; on an HT.w the voltage in millivolts
 *   ef090008  read    time of the newest stored reading (uint32 LE, the
 *                     sensor's own Unix clock)
 *   ef090009  write   01 00 00 00 starts the history download
 *   ef09000a  notify  history, newest first, in 20-byte packets:
 *       bytes 0-3   time of the packet's newest reading (uint32 LE)
 *       bytes 4-19  four readings, newest first, 4 bytes each:
 *                   HT1: humidity and temperature packed as in the HT1
 *                   advertisement, with b[3] >> 2 = the number of
 *                   consecutive minutes that had this reading;
 *                   HT.w: one minute each, uint32 LE packed as in the
 *                   HT.w advertisement: temperature index = v % 66001
 *                   (-40 °C + 0.0025 °C steps), humidity index =
 *                   v / 66001 (0.0025 % steps)
 *       a reading of FF FF FF FF marks the end of the history
 * The sensor's clock is not set from any time source and runs fast or slow.
 * Its newest reading was taken within the minute before the download, so
 * sensor time t is taken as real time  t - newest + now - 30.
 *
 * Build:  make  (or cc -std=gnu99 -O2 -o build/ht1fill src/ht1fill.c -lsystemd)
 * Run:    ./ht1fill [-i hci0] [-f readings.csv] [-o backfill.csv] [-d days] [-n]
 *         ./ht1fill [-i hci0] [-f readings.csv] [-o backfill.csv] -w sensors.csv
 *         ./ht1fill [-i hci0] -A AA:BB:CC:DD:EE:FF
 *         -d: how far back to look for gaps (default 3 days)
 *         -n: only list the gaps
 *         -w: keep running and recover sensors after a battery change
 *         -A: activate one sensor (see below) and do nothing else
 *
 * Battery changes: a sensor that loses power stops broadcasting until it is
 * activated. With -w this program follows readings.csv, and when a sensor
 * listed in sensors.csv has had no row for SILENT_SECS it connects and
 * looks at the clock. A clock that is not set means the sensor lost power:
 * it is activated, and SETTLE_SECS later its first reading and the new
 * battery's voltage are recorded. A sensor that stays silent is tried again
 * at intervals growing to RETRY_MAX_SECS. When every sensor is silent the
 * fault is in the reception, and none is tried. The normal run activates
 * any sensor it finds with an unset clock too. Only one ht1fill talks to
 * sensors at a time: each holds an flock on readings.csv meanwhile.
 *
 * Activating a new HT.w (-A): out of the box, with its battery just put in,
 * an HT.w advertises only a status page (b[0] & 3 == 1 in its manufacturer
 * data) and no readings. The SensorPush Android app (4.8.0) sets it up with
 * the GATT sequence below, captured from the phone's Bluetooth HCI snoop
 * log on 2026-12-15; this program replays it. Afterwards the sensor
 * broadcasts a reading once a minute, which ht1scan logs. All writes are
 * write-with-response:
 *   1. read  ef090002  revision; 7 bytes (01 00 03 1e 03 00 02) on an HT.w,
 *                      4 on an HT1; anything but 7 is refused
 *   2. write ef09000d  6 bytes the app chooses (random here), then read it:
 *                      the sensor answers with 6 other bytes; what the
 *                      exchange means is not known
 *   3. read  ef090001  device id, uint32 LE
 *            ef090004  sample interval, uint16 LE seconds (3c 00)
 *            ef090005  two bytes (08 08), meaning not known
 *            ef090007  battery: uint16 LE millivolts, uint16 LE deg C
 *            ef090008  clock (00 00 00 00 on a new sensor)
 *   4. write ef090003  04
 *   5. write ef090008  the current Unix time, uint32 LE: sets the clock
 *   6. write ef090080  01 00 00 00, then read: int32 LE deg C x 100
 *      write ef090081  01 00 00 00, then read: int32 LE %RH x 100
 *   7. write ef09000c  05
 *   8. disconnect
 * An HT1 that has lost power (a battery change) is in the same state: it
 * accepts connections, but its clock reads 0, its history is empty and it
 * broadcasts no readings. It has none of ef09000d, ef090080, ef090081 and
 * ef09000c, so steps 2, 6 and 7 are skipped; steps 4 and 5 start it.
 * Which of steps 2, 4, 5 and 7 switches the readings on is not known, so
 * every step the sensor has is replayed. Deleting the sensor in the app sends it
 * nothing, and it keeps broadcasting.
 *
 * The rows go to the backfill file (-o), never to readings.csv: ht1scan,
 * the only writer of readings.csv, moves them there and deletes the
 * backfill file. Gaps are looked for in both files, so rows still waiting
 * in the backfill file are not recovered twice. Each batch of rows is
 * written holding an flock on the backfill file; if the file was deleted
 * between opening and locking it, it is opened again.
 *
 * Rows have the readings.csv layout plus a seventh field,
 *   time,address,name,temp_c,rh_pct,rssi,battery_v
 * with the rssi field empty, and battery_v set only in the row with the
 * newest reading. A gap row carries the name of the row before its gap, so
 * renaming a sensor in sensors.csv leaves the past under the old name; the
 * newest-reading row carries the newest row's name. Gap rows are written
 * in time order for each sensor; in readings.csv they come after rows that
 * are newer, so that file is not in time order.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <stdarg.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/file.h>
#include <sys/random.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <systemd/sd-bus.h>

#define GAP_SECS      600           /* longer than any normal spacing of rows */
#define EDGE_SECS     60            /* rows this close to a gap's ends are left out */
#define CONNECT_SECS  90            /* time allowed for connecting and reading the clock */
#define DOWNLOAD_SECS 120           /* time allowed for one download */
#define QUIET_SECS    10            /* a download with no packet for this long is over */
#define TYPE_SECS     30            /* time allowed for an advertisement to tell the address type */
#define SILENT_SECS   300           /* no row for this long: look at the sensor */
#define RETRY_SECS    60            /* first wait before looking again; doubles each time */
#define RETRY_MAX_SECS 600
#define SETTLE_SECS   90            /* from activation until a first reading is stored */
#define POLL_SECS     15            /* how often -w looks for new rows */
#define CLOCK_SET     1000000000u   /* sensor times below this (2001) are from an unset clock */
#define MAX_SENSORS   32
#define MAX_GAPS      64

#define BLUEZ        "org.bluez"
#define ADAPTER_IFACE "org.bluez.Adapter1"
#define DEVICE_IFACE "org.bluez.Device1"
#define CHAR_IFACE   "org.bluez.GattCharacteristic1"
#define PROPS_IFACE  "org.freedesktop.DBus.Properties"

#define UUID_TAIL    "-11d6-42ba-93b8-9dd7ec090aa9"
#define UUID_VERSION "ef090002" UUID_TAIL
#define UUID_BATTERY "ef090007" UUID_TAIL
#define UUID_NEWEST  "ef090008" UUID_TAIL
#define UUID_COMMAND "ef090009" UUID_TAIL
#define UUID_HISTORY "ef09000a" UUID_TAIL
#define UUID_ID      "ef090001" UUID_TAIL
#define UUID_MODE    "ef090003" UUID_TAIL
#define UUID_INTERVAL "ef090004" UUID_TAIL
#define UUID_UNKNOWN5 "ef090005" UUID_TAIL
#define UUID_FINISH  "ef09000c" UUID_TAIL
#define UUID_KEY     "ef09000d" UUID_TAIL
#define UUID_TEMP    "ef090080" UUID_TAIL
#define UUID_RH      "ef090081" UUID_TAIL
#define MAX_CHARS    48

#define MAX_NAMES 16             /* names one sensor has had in the look-back period */

struct gap {
	time_t from, to;           /* the rows on either side */
	int name;                  /* index in names[] of the row before */
};

/* One row of readings.csv. */
struct row {
	time_t t;
	int name;                  /* index in the sensor's names[] */
};

struct sensor {
	char addr[18];
	char name[48];             /* the name in its newest row */
	char names[MAX_NAMES][48];
	int nnames;
	struct row *rows;          /* its rows inside the look-back period */
	size_t nrows, cap;
	struct gap gaps[MAX_GAPS];
	int ngaps;
};

/* One stored minute. */
struct record {
	time_t t;                  /* real time */
	int t100, rh100;
	const char *name;
};

static struct sensor sensors[MAX_SENSORS];
static int nsensors;
static const char *readings_path = "readings.csv";
static const char *backfill_path = "backfill.csv";
static time_t newest_row[MAX_SENSORS];   /* time of each sensor's newest row */
static char adapter_path[64] = "/org/bluez/hci0";
static sd_bus *bus;
static char connect_error[160];   /* why the last connection attempt failed */
static char addr_type[16];        /* the sensor's address type, as bluetoothd last reported it */
static struct {
	char uuid[40], path[128];
} chars[MAX_CHARS];                /* the characteristics find_chars saw */
static int nchars;

/* ---- finding the gaps -------------------------------------------------- */

/* Parses "YYYY-MM-DDTHH:MM:SS" as local time. */
static int parse_time(const char *s, time_t *t)
{
	struct tm tm;
	const char *end;

	memset(&tm, 0, sizeof tm);
	end = strptime(s, "%Y-%m-%dT%H:%M:%S", &tm);
	if (!end || *end != ',')
		return 0;
	tm.tm_isdst = -1;
	*t = mktime(&tm);
	return *t != (time_t)-1;
}

static struct sensor *get_sensor(const char *addr)
{
	int i;

	for (i = 0; i < nsensors; i++)
		if (strcmp(sensors[i].addr, addr) == 0)
			return &sensors[i];
	if (nsensors == MAX_SENSORS)
		return NULL;
	snprintf(sensors[nsensors].addr, sizeof sensors[nsensors].addr, "%s", addr);
	return &sensors[nsensors++];
}

static int cmp_row(const void *a, const void *b)
{
	time_t x = ((const struct row *)a)->t, y = ((const struct row *)b)->t;

	return (x > y) - (x < y);
}

/* Index of `name` in the sensor's names[], adding it; the last one when full. */
static int name_index(struct sensor *s, const char *name)
{
	int i;

	for (i = 0; i < s->nnames; i++)
		if (strcmp(s->names[i], name) == 0)
			return i;
	if (s->nnames == MAX_NAMES)
		return MAX_NAMES - 1;
	snprintf(s->names[s->nnames], sizeof s->names[0], "%s", name);
	return s->nnames++;
}

/* Reads the rows of `path` newer than `since`. */
static int read_rows(const char *path, time_t since)
{
	char line[512];
	FILE *f = fopen(path, "r");

	if (!f)
		return -1;
	while (fgets(line, sizeof line, f)) {
		char *addr, *name, *p;
		struct sensor *s;
		time_t t;
		size_t len = strlen(line);

		if (len == 0 || line[len - 1] != '\n' || !parse_time(line, &t) || t < since)
			continue;
		addr = strchr(line, ',') + 1;
		if (!(p = strchr(addr, ',')))
			continue;
		*p = '\0';
		name = p + 1;
		if (!(p = strchr(name, ',')) || strlen(addr) != 17)
			continue;
		*p = '\0';
		if (!(s = get_sensor(addr)))
			continue;
		if (s->nrows == s->cap) {
			size_t cap = s->cap ? s->cap * 2 : 4096;
			struct row *nr = realloc(s->rows, cap * sizeof *nr);
			if (!nr) {
				fclose(f);
				return -1;
			}
			s->rows = nr;
			s->cap = cap;
		}
		if (s->nrows == 0 || t >= newest_row[s - sensors]) {
			snprintf(s->name, sizeof s->name, "%s", name);
			newest_row[s - sensors] = t;
		}
		s->rows[s->nrows].t = t;
		s->rows[s->nrows++].name = name_index(s, name);
	}
	fclose(f);
	return 0;
}

/* A gap is a stretch longer than GAP_SECS between rows, or up to now. */
static void find_gaps(struct sensor *s, time_t now)
{
	size_t i;

	qsort(s->rows, s->nrows, sizeof *s->rows, cmp_row);
	for (i = 1; i < s->nrows && s->ngaps < MAX_GAPS; i++)
		if (s->rows[i].t - s->rows[i - 1].t > GAP_SECS) {
			s->gaps[s->ngaps].from = s->rows[i - 1].t;
			s->gaps[s->ngaps].name = s->rows[i - 1].name;
			s->gaps[s->ngaps++].to = s->rows[i].t;
		}
	if (s->nrows && now - s->rows[s->nrows - 1].t > GAP_SECS && s->ngaps < MAX_GAPS) {
		s->gaps[s->ngaps].from = s->rows[s->nrows - 1].t;
		s->gaps[s->ngaps].name = s->rows[s->nrows - 1].name;
		s->gaps[s->ngaps++].to = now;
	}
}

static void list_gaps(const struct sensor *s)
{
	char a[32], b[32];
	struct tm tm;
	int i;

	for (i = 0; i < s->ngaps; i++) {
		localtime_r(&s->gaps[i].from, &tm);
		strftime(a, sizeof a, "%Y-%m-%d %H:%M:%S", &tm);
		localtime_r(&s->gaps[i].to, &tm);
		strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &tm);
		printf("%s %-12s %s .. %s  (%ld min)\n", s->addr, s->name, a, b,
		       (long)(s->gaps[i].to - s->gaps[i].from) / 60);
	}
}

/* The gap that t falls inside, or NULL. */
static const struct gap *in_gap(const struct sensor *s, time_t t)
{
	int i;

	for (i = 0; i < s->ngaps; i++)
		if (t > s->gaps[i].from + EDGE_SECS && t < s->gaps[i].to - EDGE_SECS)
			return &s->gaps[i];
	return NULL;
}

/* Writes a diagnostic line to stderr, starting with the local time. */
static void say(const char *fmt, ...)
{
	char ts[32];
	time_t now = time(NULL);
	struct tm tm;
	va_list ap;

	localtime_r(&now, &tm);
	strftime(ts, sizeof ts, "%Y-%m-%d %H:%M:%S ", &tm);
	fputs(ts, stderr);
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
}

/* ---- talking to the sensor --------------------------------------------- */

static long mono_secs(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec;
}

static void device_path(const char *addr, char *buf, size_t size)
{
	size_t i, n = (size_t)snprintf(buf, size, "%s/dev_", adapter_path);

	for (i = 0; addr[i] && n + 1 < size; i++)
		buf[n++] = addr[i] == ':' ? '_' : addr[i];
	buf[n] = '\0';
}

static int get_bool(const char *path, const char *prop)
{
	int b = 0;

	if (sd_bus_get_property_trivial(bus, BLUEZ, path, DEVICE_IFACE, prop, NULL, 'b', &b) < 0)
		return 0;
	return b;
}

static int set_trusted(const char *dev, int on)
{
	return sd_bus_set_property(bus, BLUEZ, dev, DEVICE_IFACE, "Trusted", NULL, "b", on);
}

/* Records the address type ("public" or "random") of an existing device object. */
static void note_type(const char *dev)
{
	char *t = NULL;

	if (sd_bus_get_property_string(bus, BLUEZ, dev, DEVICE_IFACE, "AddressType", NULL, &t) >= 0)
		snprintf(addr_type, sizeof addr_type, "%s", t);
	free(t);
}

/* InterfacesAdded: takes the address type from the sensor's new device object. */
static int on_added(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const char *dev = u, *path, *iface, *key, *t;
	int r;

	(void)e;
	if (sd_bus_message_read(m, "o", &path) < 0 || strcmp(path, dev) != 0 ||
	    sd_bus_message_enter_container(m, 'a', "{sa{sv}}") < 0)
		return 0;
	while (sd_bus_message_enter_container(m, 'e', "sa{sv}") > 0) {
		if (sd_bus_message_read(m, "s", &iface) < 0)
			return 0;
		if (strcmp(iface, DEVICE_IFACE) != 0) {
			if (sd_bus_message_skip(m, "a{sv}") < 0 || sd_bus_message_exit_container(m) < 0)
				return 0;
			continue;
		}
		if (sd_bus_message_enter_container(m, 'a', "{sv}") < 0)
			return 0;
		while ((r = sd_bus_message_enter_container(m, 'e', "sv")) > 0) {
			if (sd_bus_message_read(m, "s", &key) < 0)
				return 0;
			if (strcmp(key, "AddressType") == 0 && sd_bus_message_read(m, "v", "s", &t) >= 0) {
				snprintf(addr_type, sizeof addr_type, "%s", t);
				return 0;
			}
			if (sd_bus_message_skip(m, "v") < 0 || sd_bus_message_exit_container(m) < 0)
				return 0;
		}
		return 0;
	}
	return 0;
}

/*
 * Sets addr_type to the sensor's address type: the HT1s use random
 * addresses and the HT.w a public one, and ConnectDevice with the wrong
 * type never connects. Every advertisement makes bluetoothd announce a new
 * device object (ht1scan removes it again at once) with the type among its
 * properties, so this waits up to TYPE_SECS for one; "random" if none.
 */
static void learn_type(const char *dev)
{
	sd_bus_slot *slot = NULL;
	long deadline = mono_secs() + TYPE_SECS;

	addr_type[0] = '\0';
	note_type(dev);
	if (!addr_type[0] &&
	    sd_bus_match_signal(bus, &slot, BLUEZ, "/", "org.freedesktop.DBus.ObjectManager",
	                        "InterfacesAdded", on_added, (void *)dev) >= 0) {
		while (!addr_type[0] && mono_secs() < deadline) {
			int r = sd_bus_process(bus, NULL);

			if (r < 0)
				break;
			if (r == 0)
				sd_bus_wait(bus, 500000);
		}
		sd_bus_slot_unref(slot);
	}
	if (!addr_type[0])
		snprintf(addr_type, sizeof addr_type, "random");
}

/*
 * Asks bluetoothd to connect. ht1scan removes a sensor's device object
 * after each advertisement unless the device is trusted, and a removal
 * cancels a connection, so the object is marked trusted first. If there is
 * no object, ConnectDevice creates one with addr_type. A connection still
 * being made from an earlier call counts as success; the caller watches
 * Connected.
 */
static int try_connect(const char *addr, const char *dev)
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	int r;

	if (set_trusted(dev, 1) >= 0) {
		note_type(dev);
		r = sd_bus_call_method(bus, BLUEZ, dev, DEVICE_IFACE, "Connect", &err, NULL, "");
	} else {
		r = sd_bus_call_method(bus, BLUEZ, adapter_path, ADAPTER_IFACE, "ConnectDevice",
		                       &err, NULL, "a{sv}", 2, "Address", "s", addr,
		                       "AddressType", "s", addr_type);
		if (r >= 0)
			set_trusted(dev, 1);
	}
	if (r < 0 && sd_bus_error_has_name(&err, "org.bluez.Error.InProgress"))
		r = 0;
	if (r < 0)
		snprintf(connect_error, sizeof connect_error, "%s %s (%s address)",
		         err.name ? err.name : "", err.message ? err.message : strerror(-r), addr_type);
	sd_bus_error_free(&err);
	return r;
}

/*
 * Finds the paths of the characteristics under `dev`: the three history
 * ones must be there; `version` and `battery` are left empty if missing.
 */
static int find_chars(const char *dev, char version[128], char battery[128], char newest[128],
                      char command[128], char history[128])
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *m = NULL;
	size_t devlen = strlen(dev);
	int r, found = 0;

	version[0] = battery[0] = '\0';
	nchars = 0;
	r = sd_bus_call_method(bus, BLUEZ, "/", "org.freedesktop.DBus.ObjectManager",
	                       "GetManagedObjects", &err, &m, "");
	sd_bus_error_free(&err);
	if (r < 0)
		return r;
	r = sd_bus_message_enter_container(m, 'a', "{oa{sa{sv}}}");
	while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "oa{sa{sv}}")) > 0) {
		const char *path;

		if ((r = sd_bus_message_read(m, "o", &path)) < 0 ||
		    (r = sd_bus_message_enter_container(m, 'a', "{sa{sv}}")) < 0)
			break;
		while ((r = sd_bus_message_enter_container(m, 'e', "sa{sv}")) > 0) {
			const char *iface, *uuid = NULL;

			if ((r = sd_bus_message_read(m, "s", &iface)) < 0)
				break;
			if (strcmp(iface, CHAR_IFACE) != 0 || strncmp(path, dev, devlen) != 0 ||
			    path[devlen] != '/') {
				r = sd_bus_message_skip(m, "a{sv}");
			} else {
				r = sd_bus_message_enter_container(m, 'a', "{sv}");
				while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "sv")) > 0) {
					const char *key;

					if ((r = sd_bus_message_read(m, "s", &key)) < 0)
						break;
					if (strcmp(key, "UUID") == 0)
						r = sd_bus_message_read(m, "v", "s", &uuid);
					else
						r = sd_bus_message_skip(m, "v");
					if (r >= 0)
						r = sd_bus_message_exit_container(m);
				}
				if (r >= 0)
					r = sd_bus_message_exit_container(m);
				if (uuid && nchars < MAX_CHARS) {
					snprintf(chars[nchars].uuid, sizeof chars[0].uuid, "%s", uuid);
					snprintf(chars[nchars++].path, sizeof chars[0].path, "%s", path);
				}
				if (uuid && strcasecmp(uuid, UUID_VERSION) == 0)
					snprintf(version, 128, "%s", path);
				else if (uuid && strcasecmp(uuid, UUID_BATTERY) == 0)
					snprintf(battery, 128, "%s", path);
				else if (uuid && strcasecmp(uuid, UUID_NEWEST) == 0)
					found |= 1, snprintf(newest, 128, "%s", path);
				else if (uuid && strcasecmp(uuid, UUID_COMMAND) == 0)
					found |= 2, snprintf(command, 128, "%s", path);
				else if (uuid && strcasecmp(uuid, UUID_HISTORY) == 0)
					found |= 4, snprintf(history, 128, "%s", path);
			}
			if (r < 0 || (r = sd_bus_message_exit_container(m)) < 0)
				break;
		}
		if (r < 0 || (r = sd_bus_message_exit_container(m)) < 0 ||
		    (r = sd_bus_message_exit_container(m)) < 0)
			break;
	}
	sd_bus_message_unref(m);
	return found == 7 ? 0 : -ENOENT;
}

/* ---- the download ------------------------------------------------------- */

struct download {
	struct sensor *s;
	time_t shift;              /* real time = sensor time + shift */
	int htw;                   /* an HT.w, not an HT1 */
	time_t oldest_gap;         /* stop once readings are older than this */
	struct record latest;      /* the newest stored reading */
	int have_latest;
	struct record *recs;       /* readings inside gaps */
	size_t nrecs, cap;
	long last_packet;
	int packets, done;
};

/* Converts one stored HT.w reading. */
static void decode_htw(const uint8_t b[4], int *t100, int *rh100)
{
	uint32_t v = b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
	long ti = (long)(v % 66001), hi = (long)(v / 66001 % 40001);

	*t100 = (int)((ti + 2) / 4) - 4000;
	*rh100 = (int)((hi + 2) / 4);
}

/* Converts one stored HT1 reading as ht1scan converts an advertised one. */
static void decode(const uint8_t b[4], int *t100, int *rh100)
{
	long h = b[0] | (long)(b[1] & 0x0F) << 8;
	long t = b[1] >> 4 | (long)b[2] << 4 | (long)(b[3] & 0x03) << 12;
	int rh = (int)((12500L * h + 2048) / 4096) - 600;

	*t100 = (int)((17572L * t + 8192) / 16384) - 4685;
	*rh100 = rh < 0 ? 0 : rh > 10000 ? 10000 : rh;
}

static void add_record(struct download *d, time_t t, int t100, int rh100, const char *name)
{
	if (d->nrecs == d->cap) {
		size_t cap = d->cap ? d->cap * 2 : 1024;
		struct record *nr = realloc(d->recs, cap * sizeof *nr);
		if (!nr)
			return;
		d->recs = nr;
		d->cap = cap;
	}
	d->recs[d->nrecs].t = t;
	d->recs[d->nrecs].t100 = t100;
	d->recs[d->nrecs].rh100 = rh100;
	d->recs[d->nrecs++].name = name;
}

static void on_packet(struct download *d, const uint8_t *p, size_t n)
{
	time_t t;
	int i;

	d->last_packet = mono_secs();
	d->packets++;
	if (n < 20) {
		d->done = 1;
		return;
	}
	t = (time_t)(p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24) + d->shift;
	for (i = 0; i < 4; i++) {
		const uint8_t *b = p + 4 + 4 * i;
		const struct gap *g;
		int k, t100, rh100;

		if (b[0] == 0xFF && b[1] == 0xFF && b[2] == 0xFF && b[3] == 0xFF) {
			d->done = 1;
			return;
		}
		if (d->htw)
			decode_htw(b, &t100, &rh100);
		else
			decode(b, &t100, &rh100);
		k = 0;
		if (t100 < -4000) {         /* below the sensors' range: not a measurement */
			t -= 60L * (d->htw ? 1 : b[3] >> 2);
			continue;
		}
		if (!d->have_latest) {
			d->latest.t = t;
			d->latest.t100 = t100;
			d->latest.rh100 = rh100;
			d->latest.name = d->s->name;
			d->have_latest = 1;
			k = 1;
			t -= 60;
		}
		for (; k < (d->htw ? 1 : b[3] >> 2); k++, t -= 60)
			if ((g = in_gap(d->s, t)))
				add_record(d, t, t100, rh100, d->s->names[g->name]);
	}
	if (d->s->ngaps == 0 || t < d->oldest_gap)
		d->done = 1;
}

/* PropertiesChanged of the history characteristic: a new packet. */
static int on_history(sd_bus_message *m, void *u, sd_bus_error *e)
{
	struct download *d = u;
	const char *iface;
	int r;

	(void)e;
	if (sd_bus_message_read(m, "s", &iface) < 0 || strcmp(iface, CHAR_IFACE) != 0)
		return 0;
	r = sd_bus_message_enter_container(m, 'a', "{sv}");
	while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "sv")) > 0) {
		const char *key;

		if (sd_bus_message_read(m, "s", &key) < 0)
			return 0;
		if (strcmp(key, "Value") == 0) {
			const void *p;
			size_t n;

			if (sd_bus_message_enter_container(m, 'v', "ay") < 0 ||
			    sd_bus_message_read_array(m, 'y', &p, &n) < 0)
				return 0;
			on_packet(d, p, n);
			return 0;
		}
		if (sd_bus_message_skip(m, "v") < 0 || sd_bus_message_exit_container(m) < 0)
			return 0;
	}
	return 0;
}

/* PropertiesChanged of the device: the download ends if it disconnects. */
static int on_device(sd_bus_message *m, void *u, sd_bus_error *e)
{
	struct download *d = u;
	const char *iface;
	int r;

	(void)e;
	if (sd_bus_message_read(m, "s", &iface) < 0 || strcmp(iface, DEVICE_IFACE) != 0)
		return 0;
	r = sd_bus_message_enter_container(m, 'a', "{sv}");
	while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "sv")) > 0) {
		const char *key;
		int b;

		if (sd_bus_message_read(m, "s", &key) < 0)
			return 0;
		if (strcmp(key, "Connected") == 0) {
			if (sd_bus_message_read(m, "v", "b", &b) >= 0 && !b)
				d->done = 1;
			return 0;
		}
		if (sd_bus_message_skip(m, "v") < 0 || sd_bus_message_exit_container(m) < 0)
			return 0;
	}
	return 0;
}

/* Returns the length of a characteristic's value, or a negative errno. */
static int value_length(const char *path)
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *m = NULL;
	const void *p;
	size_t n;
	int r;

	r = sd_bus_call_method(bus, BLUEZ, path, CHAR_IFACE, "ReadValue", &err, &m, "a{sv}", 0);
	sd_bus_error_free(&err);
	if (r >= 0)
		r = sd_bus_message_read_array(m, 'y', &p, &n);
	sd_bus_message_unref(m);
	return r < 0 ? r : (int)n;
}

/* Reads a characteristic holding a little-endian number of `size` bytes. */
static int read_uint(const char *path, size_t size, uint32_t *v)
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *m = NULL;
	const uint8_t *p;
	size_t n;
	int r;

	r = sd_bus_call_method(bus, BLUEZ, path, CHAR_IFACE, "ReadValue", &err, &m, "a{sv}", 0);
	sd_bus_error_free(&err);
	if (r >= 0)
		r = sd_bus_message_read_array(m, 'y', (const void **)&p, &n);
	if (r >= 0 && n < size)
		r = -EBADMSG;
	if (r >= 0) {
		size_t i;

		*v = 0;
		for (i = 0; i < size; i++)
			*v |= (uint32_t)p[i] << 8 * i;
	}
	sd_bus_message_unref(m);
	return r;
}

static int start_history(const struct sensor *s, const char *command, const char *history)
{
	static const uint8_t start[4] = { 1, 0, 0, 0 };
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *m = NULL;
	int r;

	r = sd_bus_call_method(bus, BLUEZ, history, CHAR_IFACE, "StartNotify", &err, NULL, "");
	if (r >= 0)
		r = sd_bus_message_new_method_call(bus, &m, BLUEZ, command, CHAR_IFACE, "WriteValue");
	if (r >= 0)
		r = sd_bus_message_append_array(m, 'y', start, sizeof start);
	if (r >= 0)
		r = sd_bus_message_append(m, "a{sv}", 1, "type", "s", "request");
	if (r >= 0)
		r = sd_bus_call(bus, m, 0, &err, NULL);
	if (r < 0)
		say("%s %s: starting the download: %s\n", s->addr, s->name,
		    err.message ? err.message : strerror(-r));
	sd_bus_message_unref(m);
	sd_bus_error_free(&err);
	return r;
}

/* ---- activating a sensor ----------------------------------------------- */

/* Path of the characteristic with `uuid` among those find_chars saw, or NULL. */
static const char *char_path(const char *uuid)
{
	int i;

	for (i = 0; i < nchars; i++)
		if (strcasecmp(chars[i].uuid, uuid) == 0)
			return chars[i].path;
	return NULL;
}

/* Reads up to `cap` bytes of a characteristic; returns the length or -errno. */
static int read_bytes(const char *uuid, uint8_t *buf, size_t cap)
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *m = NULL;
	const char *path = char_path(uuid);
	const void *p;
	size_t n;
	int r;

	if (!path)
		return -ENOENT;
	r = sd_bus_call_method(bus, BLUEZ, path, CHAR_IFACE, "ReadValue", &err, &m, "a{sv}", 0);
	sd_bus_error_free(&err);
	if (r >= 0)
		r = sd_bus_message_read_array(m, 'y', &p, &n);
	if (r >= 0) {
		if (n > cap)
			n = cap;
		memcpy(buf, p, n);
		r = (int)n;
	}
	sd_bus_message_unref(m);
	return r;
}

static int write_bytes(const char *uuid, const uint8_t *buf, size_t n)
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *m = NULL;
	const char *path = char_path(uuid);
	int r;

	if (!path)
		return -ENOENT;
	r = sd_bus_message_new_method_call(bus, &m, BLUEZ, path, CHAR_IFACE, "WriteValue");
	if (r >= 0)
		r = sd_bus_message_append_array(m, 'y', buf, n);
	if (r >= 0)
		r = sd_bus_message_append(m, "a{sv}", 1, "type", "s", "request");
	if (r >= 0)
		r = sd_bus_call(bus, m, 0, &err, NULL);
	sd_bus_message_unref(m);
	sd_bus_error_free(&err);
	return r;
}

/* Logs `n` bytes as hex after a label. */
static void say_hex(const char *label, const uint8_t *b, int n)
{
	char hex[3 * 32 + 1] = "";
	int i, k = 0;

	for (i = 0; i < n && i < 32; i++)
		k += snprintf(hex + k, sizeof hex - (size_t)k, "%s%02x", i ? " " : "", b[i]);
	say("  %s: %s\n", label, n < 0 ? strerror(-n) : hex);
}

static uint32_t le32(const uint8_t *b)
{
	return b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24;
}

/*
 * Writes one step of the activation: 1 if written, 0 if the sensor has no
 * such characteristic, else a negative errno.
 */
static int write_step(const char *uuid, const uint8_t *buf, size_t n)
{
	int r;

	if (!char_path(uuid)) {
		say("  no %.8s: step skipped\n", uuid);
		return 0;
	}
	r = write_bytes(uuid, buf, n);
	say("  %.8s: %s\n", uuid, r < 0 ? strerror(-r) : "written");
	return r < 0 ? r : 1;
}

/*
 * The activation sequence described at the top of this file, on a connected
 * sensor whose characteristics find_chars has seen. Returns 0 or -1.
 */
static int activate_steps(const char *addr)
{
	static const uint8_t mode = 4, finish = 5, one[4] = { 1, 0, 0, 0 };
	static const struct { const char *uuid, *label; } info[] = {
		{ UUID_ID, "device id" }, { UUID_INTERVAL, "sample interval" },
		{ UUID_UNKNOWN5, "ef090005" }, { UUID_BATTERY, "battery" }, { UUID_NEWEST, "clock" },
	};
	uint8_t b[32], key[6], now_le[4];
	time_t now;
	size_t i;
	int n, r;

	n = read_bytes(UUID_VERSION, b, sizeof b);                       /* 1 */
	say_hex("revision", b, n);
	if (n != 7 && n != 4) {
		say("%s: neither an HT.w nor an HT1; nothing written\n", addr);
		return -1;
	}
	if (getrandom(key, sizeof key, 0) != (ssize_t)sizeof key) {      /* 2 */
		say("getrandom: %s\n", strerror(errno));
		return -1;
	}
	if ((r = write_step(UUID_KEY, key, sizeof key)) < 0)
		goto failed;
	if (r > 0) {
		say_hex("ef09000d key", key, sizeof key);
		say_hex("ef09000d answer", b, read_bytes(UUID_KEY, b, sizeof b));
	}
	for (i = 0; i < sizeof info / sizeof info[0]; i++)              /* 3 */
		say_hex(info[i].label, b, read_bytes(info[i].uuid, b, sizeof b));
	if ((r = write_step(UUID_MODE, &mode, 1)) < 0)                    /* 4 */
		goto failed;
	now = time(NULL);                                                 /* 5 */
	for (i = 0; i < 4; i++)
		now_le[i] = (uint8_t)((uint32_t)now >> 8 * i);
	if ((r = write_step(UUID_NEWEST, now_le, 4)) < 0)
		goto failed;
	if ((r = write_step(UUID_TEMP, one, 4)) < 0 ||                    /* 6 */
	    (r > 0 && read_bytes(UUID_TEMP, b, sizeof b) < 4))
		goto failed;
	if (r > 0)
		say("  temperature: %.2f deg C\n", (int32_t)le32(b) / 100.0);
	if ((r = write_step(UUID_RH, one, 4)) < 0 || (r > 0 && read_bytes(UUID_RH, b, sizeof b) < 4))
		goto failed;
	if (r > 0)
		say("  humidity: %.2f %%RH\n", (int32_t)le32(b) / 100.0);
	if ((r = write_step(UUID_FINISH, &finish, 1)) < 0)               /* 7 */
		goto failed;
	say("%s: activated; its readings should appear within a minute\n", addr);
	return 0;
failed:
	say("%s: activation stopped: %s\n", addr, strerror(r < 0 ? -r : EIO));
	return -1;
}

/* Connects to a sensor and activates it. */
static int activate(const char *addr)
{
	char dev[96], version[128], battery[128], newest[128], command[128], history[128];
	long deadline = mono_secs() + CONNECT_SECS;
	int r = -1, connected = 0;

	device_path(addr, dev, sizeof dev);
	connect_error[0] = '\0';
	learn_type(dev);
	for (;;) {
		if (mono_secs() >= deadline) {
			say("%s: could not connect (last error: %s)\n", addr, connect_error);
			goto out;
		}
		if (!connected)
			connected = try_connect(addr, dev) >= 0;
		if (connected && get_bool(dev, "ServicesResolved") &&
		    find_chars(dev, version, battery, newest, command, history) == 0 && version[0])
			break;
		if (connected && !get_bool(dev, "Connected"))
			connected = 0;
		usleep(500000);
	}
	say("%s: connected\n", addr);
	r = activate_steps(addr);
out:
	sd_bus_call_method(bus, BLUEZ, dev, DEVICE_IFACE, "Disconnect", NULL, NULL, "");  /* 8 */
	set_trusted(dev, 0);
	return r;
}

/* ---- writing rows ------------------------------------------------------ */

static int cmp_record(const void *a, const void *b)
{
	time_t x = ((const struct record *)a)->t, y = ((const struct record *)b)->t;

	return (x > y) - (x < y);
}

static int centi(char *buf, size_t size, int v)
{
	return snprintf(buf, size, "%s%d.%02d", v < 0 ? "-" : "", abs(v) / 100, abs(v) % 100);
}

static int format_row(char *line, size_t size, const struct sensor *s, const struct record *r,
                      const char *battery)
{
	char t[16], h[16], ts[32];
	struct tm tm;

	localtime_r(&r->t, &tm);
	strftime(ts, sizeof ts, "%Y-%m-%dT%H:%M:%S", &tm);
	centi(t, sizeof t, r->t100);
	centi(h, sizeof h, r->rh100);
	return snprintf(line, size, "%s,%s,%s,%s,%s,,%s\n", ts, s->addr, r->name, t, h, battery);
}

/*
 * Opens the backfill file for appending, creating it, and locks it. A file
 * deleted by ht1scan between the open and the lock is dropped and the path
 * opened again. Refuses a path that is readings.csv itself.
 */
static int open_backfill(void)
{
	struct stat st, path_st, data;
	int tries;

	for (tries = 0; tries < 5; tries++) {
		int fd = open(backfill_path, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0600);

		if (fd < 0) {
			say("%s: %s\n", backfill_path, strerror(errno));
			return -1;
		}
		if (flock(fd, LOCK_EX) < 0 || fstat(fd, &st) < 0) {
			say("%s: %s\n", backfill_path, strerror(errno));
			close(fd);
			return -1;
		}
		if (stat(readings_path, &data) == 0 && data.st_dev == st.st_dev && data.st_ino == st.st_ino) {
			say("%s is %s; not writing to it\n", backfill_path, readings_path);
			close(fd);
			return -1;
		}
		if (st.st_nlink > 0 && stat(backfill_path, &path_st) == 0 &&
		    path_st.st_dev == st.st_dev && path_st.st_ino == st.st_ino)
			return fd;
		close(fd);              /* taken by ht1scan meanwhile */
	}
	say("%s keeps disappearing\n", backfill_path);
	return -1;
}

/*
 * Writes the gap rows in time order, then the newest reading with the
 * battery voltage (millivolts, or -1 if unknown); returns the number of
 * gap rows.
 */
static int write_rows(struct download *d, int millivolts)
{
	size_t i;
	int fd, n = 0;
	time_t prev = 0;
	char line[160], volts[16] = "";

	if (d->nrecs == 0 && !d->have_latest)
		return 0;
	qsort(d->recs, d->nrecs, sizeof *d->recs, cmp_record);
	fd = open_backfill();
	if (fd < 0)
		return 0;
	for (i = 0; i < d->nrecs; i++) {
		const struct record *r = &d->recs[i];
		int len;

		if (r->t == prev)
			continue;
		prev = r->t;
		len = format_row(line, sizeof line, d->s, r, "");
		if (write(fd, line, (size_t)len) != len) {
			say("%s: %s\n", backfill_path, strerror(errno));
			break;
		}
		n++;
	}
	if (d->have_latest) {
		int len;

		if (millivolts >= 0)
			snprintf(volts, sizeof volts, "%d.%02d", millivolts / 1000, millivolts % 1000 / 10);
		len = format_row(line, sizeof line, d->s, &d->latest, volts);
		if (write(fd, line, (size_t)len) != len)
			say("%s: %s\n", backfill_path, strerror(errno));
	}
	close(fd);                  /* releases the lock */
	return n;
}

/* ---- one sensor --------------------------------------------------------- */

enum { VISIT_DROPPED = -2, VISIT_FAILED, VISIT_OK, VISIT_ACTIVATED };

/*
 * Connects to one sensor. One with an unset clock is activated; from any
 * other the history and the battery voltage are recorded, unless
 * `clock_only` is set. `quiet` leaves a failed connection out of the log.
 * VISIT_DROPPED means the connection was lost before the download began.
 */
static int visit_once(struct sensor *s, int clock_only, int quiet)
{
	char dev[96], version[128], battery[128], newest[128], command[128], history[128];
	sd_bus_slot *slot_hist = NULL, *slot_dev = NULL;
	struct download d;
	long deadline = mono_secs() + CONNECT_SECS;
	uint32_t newest_t, adc;
	int i, connected = 0, n, millivolts = -1, result = VISIT_FAILED;

	memset(&d, 0, sizeof d);
	d.s = s;
	d.oldest_gap = s->ngaps ? s->gaps[0].from : 0;
	for (i = 1; i < s->ngaps; i++)
		if (s->gaps[i].from < d.oldest_gap)
			d.oldest_gap = s->gaps[i].from;

	device_path(s->addr, dev, sizeof dev);
	connect_error[0] = '\0';
	learn_type(dev);
	for (;;) {
		if (mono_secs() >= deadline) {
			if (!quiet)
				say("%s %s: could not connect and read its clock (last error: %s)\n",
				    s->addr, s->name, connect_error);
			goto out;
		}
		if (!connected)
			connected = try_connect(s->addr, dev) >= 0;
		if (connected && get_bool(dev, "ServicesResolved") &&
		    find_chars(dev, version, battery, newest, command, history) == 0 &&
		    read_uint(newest, 4, &newest_t) >= 0)
			break;
		if (connected && !get_bool(dev, "Connected"))
			connected = 0;
		usleep(500000);
	}
	if (newest_t < CLOCK_SET) {
		say("%s %s: its clock is not set; activating it\n", s->addr, s->name);
		if (activate_steps(s->addr) == 0)
			result = VISIT_ACTIVATED;
		goto out;
	}
	if (clock_only) {
		result = VISIT_OK;
		goto out;
	}
	d.shift = time(NULL) - 30 - (time_t)newest_t;
	d.htw = version[0] && value_length(version) >= 7;
	if (battery[0] && read_uint(battery, 2, &adc) >= 0)
		millivolts = d.htw ? (int)adc : (int)((adc & 0x7FFF) * 3600 / 1024);

	sd_bus_match_signal(bus, &slot_hist, BLUEZ, history, PROPS_IFACE, "PropertiesChanged",
	                    on_history, &d);
	sd_bus_match_signal(bus, &slot_dev, BLUEZ, dev, PROPS_IFACE, "PropertiesChanged",
	                    on_device, &d);
	if (start_history(s, command, history) < 0) {
		result = VISIT_DROPPED;
		goto out;
	}
	d.last_packet = mono_secs();
	deadline = mono_secs() + DOWNLOAD_SECS;
	while (!d.done && mono_secs() < deadline && mono_secs() - d.last_packet < QUIET_SECS) {
		int r = sd_bus_process(bus, NULL);

		if (r < 0)
			break;
		if (r == 0)
			sd_bus_wait(bus, 500000);
	}
	n = write_rows(&d, millivolts);
	say("%s %s: %s, battery %d mV, clock %+ld s, %d packets, %d gap rows added\n", s->addr,
	    s->name, d.htw ? "HT.w" : "HT1", millivolts, -(long)d.shift, d.packets, n);
	result = VISIT_OK;
out:
	sd_bus_slot_unref(slot_hist);
	sd_bus_slot_unref(slot_dev);
	sd_bus_call_method(bus, BLUEZ, dev, DEVICE_IFACE, "Disconnect", NULL, NULL, "");
	set_trusted(dev, 0);
	free(d.recs);
	return result;
}

/*
 * Visits a sensor, and once more if the connection dropped, or for its first
 * reading if it was activated.
 */
static int visit_sensor(struct sensor *s, int clock_only, int quiet)
{
	int r = visit_once(s, clock_only, quiet);

	if (r == VISIT_ACTIVATED)
		sleep(SETTLE_SECS);
	if (r == VISIT_ACTIVATED || r == VISIT_DROPPED)
		visit_once(s, 0, 0);
	return r;
}

/*
 * Takes the lock that lets one ht1fill at a time talk to sensors, waiting
 * for it if `wait`. Returns a descriptor to close afterwards, or -1.
 */
static int lock_radio(int wait)
{
	int fd = open(readings_path, O_RDONLY | O_CLOEXEC);

	if (fd >= 0 && flock(fd, LOCK_EX | (wait ? 0 : LOCK_NB)) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

/* ---- watching for battery changes --------------------------------------- */

struct watched {
	char addr[18];
	time_t heard;              /* time of its newest row */
	time_t next;               /* when to look at it again */
	long wait;                 /* seconds between looks; 0 while it is heard */
};

static struct watched watched[MAX_SENSORS];
static int nwatched;

/* Takes in the rows added to the readings file since the last call. */
static void follow_rows(void)
{
	static long offset;
	static ino_t ino;
	char line[512];
	struct stat st;
	FILE *f = fopen(readings_path, "r");

	if (!f)
		return;
	if (fstat(fileno(f), &st) == 0 && (st.st_ino != ino || st.st_size < offset)) {
		ino = st.st_ino;
		offset = 0;
	}
	fseek(f, offset, SEEK_SET);
	while (fgets(line, sizeof line, f)) {
		char *addr = strchr(line, ',');
		time_t t;
		int i;

		if (!strchr(line, '\n') && feof(f))
			break;             /* incomplete last line: read it next time */
		offset = ftell(f);
		if (!addr || strlen(++addr) < 18 || addr[17] != ',' || !parse_time(line, &t))
			continue;
		addr[17] = '\0';
		for (i = 0; i < nwatched && strcmp(watched[i].addr, addr) != 0; i++)
			;
		if (i == MAX_SENSORS)
			continue;
		if (i == nwatched) {
			snprintf(watched[i].addr, sizeof watched[i].addr, "%s", addr);
			nwatched++;
		}
		if (t > watched[i].heard)
			watched[i].heard = t;
	}
	fclose(f);
}

/* Looks up a sensor's name in the names file (address,name lines). */
static int current_name(const char *names_path, const char *addr, char *name, size_t size)
{
	char line[160];
	FILE *f = fopen(names_path, "r");
	int found = 0;

	if (!f)
		return 0;
	while (!found && fgets(line, sizeof line, f)) {
		if (strlen(line) < 19 || line[17] != ',' || strncasecmp(line, addr, 17) != 0)
			continue;
		line[strcspn(line, "\r\n")] = '\0';
		snprintf(name, size, "%s", line + 18 + strspn(line + 18, " "));
		found = 1;
	}
	fclose(f);
	return found;
}

/* Runs until the bus connection fails. */
static void watch(const char *names_path)
{
	static struct sensor s;
	time_t start = time(NULL);

	for (;; sleep(POLL_SECS)) {
		time_t now;
		int i, r, silent = 0, current = 0, fd;
		struct watched *pick = NULL;
		char name[sizeof s.name];

		while ((r = sd_bus_process(bus, NULL)) > 0)
			;
		if (r < 0) {
			say("system bus: %s\n", strerror(-r));
			return;
		}
		follow_rows();
		now = time(NULL);
		for (i = 0; i < nwatched; i++) {
			struct watched *w = &watched[i];

			if (!current_name(names_path, w->addr, name, sizeof name))
				continue;
			current++;
			if (now - (w->heard > start ? w->heard : start) < SILENT_SECS) {
				w->wait = 0;
				w->next = 0;
				continue;
			}
			silent++;
			if (now >= w->next && (!pick || w->next < pick->next))
				pick = w;
		}
		if (!pick || (current > 1 && silent == current) || (fd = lock_radio(0)) < 0)
			continue;
		memset(&s, 0, sizeof s);
		snprintf(s.addr, sizeof s.addr, "%s", pick->addr);
		current_name(names_path, pick->addr, s.name, sizeof s.name);
		visit_sensor(&s, 1, pick->wait != 0);
		close(fd);
		pick->wait = pick->wait ? pick->wait * 2 : RETRY_SECS;
		if (pick->wait > RETRY_MAX_SECS)
			pick->wait = RETRY_MAX_SECS;
		pick->next = time(NULL) + pick->wait;
	}
}

int main(int argc, char **argv)
{
	long days = 3;
	time_t now = time(NULL);
	const char *activate_addr = NULL, *watch_names = NULL;
	int i, r, list_only = 0;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-f") == 0 && i + 1 < argc) {
			readings_path = argv[++i];
		} else if (strcmp(argv[i], "-o") == 0 && i + 1 < argc) {
			backfill_path = argv[++i];
		} else if (strcmp(argv[i], "-d") == 0 && i + 1 < argc) {
			days = atol(argv[++i]);
		} else if (strcmp(argv[i], "-n") == 0) {
			list_only = 1;
		} else if (strcmp(argv[i], "-w") == 0 && i + 1 < argc) {
			watch_names = argv[++i];
		} else if (strcmp(argv[i], "-A") == 0 && i + 1 < argc && strlen(argv[i + 1]) == 17) {
			activate_addr = argv[++i];
		} else if (strcmp(argv[i], "-i") == 0 && i + 1 < argc) {
			snprintf(adapter_path, sizeof adapter_path, "/org/bluez/%s", argv[++i]);
		} else {
			fprintf(stderr, "usage: %s [-i hci0] [-f readings.csv] [-o backfill.csv] [-d days] [-n]\n"
			        "       %s [-i hci0] [-f readings.csv] [-o backfill.csv] -w sensors.csv\n"
			        "       %s [-i hci0] -A AA:BB:CC:DD:EE:FF\n", argv[0], argv[0], argv[0]);
			return 2;
		}
	}
	if (activate_addr || watch_names) {
		r = sd_bus_open_system(&bus);
		if (r < 0) {
			say("system bus: %s\n", strerror(-r));
			return 1;
		}
		if (watch_names) {
			watch(watch_names);
			return 1;
		}
		lock_radio(1);
		return activate(activate_addr) < 0;
	}
	if (read_rows(readings_path, now - days * 86400) < 0) {
		say("%s: %s\n", readings_path, strerror(errno));
		return 1;
	}
	if (read_rows(backfill_path, now - days * 86400) < 0 && errno != ENOENT) {
		say("%s: %s\n", backfill_path, strerror(errno));
		return 1;
	}
	for (i = 0; i < nsensors; i++)
		find_gaps(&sensors[i], now);
	if (list_only) {
		for (i = 0; i < nsensors; i++)
			list_gaps(&sensors[i]);
		return 0;
	}

	r = sd_bus_open_system(&bus);
	if (r < 0) {
		say("system bus: %s\n", strerror(-r));
		return 1;
	}
	lock_radio(1);
	for (i = 0; i < nsensors; i++)
		visit_sensor(&sensors[i], 0, 0);
	sd_bus_flush_close_unref(bus);
	return 0;
}
