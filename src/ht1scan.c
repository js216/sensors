/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * ht1scan - log SensorPush HT1 and HT.w temperature/humidity broadcasts.
 *
 * Gets advertisements from bluetoothd over the D-Bus system bus, so it runs
 * as an ordinary user with no capabilities and no Bluetooth sockets. It
 * registers a BlueZ advertisement monitor (org.bluez.AdvertisementMonitor1)
 * whose patterns match SensorPush packets. While a monitor is registered the
 * kernel scans passively: the radio only listens, and the sensors never
 * receive a scan request. BlueZ hands each matching advertisement to the
 * device's org.bluez.Device1 object, and this program reads it from the
 * InterfacesAdded and PropertiesChanged signals. One CSV row is printed each
 * time a sensor reports a reading that differs from the previous one it sent.
 *
 * The monitor API is one of bluetoothd's experimental D-Bus interfaces, so
 * bluetoothd needs "Experimental = true" in the [General] section of
 * /etc/bluetooth/main.conf.
 *
 * Getting every advertisement: bluetoothd keeps a device's manufacturer data
 * between advertisements and signals only entries that are new or changed,
 * so a reading that returns to a value it had earlier would not be signalled.
 * After each advertisement from a sensor, its device object is therefore
 * removed (Adapter1.RemoveDevice, which bluetoothd allows any user to call);
 * the next advertisement creates a fresh object holding only that packet.
 * Only devices that are not paired, bonded, trusted or connected are removed.
 *
 * Build:  make  (or cc -std=gnu99 -O2 -o build/ht1scan src/ht1scan.c -lsystemd)
 *         (needs the sd-bus headers, Debian package libsystemd-dev)
 * Run:    ./ht1scan [-i hci0] [-n sensors.csv] [-b backfill.csv] >> readings.csv
 *
 * Output: time,address,name,temp_c,rh_pct,rssi  (header written when stdout
 * is an empty regular file). Diagnostics go to stderr.
 *
 * Backfill: this program is the only writer of its output file. ht1fill
 * writes the rows it recovers from the sensors' memory to a separate file
 * (-b, default backfill.csv), holding an flock on it while it writes.
 * Every BACKFILL_SECS this program takes that lock, copies the file's
 * complete lines to its output, and deletes the file; if the file is busy
 * it tries again later. It never takes a file that is its own output, and
 * keeps the file when writing the rows out fails.
 *
 * Names: an optional CSV file of "address,name" lines (a header line is
 * skipped). It is re-read when its modification time changes, so a rename
 * applies to rows written from then on; earlier rows keep the old name.
 *
 * Which devices are SensorPush sensors: readings are accepted only from
 * addresses marked as one of the models below, or listed in the names file.
 *  - HT1: marked by an iBeacon frame carrying the HT1 service UUID
 *    EF090000-11D6-42BA-93B8-9DD7EC090AA9, or by that UUID in the device's
 *    UUIDs. Its readings come in a 4-byte manufacturer-data field.
 *  - HT.w: marked by the service UUID EF090000-11D6-42BA-93B8-9DD7EC090AB0
 *    in its UUIDs, or by a name containing "HT.w". Its readings come in a
 *    5-byte manufacturer-data field. A passive scan receives no scan
 *    responses, so an HT.w that sends its name and UUID only in its scan
 *    response is never marked; listing it in the names file makes its
 *    readings accepted.
 * An address in the names file without a mark is decoded as an HT1 when the
 * field is 4 bytes long and as an HT.w when it is 5 bytes long.
 *
 * BlueZ reports manufacturer data as a 16-bit company ID and the bytes after
 * it. SensorPush uses the company-ID slot for reading data, so the field is
 * put back together as b = ID low byte, ID high byte, then the bytes after.
 * Monitor pattern offsets count from b[0] too.
 *
 * HT1 reading (4 bytes):
 *   device type   = (b[3] & 0x7C) >> 2          (1 = HT1)
 *   humidity raw  = b[0] | (b[1] & 0x0F) << 8   (12 bit)
 *   temp raw      = b[1] >> 4 | b[2] << 4 | (b[3] & 0x03) << 12   (14 bit)
 *   RH  = -6.0   + 125.0  * raw / 2^12   (clamped to 0..100)
 *   T   = -46.85 + 175.72 * raw / 2^14
 *
 * HT.w reading (5 bytes):
 *   page          = b[0] & 0x03                 (0 = reading)
 *   device type   = 64 + (b[0] >> 2)            (65 = HT.w)
 *   n             = b[1] | b[2] << 8 | b[3] << 16 | b[4] << 24
 *   T   = -40.0 + 0.0025 * (n % 66001)          (-40 .. 125 C)
 *   RH  =   0.0 + 0.0025 * (n / 66001 % 40001)  (0 .. 100 %)
 *
 * Values are computed in integer hundredths, so no floating point is needed.
 *
 * Keeping the monitor registered: bluetoothd drops it when it restarts. The
 * monitor is registered again when bluetoothd appears on the bus, and
 * whenever no manufacturer data has arrived for WATCHDOG_SECS.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <systemd/sd-bus.h>

#define WATCHDOG_SECS 60
#define MAX_DEVICES   64
#define MAX_NAMES     64
#define NAME_LEN      48

#define BLUEZ          "org.bluez"
#define DEVICE_IFACE   "org.bluez.Device1"
#define ADAPTER_IFACE  "org.bluez.Adapter1"
#define MONITOR_IFACE  "org.bluez.AdvertisementMonitor1"
#define MONMGR_IFACE   "org.bluez.AdvertisementMonitorManager1"
#define APP_PATH       "/ht1scan"
#define MONITOR_PATH   APP_PATH "/monitor0"
#define HT1_UUID       "ef090000-11d6-42ba-93b8-9dd7ec090aa9"
#define HTW_UUID       "ef090000-11d6-42ba-93b8-9dd7ec090ab0"
#define APPLE_ID       0x004C

/* iBeacon payload after the Apple company ID: type 0x02, length 0x15, UUID */
static const uint8_t ht1_beacon[18] = {
	0x02, 0x15,
	0xEF, 0x09, 0x00, 0x00, 0x11, 0xD6, 0x42, 0xBA,
	0x93, 0xB8, 0x9D, 0xD7, 0xEC, 0x09, 0x0A, 0xA9,
};

/* Models, also the length of their reading field */
#define MODEL_NONE 0
#define MODEL_HT1  4
#define MODEL_HTW  5
#define READING_MAX 5

struct device {
	uint8_t addr[6];     /* least significant byte first */
	int     model;       /* MODEL_* the device has identified itself as */
	int     rssi;        /* last RSSI BlueZ reported */
	int     removable;   /* 1: not paired, bonded, trusted or connected; 0: is; -1: unknown */
	unsigned held;       /* STATE_* flags that are true, valid when removable != -1 */
	int     removing;    /* a RemoveDevice or property query is in flight */
	int     have_last;
	uint8_t last[READING_MAX];   /* last reading field logged */
};

struct name {
	uint8_t addr[6];
	char    name[NAME_LEN];
};

static struct device devices[MAX_DEVICES];
static int ndevices;
static struct name names[MAX_NAMES];
static int nnames;
static const char *names_path = "sensors.csv";
static const char *backfill_path = "backfill.csv";
static time_t backfill_checked;
static time_t names_mtime = (time_t)-1;
static time_t names_checked;
static time_t last_data;
static volatile sig_atomic_t stop;

/* ---- names file ------------------------------------------------------- */

static int parse_addr(const char *s, uint8_t out[6])
{
	unsigned int b[6];
	int i;

	if (sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6)
		return 0;
	for (i = 0; i < 6; i++)
		out[i] = (uint8_t)b[5 - i];
	return 1;
}

static void load_names(void)
{
	FILE *f = fopen(names_path, "r");
	char line[128];

	nnames = 0;
	if (!f)
		return;
	while (nnames < MAX_NAMES && fgets(line, sizeof line, f)) {
		char *comma = strchr(line, ',');
		char *name, *end;

		if (!comma)
			continue;
		*comma = '\0';
		if (!parse_addr(line, names[nnames].addr))
			continue;   /* header or malformed line */
		name = comma + 1;
		while (*name == ' ')
			name++;
		end = name + strlen(name);
		while (end > name && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' '))
			*--end = '\0';
		snprintf(names[nnames].name, NAME_LEN, "%s", name);
		nnames++;
	}
	fclose(f);
}

/* Re-reads the names file when its mtime changes; checks at most once a second. */
static void refresh_names(time_t now)
{
	struct stat st;
	time_t mtime;

	if (now == names_checked)
		return;
	names_checked = now;
	mtime = stat(names_path, &st) == 0 ? st.st_mtime : (time_t)-1;
	if (mtime != names_mtime) {
		names_mtime = mtime;
		load_names();
	}
}

static const char *lookup_name(const uint8_t addr[6])
{
	int i;

	for (i = 0; i < nnames; i++)
		if (memcmp(names[i].addr, addr, 6) == 0)
			return names[i].name;
	return NULL;
}

/* ---- decoding and output ---------------------------------------------- */

static int ht1_decode(const uint8_t b[4], int *t100, int *rh100)
{
	long h, t;
	int rh;

	if (((b[3] & 0x7C) >> 2) != 1)
		return 0;
	h = b[0] | (long)(b[1] & 0x0F) << 8;
	t = b[1] >> 4 | (long)b[2] << 4 | (long)(b[3] & 0x03) << 12;
	*t100 = (int)((17572L * t + 8192) / 16384) - 4685;
	if (*t100 < -4000)          /* below the sensor's range: sent while it has no measurement */
		return 0;
	rh = (int)((12500L * h + 2048) / 4096) - 600;
	*rh100 = rh < 0 ? 0 : rh > 10000 ? 10000 : rh;
	return 1;
}

static int htw_decode(const uint8_t b[5], int *t100, int *rh100)
{
	uint32_t n;

	if (b[0] != (1 << 2 | 0))   /* device type 65, page 0 */
		return 0;
	n = b[1] | (uint32_t)b[2] << 8 | (uint32_t)b[3] << 16 | (uint32_t)b[4] << 24;
	/* steps of 0.0025 = 1/4 hundredth, rounded to the nearest hundredth */
	*t100 = (int)((n % 66001 + 2) / 4) - 4000;
	*rh100 = (int)((n / 66001 % 40001 + 2) / 4);
	return 1;
}

static void print_centi(int v)
{
	if (v < 0) {
		putchar('-');
		v = -v;
	}
	printf("%d.%02d", v / 100, v % 100);
}

/* Prints a CSV field, quoting it if it contains a comma or a quote. */
static void print_field(const char *s)
{
	if (!strpbrk(s, ",\"")) {
		fputs(s, stdout);
		return;
	}
	putchar('"');
	for (; *s; s++) {
		if (*s == '"')
			putchar('"');
		putchar(*s);
	}
	putchar('"');
}

static void emit(const uint8_t addr[6], const char *name, int t100, int rh100, int rssi)
{
	char ts[32];
	time_t now = time(NULL);
	struct tm tm;

	localtime_r(&now, &tm);
	strftime(ts, sizeof ts, "%Y-%m-%dT%H:%M:%S", &tm);
	printf("%s,%02X:%02X:%02X:%02X:%02X:%02X,", ts,
	       addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
	print_field(name ? name : "?");
	putchar(',');
	print_centi(t100);
	putchar(',');
	print_centi(rh100);
	printf(",%d\n", rssi);
	fflush(stdout);
}

static struct device *find_device(const uint8_t addr[6], int create)
{
	int i;

	for (i = 0; i < ndevices; i++)
		if (memcmp(devices[i].addr, addr, 6) == 0)
			return &devices[i];
	if (!create || ndevices == MAX_DEVICES)
		return NULL;
	memset(&devices[ndevices], 0, sizeof devices[0]);
	memcpy(devices[ndevices].addr, addr, 6);
	devices[ndevices].removable = -1;
	return &devices[ndevices++];
}

/* What one Device1 property set said about a device. */
/* Device1 properties that keep a device from being removed. */
#define STATE_PAIRED    1u
#define STATE_BONDED    2u
#define STATE_TRUSTED   4u
#define STATE_CONNECTED 8u
#define STATE_ALL       15u

static unsigned state_flag(const char *key)
{
	return strcmp(key, "Paired") == 0 ? STATE_PAIRED :
	       strcmp(key, "Bonded") == 0 ? STATE_BONDED :
	       strcmp(key, "Trusted") == 0 ? STATE_TRUSTED :
	       strcmp(key, "Connected") == 0 ? STATE_CONNECTED : 0;
}

struct report {
	int     mark;            /* MODEL_* mark, MODEL_NONE if none */
	uint8_t reading[READING_MAX];
	size_t  reading_len;     /* 0 if no reading field */
	int     have_mfg;        /* held ManufacturerData */
	int     have_rssi, rssi;
	unsigned state_seen;     /* STATE_* properties the report held */
	unsigned state_set;      /* those of them that were true */
};

/*
 * Handles a report from the device at addr (least significant byte first).
 * Returns the device's entry if it is a sensor, else NULL.
 */
static struct device *on_report(const uint8_t addr[6], const struct report *rep)
{
	const char *name;
	struct device *d;
	int model, ok, t100, rh100;

	refresh_names(time(NULL));
	name = lookup_name(addr);
	d = find_device(addr, rep->mark || name);
	if (!d)
		return NULL;
	if (rep->mark)
		d->model = rep->mark;
	if (rep->have_rssi)
		d->rssi = rep->rssi;
	/*
	 * A PropertiesChanged signal carries only the properties that changed,
	 * so a report with some of the flags updates just those; one with all
	 * of them replaces the lot.
	 */
	if (rep->state_seen == STATE_ALL)
		d->held = rep->state_set;
	else if (d->removable != -1)
		d->held = (d->held & ~rep->state_seen) | rep->state_set;
	if (rep->state_seen && (rep->state_seen == STATE_ALL || d->removable != -1))
		d->removable = d->held == 0;
	if (!rep->reading_len)
		return d;
	model = d->model ? d->model : name ? (int)rep->reading_len : MODEL_NONE;
	if (model != (int)rep->reading_len)
		return d;
	if (d->have_last && memcmp(d->last, rep->reading, rep->reading_len) == 0)
		return d;
	ok = model == MODEL_HT1 ? ht1_decode(rep->reading, &t100, &rh100)
	                        : htw_decode(rep->reading, &t100, &rh100);
	if (!ok)
		return d;
	memcpy(d->last, rep->reading, rep->reading_len);
	d->have_last = 1;
	emit(addr, name, t100, rh100, d->rssi);
	return d;
}

/* ---- BlueZ over D-Bus ------------------------------------------------- */

static sd_bus *bus;
static char adapter_path[32] = "/org/bluez/hci0";

/* Device object paths look like <adapter_path>/dev_D2_00_60_EB_7C_B7. */
static int path_addr(const char *path, uint8_t addr[6])
{
	size_t al = strlen(adapter_path);
	char text[18];
	int i;

	if (strncmp(path, adapter_path, al) != 0 || strncmp(path + al, "/dev_", 5) != 0)
		return 0;
	path += al + 5;
	if (strlen(path) != 17)
		return 0;
	for (i = 0; i < 17; i++)
		text[i] = path[i] == '_' ? ':' : path[i];
	text[17] = '\0';
	return parse_addr(text, addr);
}

static void device_path(const struct device *d, char *buf, size_t n)
{
	snprintf(buf, n, "%s/dev_%02X_%02X_%02X_%02X_%02X_%02X", adapter_path,
	         d->addr[5], d->addr[4], d->addr[3], d->addr[2], d->addr[1], d->addr[0]);
}

/* ---- removing device objects ---- */

static int on_removed(sd_bus_message *m, void *u, sd_bus_error *e)
{
	struct device *d = u;
	const sd_bus_error *err = sd_bus_message_get_error(m);

	(void)e;
	d->removing = 0;
	if (err && !sd_bus_error_has_name(err, "org.bluez.Error.DoesNotExist"))
		fprintf(stderr, "RemoveDevice: %s\n", err->message);
	return 0;
}

static void remove_device(struct device *d)
{
	char path[64];
	int r;

	device_path(d, path, sizeof path);
	r = sd_bus_call_method_async(bus, NULL, BLUEZ, adapter_path, ADAPTER_IFACE,
	                             "RemoveDevice", on_removed, d, "o", path);
	if (r < 0)
		fprintf(stderr, "RemoveDevice: %s\n", strerror(-r));
	else
		d->removing = 1;
}

/* Reply to GetAll(Device1): learns whether the device may be removed. */
static int on_device_state(sd_bus_message *m, void *u, sd_bus_error *e)
{
	struct device *d = u;
	int r;

	(void)e;
	d->removing = 0;
	if (sd_bus_message_is_method_error(m, NULL))
		return 0;
	r = sd_bus_message_enter_container(m, 'a', "{sv}");
	if (r < 0)
		return 0;
	d->held = 0;
	while (sd_bus_message_enter_container(m, 'e', "sv") > 0) {
		const char *key;
		int b;

		if (sd_bus_message_read(m, "s", &key) < 0)
			return 0;
		if (state_flag(key)) {
			if (sd_bus_message_read(m, "v", "b", &b) < 0)
				return 0;
			if (b)
				d->held |= state_flag(key);
		} else if (sd_bus_message_skip(m, "v") < 0) {
			return 0;
		}
		if (sd_bus_message_exit_container(m) < 0)
			return 0;
	}
	d->removable = d->held == 0;
	if (d->removable)
		remove_device(d);
	return 0;
}

/*
 * Removes the device object so that its next advertisement arrives whole,
 * after making sure the device is one that may be removed.
 */
static void recycle_device(struct device *d)
{
	char path[64];
	int r;

	if (d->removing || d->removable == 0)
		return;
	if (d->removable == 1) {
		remove_device(d);
		return;
	}
	device_path(d, path, sizeof path);
	r = sd_bus_call_method_async(bus, NULL, BLUEZ, path, "org.freedesktop.DBus.Properties",
	                             "GetAll", on_device_state, d, "s", DEVICE_IFACE);
	if (r >= 0)
		d->removing = 1;
}

/* ---- reading device properties ---- */

/*
 * Reads one ManufacturerData entry's value (a variant holding "ay") and
 * classifies the field it forms with the company ID.
 */
static int read_mfg_entry(sd_bus_message *m, uint16_t id, struct report *rep)
{
	const void *p;
	size_t n;
	int r;

	r = sd_bus_message_enter_container(m, 'v', "ay");
	if (r < 0)
		return r;
	r = sd_bus_message_read_array(m, 'y', &p, &n);
	if (r < 0)
		return r;
	if (id == APPLE_ID && n >= sizeof ht1_beacon &&
	    memcmp(p, ht1_beacon, sizeof ht1_beacon) == 0) {
		rep->mark = MODEL_HT1;
	} else if (n + 2 == MODEL_HT1 || n + 2 == MODEL_HTW) {
		rep->reading[0] = id & 0xFF;
		rep->reading[1] = id >> 8;
		memcpy(rep->reading + 2, p, n);
		rep->reading_len = n + 2;
	}
	return sd_bus_message_exit_container(m);
}

static int read_manufacturer_data(sd_bus_message *m, struct report *rep)
{
	int r;

	r = sd_bus_message_enter_container(m, 'v', "a{qv}");
	if (r < 0)
		return r;
	r = sd_bus_message_enter_container(m, 'a', "{qv}");
	if (r < 0)
		return r;
	while ((r = sd_bus_message_enter_container(m, 'e', "qv")) > 0) {
		uint16_t id;

		r = sd_bus_message_read(m, "q", &id);
		if (r < 0)
			return r;
		r = read_mfg_entry(m, id, rep);
		if (r < 0)
			return r;
		r = sd_bus_message_exit_container(m);
		if (r < 0)
			return r;
	}
	if (r < 0)
		return r;
	r = sd_bus_message_exit_container(m);
	if (r < 0)
		return r;
	rep->have_mfg = 1;
	return sd_bus_message_exit_container(m);
}

static int read_uuids(sd_bus_message *m, struct report *rep)
{
	const char *u;
	int r;

	r = sd_bus_message_enter_container(m, 'v', "as");
	if (r < 0)
		return r;
	r = sd_bus_message_enter_container(m, 'a', "s");
	if (r < 0)
		return r;
	while ((r = sd_bus_message_read(m, "s", &u)) > 0) {
		if (strcasecmp(u, HT1_UUID) == 0)
			rep->mark = MODEL_HT1;
		else if (strcasecmp(u, HTW_UUID) == 0)
			rep->mark = MODEL_HTW;
	}
	if (r < 0)
		return r;
	r = sd_bus_message_exit_container(m);
	if (r < 0)
		return r;
	return sd_bus_message_exit_container(m);
}

/*
 * Reads a Device1 property dictionary (a{sv}) and handles what it holds.
 * With with_data 0 the manufacturer data and RSSI are ignored: in
 * bluetoothd's object list at startup they may be old.
 */
static int read_device_props(sd_bus_message *m, const char *path, int with_data)
{
	struct report rep;
	struct device *d;
	uint8_t addr[6];
	int r;

	memset(&rep, 0, sizeof rep);
	r = sd_bus_message_enter_container(m, 'a', "{sv}");
	if (r < 0)
		return r;
	while ((r = sd_bus_message_enter_container(m, 'e', "sv")) > 0) {
		const char *key;

		r = sd_bus_message_read(m, "s", &key);
		if (r < 0)
			return r;
		if (strcmp(key, "UUIDs") == 0) {
			r = read_uuids(m, &rep);
		} else if (strcmp(key, "Name") == 0) {
			const char *s;

			r = sd_bus_message_read(m, "v", "s", &s);
			if (r >= 0 && strstr(s, "HT.w"))
				rep.mark = MODEL_HTW;
		} else if (state_flag(key)) {
			int b;

			r = sd_bus_message_read(m, "v", "b", &b);
			rep.state_seen |= state_flag(key);
			if (b)
				rep.state_set |= state_flag(key);
		} else if (strcmp(key, "RSSI") == 0 && with_data) {
			int16_t v;

			r = sd_bus_message_read(m, "v", "n", &v);
			rep.rssi = v;
			rep.have_rssi = 1;
		} else if (strcmp(key, "ManufacturerData") == 0 && with_data) {
			r = read_manufacturer_data(m, &rep);
		} else {
			r = sd_bus_message_skip(m, "v");
		}
		if (r < 0)
			return r;
		r = sd_bus_message_exit_container(m);
		if (r < 0)
			return r;
	}
	if (r < 0)
		return r;
	r = sd_bus_message_exit_container(m);
	if (r < 0)
		return r;
	if (!path_addr(path, addr))
		return 0;
	if (rep.have_mfg)
		last_data = time(NULL);
	if (!rep.mark && !rep.reading_len && !rep.state_seen)
		return 0;
	d = on_report(addr, &rep);
	if (d && rep.have_mfg)
		recycle_device(d);
	return 0;
}

/* Reads an interface dictionary (a{sa{sv}}) of the object at path. */
static int read_interfaces(sd_bus_message *m, const char *path, int with_data)
{
	int r;

	r = sd_bus_message_enter_container(m, 'a', "{sa{sv}}");
	if (r < 0)
		return r;
	while ((r = sd_bus_message_enter_container(m, 'e', "sa{sv}")) > 0) {
		const char *iface;

		r = sd_bus_message_read(m, "s", &iface);
		if (r < 0)
			return r;
		if (strcmp(iface, DEVICE_IFACE) == 0)
			r = read_device_props(m, path, with_data);
		else
			r = sd_bus_message_skip(m, "a{sv}");
		if (r < 0)
			return r;
		r = sd_bus_message_exit_container(m);
		if (r < 0)
			return r;
	}
	if (r < 0)
		return r;
	return sd_bus_message_exit_container(m);
}

/* PropertiesChanged(s interface, a{sv} changed, as invalidated) */
static int on_props_changed(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const char *iface;
	int r;

	(void)u;
	(void)e;
	r = sd_bus_message_read(m, "s", &iface);
	if (r < 0 || strcmp(iface, DEVICE_IFACE) != 0)
		return 0;
	r = read_device_props(m, sd_bus_message_get_path(m), 1);
	if (r < 0)
		fprintf(stderr, "bad PropertiesChanged: %s\n", strerror(-r));
	return 0;
}

/* InterfacesAdded(o path, a{sa{sv}} interfaces): a device object appeared */
static int on_interfaces_added(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const char *path;
	int r;

	(void)u;
	(void)e;
	r = sd_bus_message_read(m, "o", &path);
	if (r >= 0)
		r = read_interfaces(m, path, 1);
	if (r < 0)
		fprintf(stderr, "bad InterfacesAdded: %s\n", strerror(-r));
	return 0;
}

/* Learns models and pairing state of devices bluetoothd already knows. */
static void load_known_devices(void)
{
	sd_bus_error err = SD_BUS_ERROR_NULL;
	sd_bus_message *reply = NULL;
	int r;

	r = sd_bus_call_method(bus, BLUEZ, "/", "org.freedesktop.DBus.ObjectManager",
	                       "GetManagedObjects", &err, &reply, "");
	if (r < 0) {
		fprintf(stderr, "GetManagedObjects: %s\n", err.message ? err.message : strerror(-r));
		goto out;
	}
	r = sd_bus_message_enter_container(reply, 'a', "{oa{sa{sv}}}");
	while (r >= 0 && (r = sd_bus_message_enter_container(reply, 'e', "oa{sa{sv}}")) > 0) {
		const char *path;

		r = sd_bus_message_read(reply, "o", &path);
		if (r >= 0)
			r = read_interfaces(reply, path, 0);
		if (r >= 0)
			r = sd_bus_message_exit_container(reply);
	}
	if (r < 0)
		fprintf(stderr, "bad GetManagedObjects reply: %s\n", strerror(-r));
out:
	sd_bus_message_unref(reply);
	sd_bus_error_free(&err);
}

/* ---- the advertisement monitor ---- */

/*
 * Patterns: (offset into b, AD type, bytes). A packet matching any of them
 * is passed on by bluetoothd.
 */
struct pattern {
	uint8_t offset, len;
	uint8_t data[20];
};

static const struct pattern patterns[] = {
	/* HT1 iBeacon: Apple ID, then the beacon header and HT1 UUID */
	{ 0, 20, { 0x4C, 0x00, 0x02, 0x15,
	           0xEF, 0x09, 0x00, 0x00, 0x11, 0xD6, 0x42, 0xBA,
	           0x93, 0xB8, 0x9D, 0xD7, 0xEC, 0x09, 0x0A, 0xA9 } },
	/* HT1 reading: device type 1 in bits 2..6 of b[3] */
	{ 3, 1, { 0x04 } },
	{ 3, 1, { 0x05 } },
	{ 3, 1, { 0x06 } },
	{ 3, 1, { 0x07 } },
	/* HT.w reading: device type 65, page 0 */
	{ 0, 1, { 0x04 } },
};

#define AD_MFG_DATA 0xFF

static int prop_type(sd_bus *b, const char *path, const char *iface, const char *prop,
                     sd_bus_message *reply, void *u, sd_bus_error *e)
{
	(void)b; (void)path; (void)iface; (void)prop; (void)u; (void)e;
	return sd_bus_message_append(reply, "s", "or_patterns");
}

static int prop_patterns(sd_bus *b, const char *path, const char *iface, const char *prop,
                         sd_bus_message *reply, void *u, sd_bus_error *e)
{
	size_t i;
	int r;

	(void)b; (void)path; (void)iface; (void)prop; (void)u; (void)e;
	r = sd_bus_message_open_container(reply, 'a', "(yyay)");
	for (i = 0; r >= 0 && i < sizeof patterns / sizeof patterns[0]; i++) {
		r = sd_bus_message_open_container(reply, 'r', "yyay");
		if (r >= 0)
			r = sd_bus_message_append(reply, "yy", patterns[i].offset, AD_MFG_DATA);
		if (r >= 0)
			r = sd_bus_message_append_array(reply, 'y', patterns[i].data, patterns[i].len);
		if (r >= 0)
			r = sd_bus_message_close_container(reply);
	}
	if (r >= 0)
		r = sd_bus_message_close_container(reply);
	return r;
}

/* Release(), Activate(), DeviceFound(o), DeviceLost(o): bluetoothd's calls */
static int monitor_release(sd_bus_message *m, void *u, sd_bus_error *e)
{
	(void)u; (void)e;
	fprintf(stderr, "bluetoothd released the advertisement monitor\n");
	return sd_bus_reply_method_return(m, "");
}

static int monitor_activate(sd_bus_message *m, void *u, sd_bus_error *e)
{
	(void)u; (void)e;
	fprintf(stderr, "advertisement monitor active on %s\n", adapter_path);
	return sd_bus_reply_method_return(m, "");
}

static int monitor_device(sd_bus_message *m, void *u, sd_bus_error *e)
{
	(void)u; (void)e;
	return sd_bus_reply_method_return(m, "");
}

static const sd_bus_vtable monitor_vtable[] = {
	SD_BUS_VTABLE_START(0),
	SD_BUS_PROPERTY("Type", "s", prop_type, 0, SD_BUS_VTABLE_PROPERTY_CONST),
	SD_BUS_PROPERTY("Patterns", "a(yyay)", prop_patterns, 0, SD_BUS_VTABLE_PROPERTY_CONST),
	SD_BUS_METHOD("Release", "", "", monitor_release, 0),
	SD_BUS_METHOD("Activate", "", "", monitor_activate, 0),
	SD_BUS_METHOD("DeviceFound", "o", "", monitor_device, 0),
	SD_BUS_METHOD("DeviceLost", "o", "", monitor_device, 0),
	SD_BUS_VTABLE_END
};

static int on_registered(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const sd_bus_error *err = sd_bus_message_get_error(m);

	(void)u;
	(void)e;
	if (err)
		fprintf(stderr, "RegisterMonitor on %s: %s\n", adapter_path, err->message);
	return 0;
}

/*
 * Registers the monitor application with bluetoothd, dropping an earlier
 * registration first. Asynchronous: bluetoothd reads the monitor's
 * properties from this process before it replies.
 */
static void register_monitor(void)
{
	int r;

	sd_bus_call_method(bus, BLUEZ, adapter_path, MONMGR_IFACE, "UnregisterMonitor",
	                   NULL, NULL, "o", APP_PATH);
	r = sd_bus_call_method_async(bus, NULL, BLUEZ, adapter_path, MONMGR_IFACE,
	                             "RegisterMonitor", on_registered, NULL, "o", APP_PATH);
	if (r < 0)
		fprintf(stderr, "RegisterMonitor: %s\n", strerror(-r));
}

/* NameOwnerChanged(s name, s old_owner, s new_owner) for org.bluez */
static int on_bluez_owner(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const char *name, *old_owner, *new_owner;
	int i;

	(void)u;
	(void)e;
	if (sd_bus_message_read(m, "sss", &name, &old_owner, &new_owner) < 0)
		return 0;
	if (*new_owner) {
		fprintf(stderr, "bluetoothd appeared on the bus\n");
		for (i = 0; i < ndevices; i++) {
			devices[i].removing = 0;
			devices[i].removable = -1;
		}
		load_known_devices();
		register_monitor();
		last_data = time(NULL);
	} else {
		fprintf(stderr, "bluetoothd left the bus\n");
	}
	return 0;
}

/* ---- main ------------------------------------------------------------- */

static void on_signal(int sig)
{
	(void)sig;
	stop = 1;
}

/* ---- backfill --------------------------------------------------------- */

#define BACKFILL_SECS 10

/* Moves the complete rows of the backfill file to the output, then deletes it. */
static void take_backfill(time_t now)
{
	struct stat out, st, again;
	char line[512];
	FILE *f;
	int fd, rows = 0, partial = 0;

	if (now - backfill_checked < BACKFILL_SECS)
		return;
	backfill_checked = now;
	fd = open(backfill_path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) {
		if (errno != ENOENT)
			fprintf(stderr, "%s: %s\n", backfill_path, strerror(errno));
		return;
	}
	if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
		close(fd);              /* ht1fill is writing it: next time */
		return;
	}
	if (fstat(fd, &st) < 0 || !S_ISREG(st.st_mode) || st.st_nlink == 0) {
		close(fd);
		return;
	}
	if (fstat(STDOUT_FILENO, &out) == 0 && out.st_dev == st.st_dev && out.st_ino == st.st_ino) {
		fprintf(stderr, "%s is the output file; not taking it\n", backfill_path);
		close(fd);
		return;
	}
	f = fdopen(fd, "r");
	if (!f) {
		close(fd);
		return;
	}
	while (fgets(line, sizeof line, f)) {
		size_t len = strlen(line);

		if (len == 0 || line[len - 1] != '\n') {
			partial++;
			continue;
		}
		if (strncmp(line, "time,", 5) == 0)
			continue;
		fputs(line, stdout);
		rows++;
	}
	fflush(stdout);
	if (ferror(stdout)) {
		fprintf(stderr, "writing rows from %s failed; keeping it\n", backfill_path);
		fclose(f);
		return;
	}
	if (stat(backfill_path, &again) == 0 && again.st_dev == st.st_dev && again.st_ino == st.st_ino)
		unlink(backfill_path);
	fclose(f);                  /* releases the lock */
	fprintf(stderr, "took %d rows from %s%s\n", rows, backfill_path,
	        partial ? " (skipped an incomplete line)" : "");
}

static void usage(const char *prog)
{
	fprintf(stderr, "usage: %s [-i hciN] [-n names.csv] [-b backfill.csv]\n", prog);
	exit(2);
}

#ifndef HT1SCAN_NO_MAIN
int main(int argc, char **argv)
{
	struct sigaction sig;
	struct stat st;
	char match[256];
	int i, r;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-i") == 0 && i + 1 < argc) {
			const char *s = argv[++i];
			if (strncmp(s, "hci", 3) == 0)
				s += 3;
			snprintf(adapter_path, sizeof adapter_path, "/org/bluez/hci%d", atoi(s));
		} else if (strcmp(argv[i], "-n") == 0 && i + 1 < argc) {
			names_path = argv[++i];
		} else if (strcmp(argv[i], "-b") == 0 && i + 1 < argc) {
			backfill_path = argv[++i];
		} else {
			usage(argv[0]);
		}
	}

	r = sd_bus_open_system(&bus);
	if (r < 0) {
		fprintf(stderr, "cannot connect to the system bus: %s\n", strerror(-r));
		return 1;
	}

	r = sd_bus_add_object_manager(bus, NULL, APP_PATH);
	if (r >= 0)
		r = sd_bus_add_object_vtable(bus, NULL, MONITOR_PATH, MONITOR_IFACE,
		                             monitor_vtable, NULL);
	if (r < 0) {
		fprintf(stderr, "cannot export the monitor object: %s\n", strerror(-r));
		return 1;
	}

	snprintf(match, sizeof match,
	         "type='signal',sender='" BLUEZ "',interface='org.freedesktop.DBus.Properties',"
	         "member='PropertiesChanged',arg0='" DEVICE_IFACE "',path_namespace='%s'",
	         adapter_path);
	r = sd_bus_add_match(bus, NULL, match, on_props_changed, NULL);
	if (r >= 0)
		r = sd_bus_match_signal(bus, NULL, BLUEZ, "/", "org.freedesktop.DBus.ObjectManager",
		                        "InterfacesAdded", on_interfaces_added, NULL);
	if (r >= 0)
		r = sd_bus_add_match(bus, NULL,
		                     "type='signal',sender='org.freedesktop.DBus',"
		                     "interface='org.freedesktop.DBus',member='NameOwnerChanged',"
		                     "arg0='" BLUEZ "'", on_bluez_owner, NULL);
	if (r < 0) {
		fprintf(stderr, "cannot subscribe to BlueZ signals: %s\n", strerror(-r));
		return 1;
	}

	memset(&sig, 0, sizeof sig);
	sig.sa_handler = on_signal;
	sigemptyset(&sig.sa_mask);
	sigaction(SIGINT, &sig, NULL);
	sigaction(SIGTERM, &sig, NULL);
	signal(SIGPIPE, SIG_IGN);

	if (fstat(STDOUT_FILENO, &st) == 0 && S_ISREG(st.st_mode) && st.st_size == 0) {
		puts("time,address,name,temp_c,rh_pct,rssi");
		fflush(stdout);
	}

	load_known_devices();
	register_monitor();
	last_data = time(NULL);

	while (!stop) {
		take_backfill(time(NULL));
		r = sd_bus_process(bus, NULL);
		if (r < 0) {
			fprintf(stderr, "D-Bus connection lost: %s\n", strerror(-r));
			return 1;
		}
		if (r > 0)
			continue;
		if (ferror(stdout))
			break;
		if (time(NULL) - last_data > WATCHDOG_SECS) {
			fprintf(stderr, "no manufacturer data for %ds, registering the monitor again\n",
			        WATCHDOG_SECS);
			register_monitor();
			last_data = time(NULL);
		}
		r = sd_bus_wait(bus, 1000000);
		if (r < 0 && r != -EINTR) {
			fprintf(stderr, "sd_bus_wait: %s\n", strerror(-r));
			return 1;
		}
	}

	sd_bus_call_method(bus, BLUEZ, adapter_path, MONMGR_IFACE, "UnregisterMonitor",
	                   NULL, NULL, "o", APP_PATH);
	sd_bus_flush_close_unref(bus);
	return 0;
}
#endif
