/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * swbscan - log a SwitchBot Meter Pro CO2's temperature, humidity and CO2.
 *
 * Gets advertisements from bluetoothd over the D-Bus system bus, so it runs
 * as an ordinary user with no capabilities and no Bluetooth sockets. It
 * registers a BlueZ advertisement monitor (org.bluez.AdvertisementMonitor1)
 * matching SwitchBot manufacturer data, which keeps the scan passive, and
 * reads the data from the device object's InterfacesAdded and
 * PropertiesChanged signals. bluetoothd needs "Experimental = true" in the
 * [General] section of /etc/bluetooth/main.conf for the monitor API.
 *
 * The meter changes its data only now and then, and bluetoothd signals
 * manufacturer data only when it differs from what the device object
 * holds. So after each packet the device object is removed
 * (Adapter1.RemoveDevice), and the next packet arrives whole in a fresh
 * object. This is skipped while the meter is paired, bonded, trusted or
 * connected.
 *
 * The meter's manufacturer data (company ID 0x0969, bytes after the ID):
 *   0-5    the meter's address
 *   6      packet counter
 *   8      bits 0-3: tenths of a degree C
 *   9      bit 7: temperature sign (1 = positive), bits 0-6: whole degrees C
 *   10     bits 0-6: relative humidity, %
 *   13-14  CO2, ppm, big-endian (the sensor's range is 400-9999)
 * (layout as decoded by the pySwitchbot library). The counter changes when
 * the data does.
 *
 * Each clock minute's packets are averaged into one CSV row, stamped with
 * the end of that minute:
 *
 *   time,temp_c,rh_pct,co2_ppm,name
 *
 * where name is the meter's name in the names file (address,name lines,
 * shared with ht1scan), read when the row is written, or its address if
 * the file does not list it. Renaming it there labels only later rows.
 *
 * (header written when stdout is an empty regular file). Diagnostics go to
 * stderr.
 *
 * Build:  make  (or cc -std=gnu99 -O2 -o build/swbscan src/swbscan.c -lsystemd)
 * Run:    ./swbscan -a B0:E9:FE:97:09:C4 [-i hci0] [-n sensors.csv] >> co2.csv
 */

#define _GNU_SOURCE

#include <ctype.h>
#include <errno.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <systemd/sd-bus.h>

#define BLUEZ          "org.bluez"
#define DEVICE_IFACE   "org.bluez.Device1"
#define MONITOR_IFACE  "org.bluez.AdvertisementMonitor1"
#define MONMGR_IFACE   "org.bluez.AdvertisementMonitorManager1"
#define APP_PATH       "/swbscan"
#define MONITOR_PATH   APP_PATH "/monitor0"

#define SWITCHBOT_ID   0x0969
#define AD_MFG_DATA    0xFF
#define MIN_DATA       15          /* bytes after the company ID */
#define MAX_CO2        9999
#define WATCHDOG_SECS  300         /* re-register the monitor after this long without data */

static sd_bus *bus;
static const char *meter_addr;
static const char *names_path = "sensors.csv";
static char adapter_path[64] = "/org/bluez/hci0";
static char device_path[96];       /* the meter's device object */
static volatile sig_atomic_t stop;
static time_t last_data;

/* Sums for the clock minute `minute` (time / 60). */
static long minute = -1;
static long long sum_t, sum_h, sum_c;   /* tenths of a degree, %, ppm */
static long count;

/*
 * Which of Paired, Bonded, Trusted, Connected are true for the meter's
 * device object (bits 0-3), or -1 if not known.
 */
static int held = -1;
static int removing;               /* a RemoveDevice call is in flight */
static int got_packet;             /* the message being read held a packet */

/* ---- output ------------------------------------------------------------ */

/* The meter's name from the names file, or its address. */
static void meter_name(char *out, size_t size)
{
	FILE *f = fopen(names_path, "r");
	char line[128];

	snprintf(out, size, "%s", meter_addr);
	if (!f)
		return;
	while (fgets(line, sizeof line, f)) {
		char *name = strchr(line, ','), *end;

		if (!name || name - line != 17 || strncasecmp(line, meter_addr, 17) != 0)
			continue;
		name++;
		while (*name == ' ')
			name++;
		end = name + strlen(name);
		while (end > name && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' '))
			*--end = '\0';
		if (*name && !strchr(name, ','))
			snprintf(out, size, "%s", name);
		break;
	}
	fclose(f);
}

static void write_minute(void)
{
	time_t end = (time_t)(minute + 1) * 60;
	long long t;
	struct tm tm;
	char ts[32], name[64];

	if (count == 0)
		return;
	meter_name(name, sizeof name);
	localtime_r(&end, &tm);
	strftime(ts, sizeof ts, "%Y-%m-%dT%H:%M:%S", &tm);
	/* temperature in hundredths, from tenths: 10 * sum / count, rounded */
	t = (10 * sum_t * 2 + (sum_t >= 0 ? count : -count)) / (2 * count);
	printf("%s,%s%lld.%02lld,%lld.%02lld,%lld,%s\n", ts, t < 0 ? "-" : "", llabs(t) / 100,
	       llabs(t) % 100, (100 * sum_h + count / 2) / count / 100,
	       (100 * sum_h + count / 2) / count % 100, (sum_c + count / 2) / count, name);
	fflush(stdout);
}

static void add_sample(time_t now, int tenths, int rh, int co2)
{
	if (now / 60 != minute) {
		write_minute();
		minute = (long)(now / 60);
		sum_t = sum_h = sum_c = 0;
		count = 0;
	}
	sum_t += tenths;
	sum_h += rh;
	sum_c += co2;
	count++;
}

/* Decodes one packet's data (the bytes after the company ID). */
static void on_packet(const uint8_t *p, size_t n)
{
	int tenths, rh, co2;

	if (n < MIN_DATA)
		return;
	last_data = time(NULL);
	got_packet = 1;
	tenths = (p[9] & 0x7F) * 10 + (p[8] & 0x0F);
	if (!(p[9] & 0x80))
		tenths = -tenths;
	rh = p[10] & 0x7F;
	co2 = p[13] << 8 | p[14];
	if ((tenths == 0 && rh == 0) || co2 > MAX_CO2)
		return;
	add_sample(time(NULL), tenths, rh, co2);
}

/* ---- reading device properties ---------------------------------------- */

/* Reads a ManufacturerData value (a{qv}) and handles SwitchBot's entry. */
static int read_manufacturer_data(sd_bus_message *m)
{
	int r = sd_bus_message_enter_container(m, 'v', "a{qv}");

	if (r < 0)
		return r;
	r = sd_bus_message_enter_container(m, 'a', "{qv}");
	while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "qv")) > 0) {
		uint16_t id;
		const void *p;
		size_t n;

		if ((r = sd_bus_message_read(m, "q", &id)) < 0)
			return r;
		if (id == SWITCHBOT_ID) {
			if ((r = sd_bus_message_enter_container(m, 'v', "ay")) < 0 ||
			    (r = sd_bus_message_read_array(m, 'y', &p, &n)) < 0 ||
			    (r = sd_bus_message_exit_container(m)) < 0)
				return r;
			on_packet(p, n);
		} else if ((r = sd_bus_message_skip(m, "v")) < 0) {
			return r;
		}
		r = sd_bus_message_exit_container(m);
	}
	if (r >= 0)
		r = sd_bus_message_exit_container(m);
	if (r >= 0)
		r = sd_bus_message_exit_container(m);
	return r;
}

static int state_bit(const char *key)
{
	return strcmp(key, "Paired") == 0 ? 1 : strcmp(key, "Bonded") == 0 ? 2 :
	       strcmp(key, "Trusted") == 0 ? 4 : strcmp(key, "Connected") == 0 ? 8 : 0;
}

/*
 * Reads a{sv} of Device1 properties, acting on ManufacturerData and
 * updating `held`. `all` says the message holds every property (a new
 * object or GetAll) rather than only changed ones.
 */
static int read_device_props(sd_bus_message *m, int all)
{
	int r = sd_bus_message_enter_container(m, 'a', "{sv}");
	int seen = 0, set = 0;

	while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "sv")) > 0) {
		const char *key;
		int b;

		if ((r = sd_bus_message_read(m, "s", &key)) < 0)
			return r;
		if (strcmp(key, "ManufacturerData") == 0) {
			r = read_manufacturer_data(m);
		} else if (state_bit(key)) {
			r = sd_bus_message_read(m, "v", "b", &b);
			seen |= state_bit(key);
			if (b)
				set |= state_bit(key);
		} else {
			r = sd_bus_message_skip(m, "v");
		}
		if (r >= 0)
			r = sd_bus_message_exit_container(m);
	}
	if (r >= 0)
		r = sd_bus_message_exit_container(m);
	if (all)
		held = set;
	else if (held >= 0)
		held = (held & ~seen) | set;
	return r;
}

static int on_removed(sd_bus_message *m, void *u, sd_bus_error *e)
{
	(void)m; (void)u; (void)e;
	removing = 0;
	return 0;
}

/* Learns `held` from the device object, if it exists. */
static void read_state(void)
{
	sd_bus_message *reply = NULL;

	if (sd_bus_call_method(bus, BLUEZ, device_path, "org.freedesktop.DBus.Properties", "GetAll",
	                       NULL, &reply, "s", DEVICE_IFACE) >= 0) {
		int saved = got_packet;

		read_device_props(reply, 1);
		got_packet = saved;
	}
	sd_bus_message_unref(reply);
}

/* After a packet, removes the device object so the next packet arrives whole. */
static void recycle(void)
{
	if (!got_packet || removing)
		return;
	got_packet = 0;
	if (held < 0)
		read_state();
	if (held != 0)
		return;
	if (sd_bus_call_method_async(bus, NULL, BLUEZ, adapter_path, "org.bluez.Adapter1",
	                             "RemoveDevice", on_removed, NULL, "o", device_path) >= 0)
		removing = 1;
}

/* PropertiesChanged(s iface, a{sv} changed, as invalidated) on the meter */
static int on_props_changed(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const char *iface;

	(void)u;
	(void)e;
	if (sd_bus_message_read(m, "s", &iface) >= 0 && strcmp(iface, DEVICE_IFACE) == 0) {
		read_device_props(m, 0);
		recycle();
	}
	return 0;
}

/* InterfacesAdded(o path, a{sa{sv}} interfaces) */
static int on_interfaces_added(sd_bus_message *m, void *u, sd_bus_error *e)
{
	const char *path;
	int r;

	(void)u;
	(void)e;
	if (sd_bus_message_read(m, "o", &path) < 0 || strcmp(path, device_path) != 0)
		return 0;
	r = sd_bus_message_enter_container(m, 'a', "{sa{sv}}");
	while (r >= 0 && (r = sd_bus_message_enter_container(m, 'e', "sa{sv}")) > 0) {
		const char *iface;

		if ((r = sd_bus_message_read(m, "s", &iface)) < 0)
			break;
		if (strcmp(iface, DEVICE_IFACE) == 0)
			r = read_device_props(m, 1);
		else
			r = sd_bus_message_skip(m, "a{sv}");
		if (r >= 0)
			r = sd_bus_message_exit_container(m);
	}
	recycle();
	return 0;
}

/* ---- the advertisement monitor ----------------------------------------- */

static int prop_type(sd_bus *b, const char *path, const char *iface, const char *prop,
                     sd_bus_message *reply, void *u, sd_bus_error *e)
{
	(void)b; (void)path; (void)iface; (void)prop; (void)u; (void)e;
	return sd_bus_message_append(reply, "s", "or_patterns");
}

/* One pattern: manufacturer data starting with SwitchBot's company ID. */
static int prop_patterns(sd_bus *b, const char *path, const char *iface, const char *prop,
                         sd_bus_message *reply, void *u, sd_bus_error *e)
{
	static const uint8_t id[2] = { SWITCHBOT_ID & 0xFF, SWITCHBOT_ID >> 8 };
	int r;

	(void)b; (void)path; (void)iface; (void)prop; (void)u; (void)e;
	r = sd_bus_message_open_container(reply, 'a', "(yyay)");
	if (r >= 0)
		r = sd_bus_message_open_container(reply, 'r', "yyay");
	if (r >= 0)
		r = sd_bus_message_append(reply, "yy", 0, AD_MFG_DATA);
	if (r >= 0)
		r = sd_bus_message_append_array(reply, 'y', id, sizeof id);
	if (r >= 0)
		r = sd_bus_message_close_container(reply);
	if (r >= 0)
		r = sd_bus_message_close_container(reply);
	return r;
}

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

	(void)u;
	(void)e;
	if (sd_bus_message_read(m, "sss", &name, &old_owner, &new_owner) < 0)
		return 0;
	if (*new_owner) {
		fprintf(stderr, "bluetoothd appeared on the bus\n");
		held = -1;
		removing = 0;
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

static void usage(const char *prog)
{
	fprintf(stderr, "usage: %s -a AA:BB:CC:DD:EE:FF [-i hciN] [-n sensors.csv]\n", prog);
	exit(2);
}

int main(int argc, char **argv)
{
	const char *addr = NULL;
	struct sigaction sig;
	struct stat st;
	char match[256];
	int i, n, r;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-a") == 0 && i + 1 < argc) {
			addr = argv[++i];
		} else if (strcmp(argv[i], "-n") == 0 && i + 1 < argc) {
			names_path = argv[++i];
		} else if (strcmp(argv[i], "-i") == 0 && i + 1 < argc) {
			const char *s = argv[++i];
			if (strncmp(s, "hci", 3) == 0)
				s += 3;
			snprintf(adapter_path, sizeof adapter_path, "/org/bluez/hci%d", atoi(s));
		} else {
			usage(argv[0]);
		}
	}
	if (!addr || strlen(addr) != 17)
		usage(argv[0]);
	meter_addr = addr;
	n = snprintf(device_path, sizeof device_path, "%s/dev_", adapter_path);
	for (i = 0; addr[i]; i++)
		device_path[n + i] = addr[i] == ':' ? '_' : (char)toupper((unsigned char)addr[i]);
	device_path[n + i] = '\0';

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
	         "member='PropertiesChanged',arg0='" DEVICE_IFACE "',path='%s'", device_path);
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
		puts("time,temp_c,rh_pct,co2_ppm,name");
		fflush(stdout);
	}

	register_monitor();
	last_data = time(NULL);

	while (!stop) {
		r = sd_bus_process(bus, NULL);
		if (r < 0) {
			fprintf(stderr, "D-Bus connection lost: %s\n", strerror(-r));
			return 1;
		}
		if (r > 0)
			continue;
		if (ferror(stdout))
			break;
		if (minute >= 0 && time(NULL) / 60 != minute) {
			write_minute();
			minute = -1;
			count = 0;
		}
		if (time(NULL) - last_data > WATCHDOG_SECS) {
			fprintf(stderr, "no data from %s for %ds, registering the monitor again\n",
			        addr, WATCHDOG_SECS);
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
