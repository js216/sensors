/* SPDX-License-Identifier: GPL-3.0-only */
/*
 * sps30log - log air quality from the SPS30 board on a USB serial port.
 *
 * The board is a microcontroller behind a CH340 USB-serial adapter, with a
 * Sensirion SPS30 particle sensor and an environmental sensor. It answers
 * each "r\r\n" with one CSV line of 12 values:
 *   0-3    mass concentration PM1.0, PM2.5, PM4, PM10           (ug/m3)
 *   4-8    number concentration PM0.5, PM1.0, PM2.5, PM4, PM10  (#/cm3)
 *   9-11   temperature (C), pressure (hPa), relative humidity (%)
 * The board is polled once a second, and the averages of each clock minute
 * are written as one CSV row, stamped with the end of that minute:
 *
 *   time,pm1,pm2_5,pm4,pm10,temp_c,pressure_hpa,rh_pct
 *
 * (header written when stdout is an empty regular file). Diagnostics go to
 * stderr.
 *
 * Opening the port resets the board, which answers only after a few
 * seconds. While the particle sensor starts up it reports every particle
 * value as zero; such samples are left out of the averages.
 *
 * If the port cannot be opened, disappears, or stops answering for
 * MAX_SILENT polls in a row, it is opened again every RETRY_SECS.
 *
 * Build:  make  (or cc -std=gnu99 -O2 -o build/sps30log src/sps30log.c)
 * Run:    ./sps30log [-d /dev/ttyUSB0] >> air.csv
 *         The user needs read and write access to the port; on Debian that
 *         is membership of the group dialout.
 *
 * Values are handled in integer hundredths, so no floating point is needed.
 */

#define _DEFAULT_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define NFIELDS      12
#define NPARTICLE    9          /* fields 0-8 are particle values */
#define STARTUP_SECS 3          /* the board's start-up after the port opens */
#define REPLY_MS     1500
#define MAX_SILENT   30
#define RETRY_SECS   5

/* Fields written per row, in order, after the time. */
static const int out_field[] = { 0, 1, 2, 3, 9, 10, 11 };
#define NOUT ((int)(sizeof out_field / sizeof out_field[0]))

static const char *dev_path = "/dev/ttyUSB0";
static volatile sig_atomic_t stop;

/* Averages being collected for the clock minute `minute` (time / 60). */
static long minute = -1;
static long long sum[NFIELDS];
static long count;

/* ---- serial port ------------------------------------------------------ */

static int open_port(void)
{
	struct termios tio;
	int fd = open(dev_path, O_RDWR | O_NOCTTY | O_CLOEXEC);

	if (fd < 0)
		return -1;
	if (tcgetattr(fd, &tio) != 0) {
		close(fd);
		return -1;
	}
	cfmakeraw(&tio);
	cfsetispeed(&tio, B9600);
	cfsetospeed(&tio, B9600);
	tio.c_cflag |= CLOCAL | CREAD;
	tio.c_cflag &= ~(tcflag_t)CRTSCTS;
	tio.c_cc[VMIN] = 0;
	tio.c_cc[VTIME] = 0;
	if (tcsetattr(fd, TCSANOW, &tio) != 0) {
		close(fd);
		return -1;
	}
	sleep(STARTUP_SECS);
	tcflush(fd, TCIOFLUSH);
	return fd;
}

static long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000L + ts.tv_nsec / 1000000;
}

/*
 * Reads one line (without its line ending) within timeout_ms. Returns its
 * length, 0 if no complete line arrived in time, or -1 if the port failed.
 */
static int read_line(int fd, char *buf, size_t size, int timeout_ms)
{
	long deadline = now_ms() + timeout_ms;
	size_t len = 0;

	for (;;) {
		struct pollfd p = { fd, POLLIN, 0 };
		long left = deadline - now_ms();
		char c;
		ssize_t n;

		if (left <= 0)
			return 0;
		if (poll(&p, 1, (int)left) < 0) {
			if (errno == EINTR && !stop)
				continue;
			return -1;
		}
		if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
			return -1;
		if (!(p.revents & POLLIN))
			continue;
		n = read(fd, &c, 1);
		if (n < 0 && (errno == EINTR || errno == EAGAIN))
			continue;
		if (n <= 0)
			return -1;
		if (c == '\n') {
			while (len && buf[len - 1] == '\r')
				len--;
			buf[len] = '\0';
			return (int)len;
		}
		if (len + 1 < size)
			buf[len++] = c;
	}
}

/* ---- values ----------------------------------------------------------- */

/* Parses a decimal such as "-3.5" or "1024.53" into hundredths. */
static int parse_centi(const char *s, char **end, long *out)
{
	long v = 0;
	int neg = 0, digits = 0, i;

	if (*s == '-') {
		neg = 1;
		s++;
	}
	while (*s >= '0' && *s <= '9' && v < 100000000L) {
		v = v * 10 + (*s++ - '0');
		digits++;
	}
	if (!digits)
		return 0;
	v *= 100;
	if (*s == '.') {
		s++;
		for (i = 0; *s >= '0' && *s <= '9'; i++, s++)
			if (i < 2)
				v += (*s - '0') * (i == 0 ? 10 : 1);
	}
	*out = neg ? -v : v;
	*end = (char *)s;
	return 1;
}

/* Splits a reply into its NFIELDS values; 0 if it is not a full reply. */
static int parse_reply(char *s, long v[NFIELDS])
{
	int i;

	for (i = 0; i < NFIELDS; i++) {
		if (!parse_centi(s, &s, &v[i]))
			return 0;
		if (*s != (i == NFIELDS - 1 ? '\0' : ','))
			return 0;
		s++;
	}
	return 1;
}

static void print_centi(long long v)
{
	if (v < 0) {
		putchar('-');
		v = -v;
	}
	printf("%lld.%02lld", v / 100, v % 100);
}

/* Writes the row for the collected minute, if it has samples. */
static void write_minute(void)
{
	time_t end = (time_t)(minute + 1) * 60;
	struct tm tm;
	char ts[32];
	int i;

	if (count == 0)
		return;
	localtime_r(&end, &tm);
	strftime(ts, sizeof ts, "%Y-%m-%dT%H:%M:%S", &tm);
	fputs(ts, stdout);
	for (i = 0; i < NOUT; i++) {
		long long s = sum[out_field[i]];

		putchar(',');
		print_centi((s + (s >= 0 ? count / 2 : -(count / 2))) / count);
	}
	putchar('\n');
	fflush(stdout);
}

/* Adds a sample taken at time t, first writing out a finished minute. */
static void add_sample(time_t t, const long v[NFIELDS])
{
	int i;

	if (t / 60 != minute) {
		write_minute();
		minute = (long)(t / 60);
		memset(sum, 0, sizeof sum);
		count = 0;
	}
	for (i = 0; i < NFIELDS; i++)
		sum[i] += v[i];
	count++;
}

static int particles_zero(const long v[NFIELDS])
{
	int i;

	for (i = 0; i < NPARTICLE; i++)
		if (v[i] != 0)
			return 0;
	return 1;
}

/* ---- main ------------------------------------------------------------- */

static void on_signal(int sig)
{
	(void)sig;
	stop = 1;
}

/* Polls an open port until it fails, goes silent, or a signal arrives. */
static void poll_board(int fd)
{
	int silent = 0;

	while (!stop) {
		long start = now_ms(), v[NFIELDS], left;
		char line[256];
		int n;

		tcflush(fd, TCIFLUSH);
		if (write(fd, "r\r\n", 3) != 3) {
			fprintf(stderr, "write to %s: %s\n", dev_path, strerror(errno));
			return;
		}
		n = read_line(fd, line, sizeof line, REPLY_MS);
		if (n < 0) {
			if (!stop)
				fprintf(stderr, "%s stopped working\n", dev_path);
			return;
		}
		if (n > 0 && parse_reply(line, v)) {
			silent = 0;
			if (!particles_zero(v))
				add_sample(time(NULL), v);
		} else if (++silent == MAX_SILENT) {
			fprintf(stderr, "no valid reply from %s in %d polls\n", dev_path, MAX_SILENT);
			return;
		}
		left = 1000 - (now_ms() - start);
		if (left > 0)
			usleep((useconds_t)left * 1000);
	}
}

int main(int argc, char **argv)
{
	struct sigaction sig;
	struct stat st;
	int i, reported = 0;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-d") == 0 && i + 1 < argc) {
			dev_path = argv[++i];
		} else {
			fprintf(stderr, "usage: %s [-d /dev/ttyUSB0]\n", argv[0]);
			return 2;
		}
	}

	memset(&sig, 0, sizeof sig);
	sig.sa_handler = on_signal;
	sigemptyset(&sig.sa_mask);
	sigaction(SIGINT, &sig, NULL);
	sigaction(SIGTERM, &sig, NULL);
	signal(SIGPIPE, SIG_IGN);

	if (fstat(STDOUT_FILENO, &st) == 0 && S_ISREG(st.st_mode) && st.st_size == 0) {
		puts("time,pm1,pm2_5,pm4,pm10,temp_c,pressure_hpa,rh_pct");
		fflush(stdout);
	}

	while (!stop && !ferror(stdout)) {
		int fd = open_port();

		if (fd < 0) {
			if (!reported)
				fprintf(stderr, "cannot open %s: %s; retrying every %ds\n",
				        dev_path, strerror(errno), RETRY_SECS);
			reported = 1;
			sleep(RETRY_SECS);
			continue;
		}
		fprintf(stderr, "reading %s\n", dev_path);
		reported = 0;
		poll_board(fd);
		close(fd);
		if (!stop)
			sleep(RETRY_SECS);
	}
	return 0;
}
