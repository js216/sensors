CFLAGS = -std=gnu99 -O2 -Wall -Wextra
PROGS = build/ht1scan build/ht1fill build/swbscan build/sps30log build/sensorweb

all: $(PROGS) data

build/ht1scan build/ht1fill build/swbscan: LDLIBS = -lsystemd

build/%: src/%.c
	@mkdir -p build
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

data:
	mkdir -p data

clean:
	rm -f $(PROGS)

.PHONY: all clean
