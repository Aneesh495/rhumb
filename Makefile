CC ?= clang
V ?= v
VFLAGS ?= -prod
V_MODULE_PATH ?= @vlib|@vmodules|$(CURDIR)/src

.PHONY: all build test clean bench fmt lint run

all: build

build:
	mkdir -p bin
	$(V) -path "$(V_MODULE_PATH)" $(VFLAGS) -o bin/rhumb src/main.v

build-dev:
	mkdir -p bin
	$(V) -path "$(V_MODULE_PATH)" -g -o bin/rhumb src/main.v

test:
	$(V) test src/core
	$(V) test src/graph
	$(V) test src/routing
	$(V) test src/matcher
	$(V) test src/tiles
	$(V) test src/formats
	$(V) test src/navigation
	$(V) test src/server
	$(V) test tests

bench:
	mkdir -p bin
	$(V) -prod -o bin/bench_routing benches/bench_routing.v
	./bin/bench_routing

fmt:
	$(V) fmt -w src tests benches

clean:
	rm -rf bin/ tmp/ *.o *.dylib *.so *.a
