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
	find src -type f -name '*_test.v' -exec sh -ec 'v=$$1; paths=$$2; shift 2; for file do echo "Testing $$file"; "$$v" -path "$$paths" "$$file"; done' sh "$(V)" "$(V_MODULE_PATH)" {} +

bench:
	mkdir -p bin
	$(V) -path "$(V_MODULE_PATH)" $(VFLAGS) -o bin/bench_routing benches/bench_routing.v
	./bin/bench_routing

fmt:
	$(V) fmt -w src tests benches

clean:
	rm -rf bin/ tmp/ *.o *.dylib *.so *.a
