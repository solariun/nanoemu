# arduinoEmu - Arduino Nano / Mega / ATtiny2313 / Zero / Due emulator with a terminal debugger (C++11; UI: Graphicx).
#
#   make            arduinoemu (and build/lib/libarduinoemu.a, build/lib/libgraphicx.a); first fetches /
#                   updates the submodules (recursively): make UPDATE=0 leaves them alone
#   make lib        build/lib/libarduinoemu.a only: the machines as a library (headers in include/arduinoemu)
#   make test       build and run tests/test_arduinoemu (offscreen UI tests included)
#   make examples   rebuild the example firmware (needs arduino-cli with the arduino:avr core)
#   make logos      regenerate logos/ from tools/logo.cpp
#   make clean
#
# Variables: GRAPHICX=path (default external/Graphicx, the submodule), UPDATE=0 (no submodule
# update), CXX=..., CXXFLAGS=... (e.g. sanitizers:
# make clean && CXXFLAGS="-O1 -g -fsanitize=address,undefined" make test).

# Submodules: `make` fetches / updates them (recursively) first; `make UPDATE=0` leaves them alone.
UPDATE ?= 1
ifeq ($(UPDATE),1)
ifneq ($(wildcard .git),)
SUBMODULES_UPDATED := $(shell git submodule sync --recursive >/dev/null 2>&1; git submodule update --init --recursive >/dev/null 2>&1 || echo "warning: git submodule update failed (offline?); building with the submodules as they are; UPDATE=0 skips this" >&2)
endif
endif

CXX      ?= c++
GRAPHICX ?= external/Graphicx
CXXFLAGS ?= -O2 -Wall -Wextra -Wno-unused-parameter
# Always added, even when CXXFLAGS is given on the command line (make CXXFLAGS="-O2 -Werror").
NANO_FLAGS = -std=c++11 -MMD -MP -Iinclude -I$(GRAPHICX)/include -isystem $(GRAPHICX)/third_party
# the library builds with no Graphicx at all
LIB_FLAGS  = -std=c++11 -MMD -MP -Iinclude

ifeq ($(shell uname),Darwin)
LIBS =
else
LIBS = -lutil
endif

ifeq ($(wildcard $(GRAPHICX)/include/graphicx/charts.h),)
  $(error Graphicx not found at $(GRAPHICX): run "git submodule update --init --recursive" (or set GRAPHICX=path))
endif

GFX_SRCS := $(wildcard $(GRAPHICX)/src/*.cpp)
GFX_OBJS := $(patsubst $(GRAPHICX)/src/%.cpp,build/gfx/%.o,$(GFX_SRCS))
LIB_GFX  := build/lib/libgraphicx.a
HEADERS  := $(wildcard src/*.h) $(wildcard include/arduinoemu/*.h)
LIB_SRCS := $(wildcard src/lib/*.cpp)
LIB_OBJS := $(patsubst src/lib/%.cpp,build/lib/obj/%.o,$(LIB_SRCS))
LIB_NANO := build/lib/libarduinoemu.a

.PHONY: all lib test examples clean

all: arduinoemu

lib: $(LIB_NANO)

build/lib/obj/%.o: src/lib/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(LIB_FLAGS) $(CXXFLAGS) -c $< -o $@

$(LIB_NANO): $(LIB_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	ar rcs $@ $^

build/gfx/%.o: $(GRAPHICX)/src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -c $< -o $@

$(LIB_GFX): $(GFX_OBJS)
	@mkdir -p $(dir $@)
	rm -f $@
	ar rcs $@ $^

arduinoemu: arduinoemu.cpp $(HEADERS) $(LIB_NANO) $(LIB_GFX)
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -o $@ arduinoemu.cpp $(LIB_NANO) $(LIB_GFX) $(LIBS)

bin/test_arduinoemu: tests/test_arduinoemu.cpp $(HEADERS) $(LIB_NANO) $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -o $@ tests/test_arduinoemu.cpp $(LIB_NANO) $(LIB_GFX) $(LIBS)

bin/test_thumb: tests/test_thumb.cpp tests/thumb_cases.h $(HEADERS) $(LIB_NANO)
	@mkdir -p bin
	$(CXX) $(LIB_FLAGS) $(CXXFLAGS) -o $@ tests/test_thumb.cpp $(LIB_NANO)

# malformed .elf files and DWARF (tests/hostile/ from tools/gen_hostile.py): every load must end bounded
bin/test_hostile: tests/test_hostile.cpp $(HEADERS) $(LIB_NANO)
	@mkdir -p bin
	$(CXX) $(LIB_FLAGS) $(CXXFLAGS) -o $@ tests/test_hostile.cpp $(LIB_NANO)

# two machines in one process, through the library's API only
bin/api_example: examples/api/two_boards.cpp $(LIB_NANO)
	@mkdir -p bin
	$(CXX) $(LIB_FLAGS) $(CXXFLAGS) -o $@ examples/api/two_boards.cpp $(LIB_NANO)

test: bin/test_arduinoemu bin/test_thumb bin/test_hostile bin/api_example
	./bin/test_thumb
	./bin/test_hostile
	./bin/test_arduinoemu
	./bin/api_example examples/blink/blink.elf examples/zero/zero.elf examples/due/due.elf

# Rebuild the example firmware (needs arduino-cli with the arduino:avr core)
examples:
	./examples/build.sh

# Regenerate the logo set in logos/ (SVG + RGBA PNG + ASCII/ANSI) from tools/logo.cpp
.PHONY: logos
bin/logo: tools/logo.cpp $(LIB_GFX)
	@mkdir -p bin
	$(CXX) $(NANO_FLAGS) $(CXXFLAGS) -I$(GRAPHICX)/src -o $@ tools/logo.cpp $(LIB_GFX) $(LIBS)

logos: bin/logo
	@mkdir -p logos
	./bin/logo logos

clean:
	rm -rf arduinoemu bin build

-include $(GFX_OBJS:.o=.d) $(LIB_OBJS:.o=.d)
