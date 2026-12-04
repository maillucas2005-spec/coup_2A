CXX = ~/.arduino15/packages/esp32/tools/esp-x32/2601/bin/xtensa-esp32s3-elf-g++
VARIANT_DIR ?= /home/wyrm/arduino15/packages/esp32/hardware/esp32/3.3.8/variants/espea32
INCLUDE = /usr/lib/arduino/hardware/arduino/avr/cores/arduino /usr/avr/include $(VARIANT_DIR)
CXXFLAGS += -Os -lm -Wall $(foreach inc,$(INCLUDE),-I$(inc))
BUILDDIR ?= build
srcfiles = $(wildcard *.ino)
objfiles = $(addprefix $(BUILDDIR)/, $(patsubst %.ino,%.o,$(srcfiles)))
targets = $(addprefix $(BUILDDIR)/, mvmt.elf)

all: $(targets)

$(BUILDDIR):
	mkdir $@

$(BUILDDIR)/%.elf: $(objfiles)
	$(CXX) $(CXXFLAGS) $^ -o $@

$(BUILDDIR)/%.o: %.cpp | $(BUILDDIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Because g++ is weird
%.cpp: %.ino
	cp $< $(patsubst %.ino,%.cpp,$<)

clean:
	-rm -rf $(BUILLDIR)

.PHONY: clean
