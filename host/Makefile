# Build the PTP slave host program on hft05:  cd host && make
# Needs XRT (/opt/xilinx/xrt). The firmware is plain C, compiled as C.
XRT ?= /opt/xilinx/xrt
FW  := ../firmware
FW_SRC := ptp_client.c ptp_mac_drv.c ptp_servo_drv.c ptp_exchange.c ptp_wire.c sync_probe.c
FW_OBJ := $(FW_SRC:%.c=build/%.o)

ptp_host: ptp_host.cpp $(FW_OBJ)
	g++ -std=c++17 -O2 -Wall -Wextra -I$(FW) -I$(XRT)/include -I$(XRT)/include/xrt \
	    ptp_host.cpp $(FW_OBJ) -o $@ -L$(XRT)/lib -lxrt_coreutil -pthread -Wl,-rpath,$(XRT)/lib

build/%.o: $(FW)/%.c | build
	gcc -std=c11 -O2 -Wall -Wextra -c $< -o $@

build:
	mkdir -p build

clean:
	rm -rf build ptp_host

.PHONY: clean
