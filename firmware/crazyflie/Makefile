# Murmur on the Crazyflie 2.1 (+ Loco deck): out-of-tree app build.
#   make                 # double estimator, N = 6
#   make MURMUR_FLOAT=1  # single precision (ms_real = float)
#   make N=4 SPACING=1.0 Z=0.6
#   make DIM=3           # 3-D formations (more RAM)
#   make cload           # flash over Crazyradio (cfloader)
M := $(abspath $(CURDIR)/../..)
CRAZYFLIE_BASE ?= $(abspath $(M)/../CrazySim/crazyflie-firmware)
N ?= 6
DIM ?= 2
SPACING ?= 1.2
Z ?= 0.6

# Buffers: R2 needs ~3N samples and two cycles of the network's ranges,
# N (N - 1); both with a margin (N = 6: 32 and 48, as before).
SAMPLE_CAP ?= $(shell n=$(N); c=$$((3*n+2)); [ $$c -lt 32 ] && c=32; echo $$c)
RANGE_CAP ?= $(shell n=$(N); echo $$((n*(n-1)+18)))

# RAM (STM32F405, ~37 kB free with the stock firmware): 2-D state by default,
# R2 needs ~3N buffered samples and two cycles of ranges.
EXTRA_CFLAGS += -DKALMAN_USE_BARO_UPDATE -DMS_MAX_DRONES=$(N) -DMS_MAX_DIM=$(DIM) -DMURMUR_N=$(N) \
                -DMURMUR_SPACING_M=$(SPACING) -DMURMUR_Z_M=$(Z) \
                -DMS_SAMPLE_CAP=$(SAMPLE_CAP) -DMS_CYCLE_RANGE_CAP=$(RANGE_CAP) \
                -DMU_SNPRINTF=mu_snprintf -DMS_SCRATCH_CCM=1
# Packed symmetric covariance (halves the three N^2 matrices; needed for
# N >= 9, golden/closed-loop replays to 1e-12/1e-10): PACKED_COV=0 for the
# full layout that the CrazySim campaigns up to PD5 used.
PACKED_COV ?= 1
ifeq ($(PACKED_COV),1)
EXTRA_CFLAGS += -DMS_PACKED_COV
endif
# Extra compiler flags without overriding the above, e.g.
#   make MURMUR_EXTRA="-fstack-usage -fcallgraph-info=su"
EXTRA_CFLAGS += $(MURMUR_EXTRA)
ifeq ($(MURMUR_FLOAT),1)
EXTRA_CFLAGS += -DMS_REAL_FLOAT
endif
OOT_CONFIG := $(CURDIR)/app-config

# Ground truth for flight experiments: make LIGHTHOUSE_GT=1
#  - Lighthouse deck in ground-truth mode: position logged as lighthouse.x/y/z,
#    never fed to an estimator (flight stays UWB/IMU/baro only);
#  - Loco deck IRQ/RESET moved to IO2/IO3 (solder bridges on the Loco deck), as
#    the Lighthouse deck uses UART1. Bitcraze's Kconfig symbol for the alternate
#    pins depends on its own locodeck driver, which this app disables, so the
#    define is passed directly.
ifeq ($(LIGHTHOUSE_GT),1)
EXTRA_CFLAGS += -DCONFIG_DECK_LOCODECK_USE_ALT_PINS
OOT_CONFIG := $(CURDIR)/app-config-lighthouse-gt
endif

EXT := $(CURDIR)/src/ext
DECA := $(M)/BPHero_UWB_BP400_Location/BP-UWB_LIB/decadriver
SHARED := \
  $(M)/firmware/murmur_uwb/mu_protocol.c $(M)/firmware/murmur_uwb/mu_ilv_schedule.c \
  $(M)/firmware/murmur_uwb/mu_protocol.h $(M)/firmware/murmur_uwb/mu_config.h \
  $(M)/firmware/murmur_uwb/mu_platform.h $(M)/firmware/murmur_uwb/mu_app.h \
  $(M)/BPHero_UWB_BP400_Location/BP-UWB_LIB/Src/ilv_schedule.c \
  $(M)/BPHero_UWB_BP400_Location/BP-UWB_LIB/Src/ilv_schedule.h \
  $(DECA)/deca_device.c $(DECA)/deca_params_init.c $(DECA)/deca_device_api.h \
  $(DECA)/deca_param_types.h $(DECA)/deca_regs.h $(DECA)/deca_types.h $(DECA)/deca_version.h \
  $(wildcard $(M)/firmware/murmur_swarm/ms_*.c $(M)/firmware/murmur_swarm/ms_*.h) \
  $(M)/firmware/murmur_app/murmur_app.c $(M)/firmware/murmur_app/murmur_app.h

.PHONY: sync
all: sync

sync:
	@mkdir -p $(EXT)
	@cp -p $(SHARED) $(EXT)/

include $(CRAZYFLIE_BASE)/tools/make/oot.mk
