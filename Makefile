################################################################################
######################### User configurable parameters #########################
# filename extensions
CEXTS:=c
ASMEXTS:=s S
CXXEXTS:=cpp c++ cc

# probably shouldn't modify these, but you may need them below
ROOT=.
FWDIR:=$(ROOT)/firmware
BINDIR=$(ROOT)/bin
SRCDIR=$(ROOT)/src
INCDIR=$(ROOT)/include

WARNFLAGS+=
EXTRA_CFLAGS=
EXTRA_CXXFLAGS=

# Set to 1 to enable hot/cold linking
USE_PACKAGE:=1

# Add libraries you do not wish to include in the cold image here
# EXCLUDE_COLD_LIBRARIES:= $(FWDIR)/your_library.a
EXCLUDE_COLD_LIBRARIES:= 

# Set this to 1 to add additional rules to compile your project as a PROS library template
IS_LIBRARY:=0
# TODO: CHANGE THIS! 
# Be sure that your header files are in the include directory inside of a folder with the
# same name as what you set LIBNAME to below.
LIBNAME:=libbest
VERSION:=1.0.0
# EXCLUDE_SRC_FROM_LIB= $(SRCDIR)/unpublishedfile.c
# this line excludes opcontrol.c and similar files
EXCLUDE_SRC_FROM_LIB+=$(foreach file, $(SRCDIR)/main,$(foreach cext,$(CEXTS),$(file).$(cext)) $(foreach cxxext,$(CXXEXTS),$(file).$(cxxext)))

# files that get distributed to every user (beyond your source archive) - add
# whatever files you want here. This line is configured to add all header files
# that are in the directory include/LIBNAME
TEMPLATE_FILES=$(INCDIR)/$(LIBNAME)/*.h $(INCDIR)/$(LIBNAME)/*.hpp

.DEFAULT_GOAL=quick

# Normal PROS commands build the competition program. These targets build the
# same source code with the calibration controls enabled in a separate output
# folder, then upload its hot package to slot 8.
.PHONY: calibration deploy-calibration clean-calibration

calibration:
	$(MAKE) USE_PACKAGE=1 BINDIR=$(ROOT)/bin/calibration DEPDIR=$(ROOT)/.d/calibration \
		EXTRA_CXXFLAGS="$(EXTRA_CXXFLAGS) -DCALIBRATION_BUILD=1" quick
	sed \
		-e 's|"project_name": "Speedway"|"project_name": "Calibration"|' \
		-e 's|"cold_output": "bin/cold.package.bin"|"cold_output": "$(abspath bin/calibration/cold.package.bin)"|' \
		-e 's|"hot_output": "bin/hot.package.bin"|"hot_output": "$(abspath bin/calibration/hot.package.bin)"|' \
		-e 's|"output": "bin/monolith.bin"|"output": "$(abspath bin/calibration/monolith.bin)"|' \
		project.pros > bin/calibration/project.pros

deploy-calibration: calibration
	pros upload --project bin/calibration/project.pros \
		--slot 8 --name "Calibration"

clean-calibration:
	rm -rf bin/calibration

################################################################################
################################################################################
########## Nothing below this line should be edited by typical users ###########
-include ./common.mk
