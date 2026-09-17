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
# same source code with alternate modes enabled in separate output folders.
.PHONY: calibration deploy-calibration clean-calibration skills deploy-skills clean-skills \
	skills-v deploy-skills-v clean-skills-v aligner deploy-aligner clean-aligner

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

skills:
	$(MAKE) USE_PACKAGE=1 BINDIR=$(ROOT)/bin/skills DEPDIR=$(ROOT)/.d/skills \
		EXTRA_CXXFLAGS="$(EXTRA_CXXFLAGS) -DSKILLS_BUILD=1" quick
	sed \
		-e 's|"project_name": "Speedway"|"project_name": "Skills"|' \
		-e 's|"cold_output": "bin/cold.package.bin"|"cold_output": "$(abspath bin/skills/cold.package.bin)"|' \
		-e 's|"hot_output": "bin/hot.package.bin"|"hot_output": "$(abspath bin/skills/hot.package.bin)"|' \
		-e 's|"output": "bin/monolith.bin"|"output": "$(abspath bin/skills/monolith.bin)"|' \
		project.pros > bin/skills/project.pros

deploy-skills: skills
	pros upload --project bin/skills/project.pros \
		--slot 2 --name "Skills"

clean-skills:
	rm -rf bin/skills

skills-v:
	$(MAKE) USE_PACKAGE=1 BINDIR=$(ROOT)/bin/skills-v DEPDIR=$(ROOT)/.d/skills-v \
		EXTRA_CXXFLAGS="$(EXTRA_CXXFLAGS) -DSKILLS_V_BUILD=1" quick
	sed \
		-e 's|"project_name": "Speedway"|"project_name": "Skills-V"|' \
		-e 's|"cold_output": "bin/cold.package.bin"|"cold_output": "$(abspath bin/skills-v/cold.package.bin)"|' \
		-e 's|"hot_output": "bin/hot.package.bin"|"hot_output": "$(abspath bin/skills-v/hot.package.bin)"|' \
		-e 's|"output": "bin/monolith.bin"|"output": "$(abspath bin/skills-v/monolith.bin)"|' \
		project.pros > bin/skills-v/project.pros

deploy-skills-v: skills-v
	pros upload --project bin/skills-v/project.pros \
		--slot 3 --name "Skills-V"

clean-skills-v:
	rm -rf bin/skills-v

aligner:
	$(MAKE) USE_PACKAGE=1 BINDIR=$(ROOT)/bin/aligner DEPDIR=$(ROOT)/.d/aligner \
		EXTRA_CXXFLAGS="$(EXTRA_CXXFLAGS) -DALIGNER_BUILD=1" quick
	sed \
		-e 's|"project_name": "Speedway"|"project_name": "Aligner"|' \
		-e 's|"cold_output": "bin/cold.package.bin"|"cold_output": "$(abspath bin/aligner/cold.package.bin)"|' \
		-e 's|"hot_output": "bin/hot.package.bin"|"hot_output": "$(abspath bin/aligner/hot.package.bin)"|' \
		-e 's|"output": "bin/monolith.bin"|"output": "$(abspath bin/aligner/monolith.bin)"|' \
		project.pros > bin/aligner/project.pros

deploy-aligner: aligner
	pros upload --project bin/aligner/project.pros \
		--slot 5 --name "Aligner"

clean-aligner:
	rm -rf bin/aligner

################################################################################
################################################################################
########## Nothing below this line should be edited by typical users ###########
-include ./common.mk
