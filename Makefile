# Open firmware for the Marvell 88W8964
#
#   make         build 88W8964.bin
#   make check   build it and compare it with release.md5
#   make clean   remove the image and what the build leaves
#
# STOCK is the firmware of the vendor (9.3.2.12): only the microcode of the radio is taken from it.  It is downloaded once when it is not there;
# STOCK=/lib/firmware/mwlwifi/88W8964.bin takes the one of a router.

PYTHON ?= python3
IMAGE  := 88W8964.bin
STOCK  ?= stock/88W8964.bin
VENDOR := https://raw.githubusercontent.com/kaloz/mwlwifi/50ffca0ea67be0b33055684ce0a1e15e99a3fcb5/bin/firmware/88W8964.bin
SHA256 := ca23f5bb730fde399359a716481651c120e09c299d4e6bbec6fe718c6e87e751
SRCS   := $(wildcard os/* named/* tools/*.py tools/*.tsv tools/*.json tools/*.ld)

all: $(IMAGE)

$(IMAGE): $(SRCS) $(STOCK)
	$(PYTHON) tools/compose.py release $@ --stock $(STOCK)

stock/88W8964.bin:
	mkdir -p stock
	curl -fsSL -o $@.part $(VENDOR)
	echo "$(SHA256)  $@.part" | sha256sum -c -
	mv $@.part $@

check: $(IMAGE)
	md5sum -c release.md5

clean:
	rm -rf $(IMAGE) $(IMAGE:.bin=.map) work tools/__pycache__

.PHONY: all check clean
.DELETE_ON_ERROR:
