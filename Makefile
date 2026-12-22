# ReQDriver: Re-Q's audio driver (an AudioServerPlugIn).
#
#   make            build build/ReQ.driver (universal, release)
#   make debug      the same with DEBUG logging to syslog
#   make sign       sign it with your Developer ID Application identity
#   make notarize   sign, notarize and staple the bundle itself, so Gatekeeper
#                   lets CoreAudio load it (needs NOTARY_KEYCHAIN_PROFILE)
#   make pkg        a signed installer at build/ReQDriver.pkg, notarized when
#                   NOTARY_KEYCHAIN_PROFILE is set (see `xcrun notarytool
#                   store-credentials`)
#   make test       build and run the tests on this Mac, without installing
#   make clean
#
# Installing needs admin rights: see install.sh.

VERSION   := $(shell cat VERSION)
BUILD     := build
BUNDLE    := $(BUILD)/ReQ.driver
BINARY    := $(BUNDLE)/Contents/MacOS/ReQ
SOURCES   := src/ReQDriver.c
IDENTITY  ?= $(shell security find-identity -v -p codesigning | sed -n 's/.*"\(Developer ID Application[^"]*\)".*/\1/p' | head -1)
INSTALLER ?= $(shell security find-identity -v | sed -n 's/.*"\(Developer ID Installer[^"]*\)".*/\1/p' | head -1)

CFLAGS    := -arch arm64 -arch x86_64 -mmacosx-version-min=12.0 -std=c11 -O2 \
             -Wall -Wextra -Wno-unused-parameter -fvisibility=hidden \
             -DREQ_VERSION=\"$(VERSION)\"
LDFLAGS   := -bundle -framework CoreAudio -framework CoreFoundation -framework Accelerate \
             -exported_symbols_list src/exports.txt
TESTFLAGS := -std=c11 -O1 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
             -DREQ_VERSION=\"$(VERSION)\" \
             -framework CoreAudio -framework CoreFoundation -framework Accelerate

.PHONY: all debug test sign notarize pkg clean

all: $(BINARY) $(BUNDLE)/Contents/Info.plist $(BUNDLE)/Contents/Resources/ReQ.icns

debug: CFLAGS += -DDEBUG=1 -g
debug: clean all

$(BINARY): $(SOURCES) src/exports.txt VERSION
	@mkdir -p $(dir $@)
	clang $(CFLAGS) $(LDFLAGS) -o $@ $(SOURCES)

$(BUNDLE)/Contents/Resources/ReQ.icns: resources/ReQ.icns
	@mkdir -p $(dir $@)
	cp $< $@

$(BUNDLE)/Contents/Info.plist: Info.plist.in VERSION
	@mkdir -p $(dir $@)
	sed 's/@VERSION@/$(VERSION)/g' Info.plist.in > $@

$(BUILD)/ReQDriverTests: tests/ReQDriverTests.c $(SOURCES) VERSION
	@mkdir -p $(dir $@)
	clang $(TESTFLAGS) -o $@ tests/ReQDriverTests.c

test: $(BUILD)/ReQDriverTests
	$(BUILD)/ReQDriverTests

sign: all
	@test -n "$(IDENTITY)" || (echo "No Developer ID Application identity found" && exit 1)
	codesign --force --options runtime --timestamp --sign "$(IDENTITY)" $(BUNDLE)

notarize: sign
	@test -n "$(NOTARY_KEYCHAIN_PROFILE)" || (echo "Set NOTARY_KEYCHAIN_PROFILE (see xcrun notarytool store-credentials)" && exit 1)
	@rm -f $(BUILD)/ReQ.driver.zip
	ditto -c -k --keepParent $(BUNDLE) $(BUILD)/ReQ.driver.zip
	xcrun notarytool submit $(BUILD)/ReQ.driver.zip --keychain-profile "$(NOTARY_KEYCHAIN_PROFILE)" --wait
	xcrun stapler staple $(BUNDLE)
	@rm -f $(BUILD)/ReQ.driver.zip
	spctl --assess --type install -vv $(BUNDLE) || true

pkg: sign
	@rm -rf $(BUILD)/root && mkdir -p $(BUILD)/root
	cp -R $(BUNDLE) $(BUILD)/root/
	pkgbuild --root $(BUILD)/root --install-location /Library/Audio/Plug-Ins/HAL \
		--identifier com.keegan.req.driver.pkg --version $(VERSION) \
		--scripts scripts $(BUILD)/ReQDriver-unsigned.pkg
	@if [ -n "$(INSTALLER)" ]; then \
		productsign --sign "$(INSTALLER)" $(BUILD)/ReQDriver-unsigned.pkg $(BUILD)/ReQDriver.pkg; \
	else \
		echo "No Developer ID Installer identity: the pkg is unsigned"; \
		cp $(BUILD)/ReQDriver-unsigned.pkg $(BUILD)/ReQDriver.pkg; \
	fi
	@rm -f $(BUILD)/ReQDriver-unsigned.pkg
	@if [ -n "$(NOTARY_KEYCHAIN_PROFILE)" ]; then \
		xcrun notarytool submit $(BUILD)/ReQDriver.pkg --keychain-profile "$(NOTARY_KEYCHAIN_PROFILE)" --wait && \
		xcrun stapler staple $(BUILD)/ReQDriver.pkg; \
	else \
		echo "NOTARY_KEYCHAIN_PROFILE isn't set: not notarized"; \
	fi

clean:
	rm -rf $(BUILD)
