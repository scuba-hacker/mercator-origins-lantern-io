# Library version pins

**Status:** proposed. `platformio.ini` does not pin any versions yet.
**Checked:** 13 December 2026, at commit `1d6e219`.

## Why pin

`platformio.ini` names a platform and two Git dependencies with no versions. The other libraries come in as dependencies of those two, also unpinned. A new machine therefore installs whatever is current.

A fresh clone already resolved newer versions than the existing working copy:

| Library | Existing copy | Fresh clone |
|---|---|---|
| Adafruit GFX Library | 1.12.3 | 2.0.1 |
| Adafruit Unified Sensor | 1.1.15 | 1.2.0 |
| Adafruit NeoPixel | 1.15.2 | 1.16.0 |
| Adafruit SSD1306 | 2.5.15 | 2.5.18 |
| Adafruit SH110X | 2.1.14 | 2.1.15 |

The fresh clone still built. The risk is that a later release breaks the build or changes behaviour.

## Pinned configuration

This reproduces the existing copy's versions:

```ini
[env:nano_every]
platform = atmelmegaavr@1.10.0
board = nano_every
framework = arduino
monitor_speed = 115200
lib_deps =
	; Registry libraries must stay above the Git ones (see below)
	adafruit/Adafruit BusIO@1.17.4
	adafruit/Adafruit GFX Library@1.12.3
	adafruit/Adafruit NeoPixel@1.15.2
	adafruit/Adafruit SH110X@2.1.14
	adafruit/Adafruit SSD1306@2.5.15
	adafruit/Adafruit Unified Sensor@1.1.15
	https://github.com/adafruit/Adafruit_INA219#ce59837b4a8feccd767c67d26806a0bd89d1d8eb
	https://github.com/scuba-hacker/Adafruit_AHTX0.git#34f34e86b4d1d4b722a2e6ad32b51e6456636d30

; force inclusion of floating support in printf, sprintf, snprintf, etc
build_flags = -Wl,-u,vfprintf -lprintf_flt -lm
```

INA219 is version 1.2.3 and AHTX0 is version 2.0.5 at those commits.

### Order matters

The pinned registry libraries must be listed **before** the Git dependencies. With the Git ones first, PlatformIO installs the newest sub-dependencies for them and then adds the pinned versions as well, leaving two copies of some libraries.

## Test result

A clean build of a fresh clone with the configuration above succeeded and resolved the versions in the "Existing copy" column:

- Flash: 24330 of 48640 bytes (50.0%)
- RAM: 1323 of 6144 bytes (21.5%)

The test ran on macOS with the PlatformIO toolchain already installed. The firmware was not uploaded or run on hardware.

## Checking and updating

Show what is actually installed:

```sh
pio pkg list
```

After changing the pins, delete `.pio` and rebuild, so that old copies don't hide a problem.

## Open issue: two copies of NeoPixel

The project has its own copy in `lib/Adafruit_NeoPixel/`, and INA219 also pulls in the registry version. Both are compiled, and the linker warns about a One Definition Rule violation on `begin` (`void` in the local copy, `bool` in the registry one).

Pinning does not fix this. Which copy ends up in the firmware has not been checked.
