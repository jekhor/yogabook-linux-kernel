# Lenovo Yoga Book YB1-X91F Linux Configuration

## Validated configuration

This document records the final working Linux configuration for the Lenovo Yoga Book YB1-X91F.

### Production kernel

- Kernel: `7.3.4-yogabook7`
- Architecture: x86_64
- Device: Lenovo Yoga Book YB1-X91F
- Build configuration: `arch/x86/configs/yogabook_defconfig`

### Fallback kernel

- `7.0.10-yogabook7-chargingtest1`

The fallback kernel is intentionally retained as a recovery option.

## Working hardware

The following hardware has been validated with the 7.3.4 Yoga Book kernel:

- OV2740 front camera
- OV8858 rear camera
- WV517S autofocus actuator
- Intel AtomISP camera pipeline
- RT5677 audio
- Internal stereo speakers
- Internal DMIC microphone
- TS3A227E headset detection
- DRV2604 keyboard haptics
- HiDeep touchscreen
- BQ25890 charging

## Important kernel configuration

### Audio

    CONFIG_SND_SOC=m
    CONFIG_SND_SOC_INTEL_USER_FRIENDLY_LONG_NAMES=y
    CONFIG_SND_SOC_INTEL_CHT_RT5677_MACH=m

The updated Cherry Trail RT5677 machine driver is used for Yoga Book audio.

### Camera

    CONFIG_STAGING=y
    CONFIG_STAGING_MEDIA=y
    CONFIG_INTEL_ATOMISP=y
    CONFIG_VIDEO_ATOMISP=m
    CONFIG_IPU_BRIDGE=m
    CONFIG_VIDEO_OV2740=m
    CONFIG_VIDEO_OV8858=m
    CONFIG_VIDEO_WV517S=m
    CONFIG_INTEL_SKL_INT3472=m

The YB1-X91F camera implementation includes:

- OV2740 front sensor
- OV8858 rear sensor
- WV517S rear-camera autofocus actuator
- Intel AtomISP
- IPU bridge sensor matching
- 288 MHz OV2740 link frequency for Cherry Trail
- YB1-X91F AtomISP configuration
- Raw Bayer capture support

### Touchscreen and haptics

    CONFIG_TOUCHSCREEN_HIDEEP=m
    CONFIG_INPUT_DRV260X_HAPTICS=m

### Charging

    CONFIG_CHARGER_BQ25890=m

The Yoga Book kernel includes BQ25890 handling for unstable-input and
Pump Express retry conditions.

## Audio userspace configuration

Install:

    alsa-ucm-conf-yogabook_1.5_all.deb

Version 1.5 provides the `cht-rt5677` UCM mapping required by this kernel.

Validated through PipeWire/WirePlumber:

- Stereo speakers
- Internal DMIC
- Headset detection

No manual UCM symlink is required with version 1.5.

## Companion packages

The complete tested installation consists of:

    linux-image-7.3.4-yogabook7
    linux-headers-7.3.4-yogabook7
    alsa-ucm-conf-yogabook 1.5
    touch-keyboard 1.4.3
    yogabook-support 1.6.1

SHA-256 checksums are distributed with the release.

## Boot configuration

The final system retains two Yoga Book kernels.

### Default

    7.3.4-yogabook7

### Recovery fallback

    7.0.10-yogabook7-chargingtest1

Relevant `/etc/default/grub` settings:

    GRUB_DEFAULT="0"
    GRUB_TIMEOUT_STYLE="menu"
    GRUB_TIMEOUT="10"
    GRUB_CMDLINE_LINUX_DEFAULT="quiet splash snd_sof.model=byt-rt5677"
    GRUB_DISABLE_OS_PROBER="false"
    GRUB_SAVEDEFAULT="false"

The standard `/etc/grub.d/10_linux` kernel discovery script is used.

The previous Grub Customizer proxy configuration was disabled during
final system cleanup.

## Building

Generate the Yoga Book configuration with:

    make yogabook_defconfig
    make olddefconfig

Build on the Yoga Book with:

    make -j2

A successful build produces:

    arch/x86/boot/bzImage

## Building Debian packages

Binary Debian packages can be built with:

    make -j2 LOCALVERSION= bindeb-pkg

The production kernel release name is:

    7.3.4-yogabook7

## Validation

The final kernel has been validated on physical Lenovo Yoga Book
YB1-X91F hardware.

Validation included:

- Successful full kernel build
- Successful boot
- OV2740 front camera
- OV8858 rear camera
- WV517S autofocus
- Internal stereo speakers
- Internal DMIC microphone
- TS3A227E headset detection
- DRV2604 keyboard haptics
- HiDeep touchscreen
- BQ25890 charging
- PipeWire/WirePlumber audio discovery

## Community contribution

The work is maintained as source changes rather than binary-only artifacts.

The Linux 7.3.4 tree is the hardware-tested reference implementation.

Relevant source changes have also been adapted onto the existing
Yoga Book community kernel tree for upstream/community review.

The ALSA UCM `cht-rt5677` mapping is maintained separately in the
`alsa-ucm-conf-yogabook` source repository.

## Release maintenance

Keep:

1. The current validated Yoga Book kernel.
2. One known-good fallback kernel.
3. Matching headers for both kernels.
4. Published source code.
5. The `yogabook_defconfig` used to reproduce the build.
6. SHA-256 checksums for published binary packages.

Published DEB packages should always correspond to published source and
a reproducible kernel configuration.
