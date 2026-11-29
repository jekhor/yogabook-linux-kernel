# Lenovo Yoga Book userspace fixes

This guide documents userspace fixes verified on a Lenovo Yoga Book YB1-X91F running Ubuntu GNOME on Wayland.

These changes do not require a new kernel build and do not modify suspend configuration.

## 1. Screen blanking and lock behaviour

Inspect the active settings as the logged-in user. Do not run `gsettings` with `sudo`.

    gsettings get org.gnome.desktop.session idle-delay
    gsettings get org.gnome.desktop.screensaver lock-enabled
    gsettings get org.gnome.desktop.screensaver lock-delay
    gsettings list-recursively org.gnome.settings-daemon.plugins.power
    systemd-inhibit --list

Reset only the display and lock settings:

    gsettings reset org.gnome.desktop.session idle-delay
    gsettings reset org.gnome.desktop.screensaver lock-enabled
    gsettings reset org.gnome.desktop.screensaver lock-delay
    gsettings reset org.gnome.settings-daemon.plugins.power idle-dim
    gsettings reset org.gnome.settings-daemon.plugins.power idle-brightness

Log out and back in after resetting these settings.

For a short 30-second blanking test:

    gsettings set org.gnome.desktop.session idle-delay 30

Restore the normal five-minute timeout afterward:

    gsettings set org.gnome.desktop.session idle-delay 300

### Verify GNOME idle detection

Run:

    for i in $(seq 1 12); do
        date '+%H:%M:%S'
        gdbus call --session \
          --dest org.gnome.Mutter.IdleMonitor \
          --object-path /org/gnome/Mutter/IdleMonitor/Core \
          --method org.gnome.Mutter.IdleMonitor.GetIdletime
        sleep 5
    done

The idle value should increase steadily while the device is untouched.

If the value continuously resets, check for unwanted input events or an application that is preventing idle behaviour.

## 2. Update Keyboard Informer

Check the installed extension:

    gnome-extensions info kbd-informer@digitalspace.name

If it reports `OUT OF DATE`, download the current installation ZIP from the Keyboard Informer project and install it over the existing copy:

    gnome-extensions install --force \
      ~/Downloads/kbd-informer@digitalspace.name.zip

On Wayland, log out completely and log back in.

Enable and verify the extension:

    gnome-extensions enable kbd-informer@digitalspace.name
    gnome-extensions info kbd-informer@digitalspace.name

Expected state:

    Enabled: Yes
    State: ACTIVE

Press Caps Lock to verify that the panel indicator or on-screen notification appears.

## 3. Enable Halo keyboard vibration

Older `touch-keyboard` packages do not provide tap vibration.

Version 1.4.5 introduced vibration feedback. Version 1.4.6 added configurable magnitude and duration. Version 1.4.8 was verified on the YB1-X91F.

### Back up the current configuration

    mkdir -p ~/touch-keyboard-backup

    sudo cp -a /etc/touch_keyboard \
      ~/touch-keyboard-backup/ 2>/dev/null || true

    sudo cp -a \
      /usr/lib/systemd/system/touch-keyboard-handler.service \
      ~/touch-keyboard-backup/ 2>/dev/null || true

    readlink -f /etc/touch_keyboard/layout.csv

The verified PC-105 layout is:

    /etc/touch_keyboard/layouts/YB1-X9x-pc105.csv

### Install touch-keyboard 1.4.8

Download `touch-keyboard_1.4.8_amd64.deb` from the upstream project and install it:

    sudo apt install \
      ~/Downloads/touch-keyboard_1.4.8_amd64.deb

A notice about `_apt` being unable to access a local file may appear. If package setup completes successfully, this notice does not mean the installation failed.

Reload the userspace configuration:

    sudo udevadm control --reload-rules
    sudo udevadm trigger --subsystem-match=input
    sudo systemctl daemon-reload
    sudo systemctl restart touch-keyboard-handler.service

### Verify the installation

    dpkg-query -W touch-keyboard

    sudo systemctl status \
      touch-keyboard-handler.service \
      --no-pager -l

    sudo systemctl cat touch-keyboard-handler.service

    ls -l \
      /dev/touch_keyboard \
      /dev/left_vibrator \
      /dev/right_vibrator

    readlink -f /etc/touch_keyboard/layout.csv

    grep -B5 -A8 -iE \
      'drv260|haptic' \
      /proc/bus/input/devices

The expected package version is:

    touch-keyboard    1.4.8

Both DRV260x haptic devices should be present. The updated udev rules should also create:

    /dev/left_vibrator
    /dev/right_vibrator

Do not install a second Halo keyboard handler alongside `touch-keyboard`.

The existing service is:

    touch-keyboard-handler.service

## 4. Fix rotation only working in pen mode

Check the Screen Rotate extension:

    gnome-extensions info screen-rotate@shyzus.github.io

If it reports `OUT OF DATE`, update Screen Rotate through GNOME Extension Manager.

Version 31 was verified. After updating, log out completely and log back in.

Enable and verify the extension:

    gnome-extensions enable screen-rotate@shyzus.github.io
    gnome-extensions info screen-rotate@shyzus.github.io

Expected state:

    Enabled: Yes
    State: ACTIVE

Ensure orientation is not locked:

    gsettings get \
      org.gnome.settings-daemon.peripherals.touchscreen \
      orientation-lock

If it returns `true`:

    gsettings set \
      org.gnome.settings-daemon.peripherals.touchscreen \
      orientation-lock false

The Screen Rotate extension allows rotation to work while the Halo surface is in keyboard mode, rather than only when the Pen key switches the surface into pen mode.

## 5. Diagnose incorrect orientation

Test the sensor before changing any HWDB rules:

    monitor-sensor --accel

Default landscape should report:

    orientation: normal

A complete physical rotation should pass through:

    normal
    left-up
    bottom-up
    right-up
    normal

The order of the two portrait values depends on the physical rotation direction.

### Inspect the Yoga Book accelerometers

    for d in /sys/bus/iio/devices/iio:device*; do
        echo
        echo "--- $d: $(cat "$d/name" 2>/dev/null) ---"

        udevadm info -q property -p "$d" 2>/dev/null \
          | grep -E \
          'DEVPATH=|ACCEL_LOCATION=|ACCEL_MOUNT_MATRIX=|IIO_SENSOR_PROXY_TYPE='
    done

On the tested YB1-X91F:

- `HID-SENSOR-200073.10.auto` is a display accelerometer.
- `HID-SENSOR-200073.19.auto` is a display accelerometer.
- `HID-SENSOR-200073.11.auto` is a base accelerometer.
- `HID-SENSOR-200073.20.auto` is a base accelerometer.
- The base accelerometers use:

      0, 1, 0; -1, 0, 0; 0, 0, 1

Do not apply a generic mount matrix to every accelerometer. The Yoga Book exposes multiple sensors, and the display and base sensors must remain classified separately.

### Roll back an unsuccessful local sensor override

A temporary display-sensor override made orientation worse. Removing it restored correct default-landscape detection:

    sudo rm -f \
      /etc/udev/hwdb.d/62-sensor-yogabook-x91f-local.hwdb

    sudo systemd-hwdb update

    sudo udevadm trigger \
      --action=change \
      /sys/bus/iio/devices/iio:device1

    sudo udevadm trigger \
      --action=change \
      /sys/bus/iio/devices/iio:device5

    sudo systemctl restart iio-sensor-proxy

    monitor-sensor --accel

After the rollback, normal landscape correctly reported:

    orientation: normal

Preserve the existing Yoga Book sensor classification unless `monitor-sensor` proves it incorrect.

## 6. Verified final state

The following combination was verified:

- Lenovo Yoga Book YB1-X91F
- Ubuntu GNOME on Wayland
- `touch-keyboard` 1.4.8
- Both DRV260x haptic devices available
- Halo keyboard vibration on tap
- Keyboard Informer active
- Screen Rotate v31 active
- Rotation works in keyboard and pen modes
- Default landscape reports `normal`
- Existing Yoga Book sensor classification retained
- Suspend configuration unchanged
- No additional kernel rebuild required

## 7. Upstream projects

- `jekhor/chromiumos_touch_keyboard`
- `shyzus/gnome-shell-extension-screen-autorotate`
- `tomasmark79/kbd-informer`
