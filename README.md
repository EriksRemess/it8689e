# it8689e DKMS hwmon driver

IT8689E-only DKMS driver based on Linux `drivers/hwmon/it87.c`, including
the applicable fixes through Linux 7.4. Super I/O probing accepts only
device ID `0x8689`. The module is named `it8689e` and reports `it8689` to hwmon.

Linux 7.4 also supports the IT8689E through `CONFIG_SENSORS_IT87`. Use this
module when the in-tree driver is disabled. Do not run both on the same chip.

## Build locally

```sh
make
```

## Install with DKMS

```sh
sudo dkms add .
sudo dkms build it8689e/0.1.3
sudo dkms install it8689e/0.1.3
sudo modprobe it8689e
```

When upgrading, installing a new module does not replace the copy already
running. Reboot with autoload configured, then check the running version
with `cat /sys/module/it8689e/version` (available since 0.1.3).

## Autoload on boot

After installing with DKMS:

```sh
echo it8689e | sudo tee /etc/modules-load.d/it8689e.conf
```

The module probes the Super I/O chip when it is loaded, so listing the module
there is enough for systemd to load it on boot.

## ACPI resource conflicts

Unlike the in-tree driver, this module defaults to `ignore_resource_conflict=1`.
The kernel can still warn about overlapping ACPI I/O regions. The driver
cannot coordinate its register accesses with firmware, so concurrent access
can cause incorrect reads or writes. To enforce strict conflict checks,
use this option when loading the module:

```sh
sudo modprobe it8689e ignore_resource_conflict=0
```
