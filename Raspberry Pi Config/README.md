The `spi0-16cs.dts` file can be compiled into a device tree overlay with `dtc -@ -I dts -O dtb -o spi0-16cs.dtbo spi0-16cs.dts` and the compiled file placed into `/boot/firmware/overlays`. After this the overlay can be used by adding `dtoverlay=spi0-16cs` to `/boot/firmware/config.txt`. This overlay enables 16 chip selects for SPI0.

The `spi0-8cs.dts` and `spi1-8cs.dts` overlays are meant to be used together, and split the 16 chip select pins from the above overlay into two ranges for SPI 0 and SPI 1. They can be compiled and used in a similar fashion.

Changing these options on the Pi will require a restart.

Overlays here based on [Raspberry Pi's overlays](https://github.com/raspberrypi/linux/tree/rpi-5.10.y/arch/arm/boot/dts/overlays), specifically `spi0-0cs.dts`, `spi0-2cs.dts`, and `spi1-3cs.dts`.
