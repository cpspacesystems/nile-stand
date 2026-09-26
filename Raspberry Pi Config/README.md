The `spi0-16cs.dts` file can be compiled into a device tree overlay with `dtc -@ -I dts -O dtb -o spi0-16cs.dtbo spi0-16cs.dts` and the compiled file placed into `/boot/overlays`. After this the overlay can be used by adding `dtoverlay=spi0-16cs` to `/boot/config.txt`. This overlay enables 16 chip selects for SPI0.

The overlay is based on [this gist](https://gist.github.com/mcbridejc/d060602e892f6879e7bc8b93aa3f85be).
