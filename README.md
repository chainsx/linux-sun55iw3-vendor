# Allwinner Linux 6.6 for Radxa Cubie A7Z

This A733 vendor kernel boots on the A7Z with [BSP U-Boot](https://github.com/chainsx/u-boot-sun60i/tree/main).
The [board device tree](arch/arm64/boot/dts/allwinner/sun60i-a733-cubie-a7z.dts) enables four-bit SDR104 at up to 200 MHz.

```sh
export ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-
make sun60i-a733_defconfig
make -j"$(nproc)" Image modules allwinner/sun60i-a733-cubie-a7z.dtb
```

For a complete image, select `BRANCH=vendor` in the [Armbian build](https://github.com/chainsx/build/tree/a733).
Armbian uses its own [kernel configuration](https://github.com/chainsx/build/blob/a733/config/kernel/linux-sun60iw2-vendor.config).
Use `ttyAS0` at 115200 8N1 for the serial console.

[GPU and NPU packages](https://github.com/chainsx/a733-userspace/tree/main) · [Linux documentation](README)
