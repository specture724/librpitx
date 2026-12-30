# librpitx for Raspberry Pi 5 and earlier boards

This fork provides the radio backends for [specture724/rpitx](https://github.com/specture724/rpitx).
For the command-line tools, clone that project with `--recurse-submodules`.
It records the library revision used to build the tools.

## Build the library

On a Pi 5, install headers matching the running kernel. The build looks for
`linux/pio_rp1.h` under the kernel source and build include directories.

```sh
git clone https://github.com/specture724/librpitx.git
cd librpitx
make -C src -j3
```

The build produces `src/librpitx.a` and `src/librpitx.so`. Rebuild clients
when updating sender interfaces. Building the library does not enable RF output.

## Pi 5 hardware

Use the factories in [rpitxbackend.h](src/rpitxbackend.h) to select the
board backend. RP1 uses PIO on GPIO4 and clock modulation on GPIO6.
The older BCM DMA path is guarded on Pi 5.

DVB uses the [TX0 kernel module](tx0/) with the matching userspace library.
`make -C tx0` builds the module. See the [application instructions](https://github.com/specture724/rpitx#raspberry-pi-5-rp1-support)
for permissions, loading and offline checks.

## License

Based on [F5OEO/librpitx](https://github.com/F5OEO/librpitx) by Evariste
Courjaud, F5OEO. See [GPL v3](LICENCE.txt) and individual source notices.
