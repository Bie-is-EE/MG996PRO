# Third-Party Notices

This repository is licensed under the MIT License (see [LICENSE](LICENSE)),
except for the third-party materials listed below. Those materials retain
their original copyright and license terms.

## WCH CH32V20x SDK files

The following firmware files originate from the WCH CH32V20x SDK and retain
the WCH copyright notice in their file headers. Some of them have been modified
for this project.

- `firmware/ch32v20x_it.c`
- `firmware/ch32v20x_it.h`
- `firmware/ch32v20x_conf.h`
- `firmware/system_ch32v20x.c`
- `firmware/system_ch32v20x.h`
- `firmware/startup_ch32v20x_D6.S`
- `firmware/debug.c`
- `firmware/debug.h`

Source: <https://github.com/openwch/ch32v20x>

These files are not covered by this project's MIT License; see each file
header for the original WCH notice.

The WCH SDK itself, the xPack GCC toolchain and OpenOCD are not distributed in
this repository. The setup scripts download them separately under their own
terms.

## ROBOTIS XL330-M288 reference material

`docs/MG996Pro_control_table.md` references the public ROBOTIS XL330-M288
e-Manual for register names, addresses and reference values:

<https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/>

ROBOTIS documentation remains subject to its own terms. DYNAMIXEL and XL330 are
trademarks of ROBOTIS Co., Ltd. This project is an independent implementation
and is not affiliated with or endorsed by ROBOTIS.

## Runtime and build dependencies

The host UI uses `pyserial`; Windows packaging uses `PyInstaller`. These
dependencies are not distributed in this repository and remain subject to their
own licenses.
