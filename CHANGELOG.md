# Changelog

**ATTENTION:** development has ceased since the original SDK was declared as legacy.
See the new [project](https://github.com/tq-systems/mcuxsdk-examples-tq) based on officially maintained [MCUXpresso SDK: mcuxsdk](https://github.com/nxp-mcuxpresso/mcuxsdk-manifests)

This repo will be archived!

All notable changes to this project will be documented in this file.
Releases are named with the following scheme:

`[MBa117xL.SW.MCU.BSP.<version number>] - <yyyy-mm-dd>`

[[_TOC_]]

## [MBa117xL.SW.MCU.BSP.0005] - 2025-22-10 (not released)

### Changed

* Enable Check Sums on Ethernet examples for the LWIP stack.
* Enable Drivers Quick Access for Ethernet examples for better performance.
* Disable Pool Size Sanity Checks for Ethernet examples to reduce memory usage.

### Fixed

* Enable Cache drivers for Ethernet examples. This fixes the issue where the Ethernet
  stack stopped working after a while.
* SE97BTP temperature sensor driver: fixed temperature calculation for negative values.

## [MBa117xL.SW.MCU.BSP.0004] - 2025-07-10

### Added

* FlexSPI example.
* XIP Quad SPI Support.
* Add non official iOS-Support.

### Fixed

* Warning "command-line option '-std=gnu99' is valid for C/ObjC but not for C++".

## [MBa117xL.SW.MCU.BSP.0003] - 2025-28-03

### Changed

* Route GPIO10 to GPIO4. Update .mex-file.
* M7 Frequency to 960 MHz.

### Added

* LVDS-display examples.
* OCRAM in Linker-script.

## [MBa117xL.SW.MCU.BSP.0002] - 2024-20-09

### Changed

* Improved documentation.
* PMIC Initialization.
* SDK update to 2.16.000.
* Beautified build environment.

### Added

* external RAM support.
* Ethernet 1G.
* Display DSI.

### Fixed

* Port Expander: had issues while setting the output.

## [MBa117xL.SW.MCU.BSP.0001] - 2024-01-04

First release.
