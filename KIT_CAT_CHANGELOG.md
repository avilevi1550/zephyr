# kit_cat Zephyr changelog

Patches on the `kit_cat/v4.5.0` branch, on top of the Zephyr v4.5.0 release.
Each version is a tag, and `west.yml` in kit_cat names the tag it uses. A tag
includes everything from the tags below it. Newest first.

## kit_cat-v4.5.0-2 (2026-12-16)

- Added: optional wake-up mode for the ADXL367, the `wakeup-mode` devicetree
  property.
  - Source: https://github.com/zephyrproject-rtos/zephyr/pull/121800 by
    Ahmed Ashraf NourEldeen, at d094de94817.
  - Status: still open upstream, not yet tested on hardware. Replace it with
    the final version once merged.

## kit_cat-v4.5.0-1 (2026-12-16)

- Fixed: ADXL367 activity and inactivity thresholds used the wrong sensitivity
  for the configured range.
  - Source: https://github.com/zephyrproject-rtos/zephyr/pull/121594 by
    Avi Levi.
  - Status: merged upstream after v4.5.0. Drop it when moving to a release
    that includes it.
