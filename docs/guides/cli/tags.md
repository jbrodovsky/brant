# Estimate camera poses from AprilTags

Compute where pictures were taken from the AprilTags visible in them, so you can verify camera calibration and tag
positions against a tape measure before a vehicle [flies by them](../../extending/tags.md).

## Before you start

Install `brant` by following [Getting started](../../getting-started.md#install). Prepare:

- A camera calibration file (`camera.yaml`).
- Full-resolution PNG or JPEG pictures as captured by the camera (not cropped, resized or undistorted).

## Steps

1. Generate a starter tags config and fill in the calibration path, camera mounting and each tag's size and position:

   ```bash
   brant setup tags -o tags.toml
   ```

   ```toml
   calibration = "camera.yaml"

   [mounting]
   forward_m = 0.1

   [[tags]]
   number = 3
   size_m = 0.2
   north_m = 5.0
   east_m = 1.0
   height_m = 1.5
   on = "wall"
   direction_deg = 180.0
   ```

   ??? note "Every option"

       ```toml
       --8<-- "crates/brant-cli/templates/tags.toml"
       ```

2. Run `brant tags` on one or more pictures:

   ```bash
   brant tags tags.toml pictures/*.png
   ```

See the [command-line reference](../../reference/cli.md#brant-tags) for all options.

## Check the result

`brant tags` prints one row per picture with position, heading, uncertainty and tag count:

```text
 north (m)   east (m)     up (m)  heading (°)  +- (m)  tags  picture
      2.80       0.40       1.30           25    0.03     2  seen.png
away.png: no tag of the map is seen
```

When a picture cannot produce a unique pose, it prints the reason and still exits `0`:

- **No tag of the map is seen:** tag is too small, wrong family, clipped, missing from `tags.toml` or appears twice in the
  same image.
- **Two poses fit equally well:** both poses are printed; add [a second tag](../../extending/tags.md#when-one-tag-looks-the-same-from-two-places)
  to disambiguate.
- **The corners are some pixels off:** a tag's measured position does not match `tags.toml`, or the calibration belongs to
  a different camera.

Exit code `1` means a file could not be read or an image's resolution does not match the calibration.

## Limits

- **Images must match the calibration resolution** and retain original lens distortion (no cropping or scaling).
- **Duplicate tag IDs in one picture are ignored.**

## Next

- Connect AprilTag poses to a vehicle in [A camera and AprilTags](../../extending/tags.md).
- Look up all `brant tags` options in the [command-line reference](../../reference/cli.md#brant-tags).
