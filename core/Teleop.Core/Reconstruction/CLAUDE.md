# Reconstruction

The pure half of drawing a scene scan on the headset (docs/adr/0040 amendment 3, item 6): the decoder of the scan file
the PC pushes to the app (docs/recon-scan-format.md). The PC side builds the scan and writes the file
(`robot/recon/teleop_recon/scan_file.py`); the Bridge (`unity/Teleop.Bridge/Runtime/ReconSceneBridge.cs`) reads it from
the app's storage, converts coordinates, builds meshes and textures and draws them. Everything here is a function of
the bytes it is given.

## Contents

| File | What it is |
|---|---|
| `ReconScanDecoder.cs` | the file's bytes into a `ReconScan`, every rule of the format checked first; `ReconScanFormatException` |
| `ReconScan.cs` | the decoded scan: `ReconScan`, `ReconScanJoint`, `ReconScanPart`, `ReconScanTag` |
| `ReconScanJointCheck.cs` | the scan's joint calibration against the app's profile zeros: item 6's 0.5 degree warning |

## Why there is no `Contracts/` interface or registry entry

This is a file format and its reader, not an algorithm with rivals: nothing here predicts, and nothing reads the scan
to change what the operator commands or sees of the arm. The scan is drawn for the operator's eyes only. A predictor
that reasons about the scanned world would be the architecture change root `CLAUDE.md` describes, with its own ADR.

## Rules specific to this folder

- **Golden-pinned.** `robot/recon/golden/scan-v1.tscan` and `scan-v1.json` are written by the Python writer (`just
  gen-recon-scan-golden`); `core/Teleop.Core.Tests/Reconstruction/` decodes them. Change the writer, this decoder and
  the format document together, and raise the version for any change an older decoder would misread.
- **ROS frame only.** Positions stay in the scan's frame with ROS axes. Conversion to Unity, and the winding reversal it
  forces, happen in the Bridge through `CoordConversion` and nowhere here.
- **Decode once, at load.** The decoder allocates freely; it is not on the per-frame path. The Bridge calls it off the
  main thread.
