"""Simulated recordings of the table scan's three cameras, with the exact truth beside them.

A scene description becomes a folder that looks to the scan (``robot/recon``) like a recording from the robot: the two
fixed depth cameras, the arm's camera, the arm's joints and a calibration file with realistic errors. Works offline: no
live twin, no RobotHost, no bridge, and nothing here changes the live twin.

    rig        the cameras: sizes, lenses, places
    timeline   when each picture is taken, and where the arm is then
    errors     what the scan is told wrongly: camera poses, joint readings, clocks
    writer     the recording's files
    shapes     objects made by recipe, and scanned ones, as plain meshes
    scene      a scene description to bodies at their places
    rays       what each pixel sees exactly
    sensors    from the exact picture to what the sensor gives
    truth      the truth beside the recording, and its checks

``rig``, ``timeline``, ``errors``, ``writer``, ``shapes`` and ``scene`` need numpy and Pillow only, so Isaac's Python can
import them too.
"""
