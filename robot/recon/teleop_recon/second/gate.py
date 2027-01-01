"""Whether a scan may have a second pass at all: only where the arm camera's own pictures say where the arm stood."""


def declined(manifest):
    """Why the scan gets no second pass, in plain words; None where it may have one. At least one fixed camera must share points with
    armplace.LEAST of the arm camera's pictures: an arm placed by surfaces alone may stand wrong, and the pass then builds things wrong."""
    from ..armplace import LEAST
    scores = (manifest or {}).get("scores") or {}
    depth, camera = scores.get("arm_depth") or {}, scores.get("arm_camera") or {}
    tied = depth.get("tied_to") or (camera.get("by_pictures") or {}).get("tied_to")     # {fixed camera: how many of the arm's pictures}
    if not tied:
        return "the scan was made without a sweep of the arm camera" if not (depth or camera) else \
            "nothing shows that the arm camera's pictures share points with a fixed camera's, so nothing says for sure where the arm stood"
    if max(tied.values()) >= LEAST:
        return None
    return (f"too few of the arm camera's pictures share points with a fixed camera's ({', '.join(f'{k} {n}' for k, n in tied.items())}), "
            "so nothing says for sure where the arm stood")
