"""What install.sh asks about an environment. Needs Python alone, except for `works`, which runs in the environment itself.

    check.py todo <folder>             the lines of lock.txt whose package is not installed yet
    check.py wheel <file> <name>       whether a fetched wheel nobody wrote the hash of down holds the known files
    check.py files <folder>            versions, contents, the network's own code, the weights
    check.py works                     imports what the runner needs and tries spconv on this card"""
import base64
import csv
import hashlib
import subprocess
import sys
import zipfile
from importlib.metadata import distributions
from pathlib import Path

LOCK = Path(__file__).with_name("lock.txt")
BY_THE_INSTALLER = {"INSTALLER", "REQUESTED", "RECORD", "direct_url.json"}


def lines(*kinds):
    """The lines of lock.txt of these kinds, split; what the columns are stands in its head."""
    rows = [line.split() for line in LOCK.read_text().splitlines() if line.strip() and not line.startswith("#")]
    return [r for r in rows if r[0] in kinds]


def plain(name):
    return name.lower().replace("_", "-").replace(".", "-")


def packages(folder):
    """{name: distribution} of what is completely installed: pip writes INSTALLER after a package's files."""
    site = Path(folder) / "env/lib/python3.12/site-packages"
    return {plain(d.metadata["Name"]): d for d in distributions(path=[str(site)]) if d.read_text("INSTALLER")}


def digest(f):
    h = hashlib.sha256()
    while block := f.read(1 << 24):
        h.update(block)
    return h


def content(record, opened):
    """One sum over the names and sums of a package's files, the same for its wheel and in every folder it is installed in.
    record: the text of its RECORD; opened(path): that file. pip does not compare the files with their sums, so it is done here."""
    rows = []
    for path, want, _ in csv.reader(record.splitlines()):
        if path.startswith("../") or "__pycache__" in path or Path(path).name in BY_THE_INSTALLER:
            continue
        with opened(path) as f:
            got = "sha256=" + base64.urlsafe_b64encode(digest(f).digest()).rstrip(b"=").decode()
        if got != want:
            raise ValueError(f"{path} is not the file the package came with")
        rows.append(f"{path},{got}")
    return "content:" + hashlib.sha256("\n".join(sorted(rows)).encode()).hexdigest()


def wrong_content(want, record, opened):
    """What is wrong with a package's files, or None."""
    try:
        got = content(record, opened)
    except (OSError, KeyError, ValueError) as e:
        return str(e)
    return None if got == want else f"its files are others: {got}"


def wheel(path, name):
    pin = next(r[3] for r in lines("index") if r[1] == name)
    with zipfile.ZipFile(path) as z:
        record = next(n for n in z.namelist() if n.endswith(".dist-info/RECORD") and n.count("/") == 1)      # not a package's inside it
        if w := wrong_content(pin, z.read(record).decode(), z.open):
            print(f"{name}: {w}")
    return int(bool(w))


def todo(folder):
    there = packages(folder)
    for r in lines("wheel", "index", "build"):
        if plain(r[1]) not in there or there[plain(r[1])].version != r[2]:
            print(*r)
    return 0


def files(folder):
    folder, there, bad = Path(folder), packages(folder), []
    locked = lines("wheel", "index", "build")
    for kind, name, version, pin, *_ in locked:
        d = there.pop(plain(name), None)
        if d is None or d.version != version:
            bad.append(f"{name} {version}: {'missing' if d is None else 'here is ' + d.version}")
        elif kind == "index" and (w := wrong_content(pin, d.read_text("RECORD"), lambda p: open(d.locate_file(p), "rb"))):
            bad.append(f"{name} {version}: {w}")
    print(f"packages: {len(locked)} in the lock, {len(bad)} wrong; besides them: {', '.join(sorted(there)) or 'none'}")
    for _, name, commit, _ in lines("code"):
        git = ["git", "-C", str(folder / name)]
        at = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
        changed = subprocess.run([*git, "status", "--porcelain", "--untracked-files=no"], capture_output=True, text=True).stdout.strip()
        if at != commit or changed:
            bad.append(f"{name}: at {at or 'no commit'}, not {commit}" if at != commit else f"{name}: changed files")
    weights = lines("weights")
    for _, name, size, pin in weights:
        p = folder / name
        if not p.is_file():
            bad.append(f"{name}: missing")
            continue
        with open(p, "rb") as f:
            if p.stat().st_size != int(size) or f"sha256:{digest(f).hexdigest()}" != pin:
                bad.append(f"{name}: another file")
    if not (folder / "torch/hub/facebookresearch_dinov2_main/hubconf.py").is_file():
        bad.append("torch/hub/facebookresearch_dinov2_main: missing (DINOv2's code)")
    print(f"weights: {len(weights)} files looked at")
    for b in bad:
        print("WRONG", b)
    return int(bool(bad))


def works():
    import torch
    print(f"torch {torch.__version__}, CUDA {torch.version.cuda}, {torch.cuda.get_device_name(0)}")
    import cumm, gsplat, kaolin, moge, pytorch3d.renderer, utils3d  # noqa: E401, F401
    import spconv.pytorch as sp
    from sam3d_objects.pipeline import inference_pipeline_pointmap  # noqa: F401
    print("every import the runner needs works")
    # a sparse convolution beside torch's dense one: a build for another card fails here or gives other numbers
    torch.manual_seed(0)
    torch.backends.cudnn.allow_tf32 = False         # the dense side would round to 10 bits
    at = torch.unique(torch.randint(0, 64, (20000, 3)), dim=0).int().cuda()
    x = sp.SparseConvTensor(torch.randn(len(at), 32, device="cuda"), torch.cat([torch.zeros_like(at[:, :1]), at], 1), [64] * 3, 1)
    net = sp.SubMConv3d(32, 16, 3, padding=1, bias=False).cuda()
    dense = torch.zeros(1, 32, 64, 64, 64, device="cuda")
    i, j, k = at.long().T
    dense[0, :, i, j, k] = x.features.T
    want = torch.nn.functional.conv3d(dense, net.weight.permute(0, 4, 1, 2, 3), padding=1)[0][:, i, j, k].T
    off = ((net(x).features - want).abs().max() / want.abs().max()).item()
    half = net.half()(x.replace_feature(x.features.half())).features
    print(f"spconv on this card: {off:.1e} from the dense convolution, half precision {'finite' if half.isfinite().all() else 'NOT FINITE'}")
    return int(not (off < 1e-4 and half.isfinite().all()))


def main(argv):
    return {"todo": todo, "wheel": wheel, "files": files, "works": works}[argv[0]](*argv[1:])


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
