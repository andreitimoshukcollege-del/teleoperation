# The second network: whole bodies from one picture

The scan's optional second pass (docs/adr/0042) lets a pretrained network build the things the scan itself doubts. This folder is
that network's side: a folder of inputs goes in, bodies come out. It is SAM 3D Objects
(github.com/facebookresearch/sam-3d-objects, commit `f91db41`), it runs in an environment of its own, and nothing here imports the
scan's code, so another network can take its place. **Neither its code nor its weights are in this repo.**
`python -m teleop_recon second --net <folder>` calls it (`../README.md`, "The second pass").

| File | What |
|---|---|
| `run_sam3d.py` | the runner |
| `install.sh`, `lock.txt`, `check.py` | makes the environment, what is in it, and whether it is in order |

## What it needs

- Linux x86_64 and an NVIDIA card with 22 GB free (the peak is 21 GB). Made and compared on an RTX 5090. spconv is built for that
  generation alone (`sm_120`): for another card change `CUMM_CUDA_ARCH_LIST` in `install.sh`.
- Disk: 10 GB for the environment (15 free while it is made) and 13.7 GB for the weights.
- `python3.12` with venv, `git`, `gcc` and `g++`. No root.
- A CUDA 12.8 toolkit with `nvcc`, to build spconv; not needed afterwards. It is the one `just recon-setup` builds nvdiffrast with:
  `$CUDA_HOME`, a folder with `bin/nvcc`, `include/`, `lib/` and `nvvm/`. NVIDIA's installer unpacks one without root
  (`--silent --toolkit --toolkitpath=<folder>`).

## Installing

```bash
CUDA_HOME=<toolkit> robot/recon/shape_net/install.sh <folder>      # packages and code; goes on where it stopped
# put the weights in their places (below), then
robot/recon/shape_net/install.sh <folder> --check                  # exit 0 only when all of it holds
<folder>/env/bin/python robot/recon/shape_net/run_sam3d.py <in> <out>
```

Every package is pinned in `lock.txt` with its hash, every source with its commit. `--check` compares versions, the network's code
and the weights with it, imports what the runner needs and compares one spconv convolution on the card with PyTorch's own.

**What was tried and what was not.** The environment this lock describes was made step by step by hand, and its bodies are 0.07 to
0.09 mm (median) from those of an older installation on another machine. Its downloads were
not kept, so `install.sh` was tried without fetching anything again: into an empty folder, with no way to the internet, 85 of the
179 packages by their real address and hash out of pip's cache, the others packed again from the first environment. That ended with
the same list of packages, `--check` passed, and one body lay 0.06 mm (median) from the older installation's.
It was killed half way and went on, and it refused a wheel with another hash or other files.
**Not tried with this script:** fetching from the real addresses, and building the six sources (spconv, pytorch3d, gsplat, MoGe,
utils3d, antlr4). They were built by hand with the same options; a small CUDA package stood in for them. The wheels of torch,
torchvision and setuptools are compared by a sum over their files, because their own hashes were not kept.
How long an installation takes was never measured.

**How firm a body is.** The same 46 pictures with both seeds on two machines: 92 bodies, 0.07 mm apart in the middle.
Three were further apart than 1 mm at 95 % of their surface, the worst 21.9 mm. An RTX 5090 took 6.3 s a body in the middle, and
13 s to load the network.

## The weights

They come from Meta's page on Hugging Face (`facebook/sam-3d-objects`), after agreeing to the licence there. DINOv2, which the
network looks at the picture with, is Meta's too: its code (github.com/facebookresearch/dinov2, branch `main`; we did not keep the
commit) belongs in `<folder>/torch/hub/facebookresearch_dinov2_main/`; `torch.hub.load("facebookresearch/dinov2",
"dinov2_vitl14_reg")` with `TORCH_HOME=<folder>/torch` fetches both. The network's own depth model (MoGe) is not loaded: our
depth takes its place, so its weights are not needed.

| File in `<folder>` | Bytes | sha256 |
|---|---|---|
| `torch/hub/checkpoints/dinov2_vitl14_reg4_pretrain.pth` | 1,217,607,321 | `36e4deffbaef061a2576705b0c36f93621e2ae20bf6274694821b0b492551b51` |
| `weights/checkpoints/pipeline.yaml` | 3,548 | `53c3d226b21df85c0bb3d16e6e4fa63abde0d6167525765eb929d02bfa9d358c` |
| `weights/checkpoints/slat_decoder_gs_4.ckpt` | 170,269,801 | `731a0eceaa47945b52aa27f650d695b2aea9cc70945751e5609e5cb5b49f0186` |
| `weights/checkpoints/slat_decoder_gs_4.yaml` | 575 | `3d1dfd4c56cdac56f30e0cf5eb310d4df973fe25c60ac0a462c86ca4e3bf8b48` |
| `weights/checkpoints/slat_decoder_gs.ckpt` | 171,476,155 | `f8077c36a06eaf890dd93cda1937411f793dea1eb80b3dd9329f2038ba84a111` |
| `weights/checkpoints/slat_decoder_gs.yaml` | 576 | `53f054e02a0c185f0a6885d30bb6ca0ec92efe0a98148688e7f05f7c26afe670` |
| `weights/checkpoints/slat_decoder_mesh.ckpt` | 363,726,862 | `85907b37b67d8ce5b099a96629bdcfbd873eb407dee6b3aa9a75deb15038db33` |
| `weights/checkpoints/slat_decoder_mesh.yaml` | 300 | `8f46952764aa985c50109a56f0b4f07625cdb06457aaded74957d26f3520c69e` |
| `weights/checkpoints/slat_generator.ckpt` | 4,906,537,684 | `91529bde8e7daa12d09618a66c319e3a5a6398db6b23b958cedcb1c3f28faabb` |
| `weights/checkpoints/slat_generator.yaml` | 1,986 | `53029fadff6fe34a0344381a16d64d65d0567d603484952712e8969319559c4e` |
| `weights/checkpoints/ss_decoder.ckpt` | 147,609,242 | `6dac1cd7b7fda5a38e0614fadae441f1794f80e39ea2981f1ac8aff0a7e99340` |
| `weights/checkpoints/ss_decoder.yaml` | 244 | `baacff269b664f84f7aa1896ebd66128065f6568cdb88d419d5c3d2ccb4193ae` |
| `weights/checkpoints/ss_generator.ckpt` | 6,690,136,964 | `225f40479e4cff4f39d6fa14c55be3abad1475bf55b61af3bec1e19ed2f6c146` |
| `weights/checkpoints/ss_generator.yaml` | 5,076 | `3c265448bca7c057f94e3ef56adea3a895a10bcd9f15f992a41dd03fa35412cd` |

## The licence

The SAM License comes with the code and the weights: free to use, change and pass on, with the licence attached; to be named in
publications; no military, weapons, nuclear or espionage use. Read it before you use the network for anything new.

## The contract: what another network has to do in its place

`<python> <runner> <in folder> <out folder> [--seeds 42,7] [--home DIR]`

**In:** one `<name>.npz` for each picture of a thing. Several pictures of one thing are several files, each its own question.

| Array | Shape, type | Meaning |
|---|---|---|
| `image` | (H, W, 3) uint8 | the picture, RGB |
| `mask` | (H, W) bool | the thing's outline in it |
| `pointmap` | (H, W, 3) float32 | where each pixel's surface is, in metres, in the camera's frame: **x left, y up, z forward**; NaN where unknown |
| `T_base_cam` | (4, 4) float | from the usual camera frame (**x right, y down, z forward**) into the robot's base frame (x forward, z up), metres |

**Out:** for each input and seed a mesh and a note.

- `<name>.ply` for seed 42, `<name>_s<seed>.ply` for any other: triangles in the robot's base frame, metres, at the place and in
  the size the network gives the thing. Not reduced (about a million triangles); that is the caller's work.
- the same name with `.json`: `name`, `network`, `seed`, `runtime_s`, `peak_gpu_gb`, `gpu`, `faces`, and the network's own pose
  (`scale`, `rotation` with w first, `translation`). **`network` is the network's name and commit, and the scan's manifest names it
  from there: another runner writes its own.** Bodies made before the field existed lack it and stay valid.

**Options:** `--seeds` numbers with commas between them (default 42), one body each. `--home` the folder with `sam-3d-objects/`,
`weights/` and `torch/` (default `$SHAPE_NET_HOME`, else the folder the environment is in).

**Going on:** the `.json` is written last. What has one is done and is not made again, so a run that was stopped is simply started
again; to make a body anew delete its `.json`.

**Exit codes:** 0 every body is there; 1 some input failed, the others are done; 75 no room on the card, try again later (what was
made until then stays). One bad input never costs the others. The runner never goes to the internet.

## Versions

Python 3.12.3, torch 2.8.0+cu128, torchvision 0.23.0, kaolin 0.18.0, cumm-cu128 0.8.2; from source: spconv 2.3.8 (for `sm_120`),
pytorch3d `75ebeea` and gsplat `2323de5` (both without CUDA: the runner needs only what works without), MoGe `a8c3734`, utils3d
`3913c65`, antlr4's runtime 4.9.3. pybind11 stays at 2.13.6, because spconv shares its types with cumm's wheel only then. Attention
is PyTorch's own `sdpa`. `pip check` complains about cumm's version, gradio and opencv-python: harmless.
