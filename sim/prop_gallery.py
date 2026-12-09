"""에셋 후보를 한 줄로 세워 놓고 각각 사진 + 크기(바운딩박스)를 뽑는 도구.

    ~/miniconda3/envs/env_isaaclab/bin/python sim/prop_gallery.py --out <폴더> <에셋 상대경로> ...
에셋 경로는 Isaac 자산 루트 기준 (예: Isaac/Environments/Hospital/Props/SM_MedicalBag_01a.usd).
"""

import argparse
import os

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument("--out", required=True)
parser.add_argument("assets", nargs="+")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.headless, args.enable_cameras = True, True
app = AppLauncher(args).app

import imageio
import torch
from pxr import Usd, UsdGeom

import isaaclab.sim as sim_utils
from isaaclab.sensors import Camera, CameraCfg
from isaaclab.sim.utils.stage import get_current_stage
from isaaclab.utils.assets import NUCLEUS_ASSET_ROOT_DIR

sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=0.01))
sim_utils.GroundPlaneCfg().func("/World/ground", sim_utils.GroundPlaneCfg())
sim_utils.DomeLightCfg(intensity=1500.0).func("/World/light", sim_utils.DomeLightCfg(intensity=1500.0))
for i, a in enumerate(args.assets):
    cfg = sim_utils.UsdFileCfg(usd_path=f"{NUCLEUS_ASSET_ROOT_DIR}/{a}")
    cfg.func(f"/World/p{i}", cfg, translation=(4.0 * i, 0.0, 0.0))
cam = Camera(CameraCfg(prim_path="/World/cam", width=640, height=480, data_types=["rgb"],
                       spawn=sim_utils.PinholeCameraCfg(focal_length=24.0)))
sim.reset()
os.makedirs(args.out, exist_ok=True)
bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
try:
    for i, a in enumerate(args.assets):
        r = bbox.ComputeWorldBound(get_current_stage().GetPrimAtPath(f"/World/p{i}")).ComputeAlignedRange()
        lo, hi = r.GetMin(), r.GetMax()
        size = [hi[k] - lo[k] for k in range(3)]
        c = [(hi[k] + lo[k]) / 2 for k in range(3)]
        d = max(size) * 2.0 + 0.3
        cam.set_world_poses_from_view(torch.tensor([[c[0] + d, c[1] - d, c[2] + d * 0.7]], device=sim.device),
                                      torch.tensor([c], device=sim.device, dtype=torch.float))
        for _ in range(12):
            sim.step()
            cam.update(0.01)
        name = os.path.basename(a).replace(".usd", "")
        imageio.imwrite(os.path.join(args.out, f"{name}.png"), cam.data.output["rgb"][0, ..., :3].cpu().numpy())
        print(f"[gallery] {name}: size=({size[0]:.2f}, {size[1]:.2f}, {size[2]:.2f}) m  "
              f"min=({lo[0] - 4.0 * i:.2f}, {lo[1]:.2f}, {lo[2]:.2f})", flush=True)
except Exception:
    import traceback

    traceback.print_exc()
os._exit(0)  # app.close()가 멈추는 경우가 있어 바로 종료
