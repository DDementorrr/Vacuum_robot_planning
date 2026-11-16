#!/usr/bin/env python3
"""将显式 ROI 的实测 PCD 交给已有离线拟合器与规划器，保留完整批次。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--crop", required=True, type=float, nargs=6)
    parser.add_argument("--rings", type=int, default=2)
    parser.add_argument("--spacing", type=float, default=0.3)
    parser.add_argument("--speed", type=float, default=0.08)
    parser.add_argument("--body-translation", required=True, type=float, nargs=3)
    parser.add_argument("--body-rpy", type=float, nargs=3, default=[0,0,0])
    parser.add_argument("--max-fit-rms", type=float, default=0.15)
    parser.add_argument("--max-seam-error", type=float, default=0.15)
    parser.add_argument("--axis-hint", type=float, nargs=3)
    parser.add_argument("--axis-origin", type=float, nargs=3)
    args = parser.parse_args()
    import math
    numeric = args.crop+args.body_translation+args.body_rpy+[args.spacing,args.speed,args.max_fit_rms,args.max_seam_error]
    if not all(map(math.isfinite,numeric)) or args.rings<1 or min(args.spacing,args.speed,args.max_fit_rms,args.max_seam_error)<=0:
        parser.error("参数必须有限，环数和步长、速度、误差阈值必须为正")
    if any(args.crop[i]>=args.crop[i+1] for i in (0,2,4)):
        parser.error("ROI 每个轴的下界必须小于上界")
    root = Path(__file__).resolve().parents[1]
    source = args.input.expanduser().resolve(strict=True)
    output = args.output.expanduser().resolve()
    fitter = root/"surface_fitting_adapter/build/blade_surface_fit"
    planner = root/"surface_trajectory_planner/build/surface_trajectory_generate"
    if not fitter.is_file() or not planner.is_file():
        parser.error("先运行 build_surface_fitting.bash 与 build_surface_trajectory_planner.bash")
    output.mkdir(parents=True,exist_ok=False)
    digest = hashlib.sha256()
    with source.open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            digest.update(block)
    manifest = dict(input=str(source),sha256=digest.hexdigest(),arguments={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},status="started")
    def save():
        (output/"pipeline_manifest.json").write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    save()
    env = os.environ.copy()
    env["LD_LIBRARY_PATH"] = str(Path.home()/".local/vacuum_robot/pcl-1.14/lib")+":"+env.get("LD_LIBRARY_PATH","")
    fit = output/"fit"
    command = [str(fitter),"--input",str(source),"--input-type","pcd","--output-dir",str(fit),"--crop",*map(str,args.crop),"--voxel","0.04","--closed-side","true","--patch-overlap-degrees","15","--uv-resolution","50","--mesh-resolution","80"]
    for option, values in (("--axis-hint",args.axis_hint),("--axis-origin",args.axis_origin)):
        if values is not None:
            command.extend([option,*map(str,values)])
    try:
        with (output/"fit.log").open("w") as log:
            subprocess.run(command,cwd=root,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
        metrics = yaml.safe_load((fit/"fit_metrics.yaml").read_text())
        errors = [float(p["rms_error_m"]) for p in metrics["closed_side"]["patches"]]
        seam = float(metrics["seam"]["approximate_max_error_m"])
        if not all(math.isfinite(v) and v<=args.max_fit_rms for v in errors) or not math.isfinite(seam) or seam>args.max_seam_error:
            raise ValueError("拟合/接缝残差超过阈值；保留拟合输出，拒绝自动生成跟踪轨迹")
        trajectory = output/"trajectory"
        configuration = dict(patch_0_csv=fit/"patch_0/uv_grid.csv",patch_1_csv=fit/"patch_1/uv_grid.csv",output_dir=trajectory,
                             axis=",".join(map(str,metrics.get("surface_axis",metrics["pca_axis"]))),origin=",".join(map(str,metrics["surface_origin"])) if "surface_origin" in metrics else "auto",radial_reference=",".join(map(str,metrics["patch_0_center_direction"])) if "patch_0_center_direction" in metrics else "auto",
                             ring_count=args.rings,axial_spacing=args.spacing,speed=args.speed,sample_period=0.1,
                             angular_samples=240,seam_blend_degrees=5,
                             body_translation=",".join(map(str,args.body_translation)),body_rpy=",".join(map(str,args.body_rpy)))
        cfg = output/"trajectory.cfg"
        cfg.write_text("\n".join("{}={}".format(k,v) for k,v in configuration.items())+"\n")
        with (output/"trajectory.log").open("w") as log:
            subprocess.run([str(planner),"--config",str(cfg)],cwd=root,stdout=log,stderr=subprocess.STDOUT,check=True)
            subprocess.run([sys.executable,str(root/"surface_trajectory_planner/tests/validate_trajectory.py"),str(trajectory),"--max-step",str(args.speed*0.1*1.5)],cwd=root,stdout=log,stderr=subprocess.STDOUT,check=True)
        manifest["status"] = "geometry_generated_requires_coverage_and_collision_review"
        print(trajectory/"trajectory_body.csv")
    except (subprocess.CalledProcessError,ValueError,KeyError,OSError) as error:
        manifest["status"] = "rejected"; manifest["reason"] = str(error)
        raise
    finally:
        save()


if __name__ == "__main__":
    main()
