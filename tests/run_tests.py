#!/usr/bin/env python3
"""COLMAP-SLAM tests: run the Python, C++ and ROS versions on EuRoC sequences,
compute the ATE against the ground truth and write a LaTeX report.

    python3 tests/run_tests.py                  # uses tests/test_config.yaml
    python3 tests/run_tests.py -c my_config.yaml
    python3 tests/run_tests.py --force          # run again what already has a result
    python3 tests/run_tests.py --report-only    # only redo ATE + report from the last run

Results of each dataset + local features in <output_dir>/<dataset>_<features>/.
Runs (version + mode) that already have a result there are skipped, unless --force.

Needs: python3 with PyYAML (host), python/.venv (Python version), the Docker
images colmap-slam-cpp (c++/), colmap-slam-ros (ros/) and colmap-slam-eval
(c++/test/Dockerfile.eval, built here if missing). See tests/README.md.
"""
import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import yaml

TESTS = Path(__file__).resolve().parent
REPO = TESTS.parent
CPP_IMAGE, ROS_IMAGE, EVAL_IMAGE = "colmap-slam-cpp", "colmap-slam-ros", "colmap-slam-eval"
PYTHON = REPO / "python" / ".venv" / "bin" / "python"
IMPLEMENTATIONS = ("python", "cpp", "ros")
MODES = ("odometry", "slam")
# Test feature name -> Python colmap-odometry features_name (None: not available)
PYTHON_FEATURES = {"orb": "orb", "superpoint": "superpoint", "aliked": "aliked"}
CPP_FEATURES = ("orb", "sift", "aliked", "xfeat", "superpoint")
ROS_DOMAIN_ID = "77"  # tests do not see (or disturb) other ROS nodes


# ------------------------------------------------------------------ helpers --
def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def run(cmd, log_file, cwd=None, timeout=None):
    """Runs cmd, output to log_file. Returns True on success."""
    log_file.parent.mkdir(parents=True, exist_ok=True)
    with open(log_file, "w") as f:
        f.write("$ " + " ".join(map(str, cmd)) + "\n\n")
        f.flush()
        try:
            return subprocess.run(list(map(str, cmd)), stdout=f, stderr=subprocess.STDOUT,
                                  cwd=cwd, timeout=timeout).returncode == 0
        except subprocess.TimeoutExpired:
            f.write(f"\nTIMEOUT after {timeout} s\n")
            return False


def docker_cmd(image, command, mounts, workdir, ros=False):
    """docker run as the host user with the repository at /workspace."""
    cmd = ["docker", "run", "--rm", "--user", f"{os.getuid()}:{os.getgid()}", "-e", "HOME=/tmp",
           "-v", f"{REPO}:/workspace", "-w", workdir]
    if image != EVAL_IMAGE and shutil.which("nvidia-smi"):
        cmd += ["--device", "nvidia.com/gpu=all"]
    if ros:
        cmd += ["--net=host", "--ipc=host", "-e", f"ROS_DOMAIN_ID={ROS_DOMAIN_ID}"]
    for host, container in mounts:
        cmd += ["-v", f"{host}:{container}"]
    return cmd + [image, "bash", "-c", command]


# ------------------------------------------------ calibration from EuRoC --
def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rigid_inverse(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]  # transpose
    t = [-sum(R[i][k] * T[k][3] for k in range(3)) for i in range(3)]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def quaternion_xyzw(T):
    """Rotation part of T as a unit quaternion [x, y, z, w]."""
    m = T
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = 2.0 * math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2])
        w, x, y, z = (m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = 2.0 * math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2])
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1])
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s
    if w < 0:
        x, y, z, w = -x, -y, -z, -w
    return [x, y, z, w]


def write_calibration(mav0, out_dir):
    """calibration.yaml and camera_rig.yaml (format of calibration/*.yaml, read
    by all versions) from mav0/cam*/sensor.yaml."""
    sensors = {}
    for cam in ("cam0", "cam1"):
        with open(mav0 / cam / "sensor.yaml") as f:
            sensors[cam] = yaml.safe_load(f)
    calibration = {}
    for cam, s in sensors.items():
        if s["distortion_model"] != "radial-tangential":
            raise RuntimeError(f"{cam}: distortion model {s['distortion_model']} not supported")
        calibration[cam] = {"model": "OPENCV", "width": s["resolution"][0], "height": s["resolution"][1],
                            "params": [float(v) for v in s["intrinsics"] + s["distortion_coefficients"]]}
    T_B = {cam: [s["T_BS"]["data"][4 * r:4 * r + 4] for r in range(4)] for cam, s in sensors.items()}
    T_cam0_cam1 = matmul(rigid_inverse(T_B["cam0"]), T_B["cam1"])  # p_cam0 = T * p_cam1
    rig = {"cam0": {"rotation": [0.0, 0.0, 0.0, 1.0], "translation": [0.0, 0.0, 0.0]},
           "cam1": {"rotation": quaternion_xyzw(T_cam0_cam1),
                    "translation": [T_cam0_cam1[i][3] for i in range(3)]}}
    files = {}
    for name, data, comment in (
            ("calibration.yaml", calibration, "COLMAP OPENCV model: params = [fx, fy, cx, cy, k1, k2, p1, p2]"),
            ("camera_rig.yaml", rig, "pose of each camera in the cam0 frame (p_cam0 = R * p_cam1 + t), "
                                     "quaternion [x, y, z, w]")):
        path = out_dir / name
        with open(path, "w") as f:
            f.write(f"# Generated by tests/run_tests.py from {mav0}/cam*/sensor.yaml\n# {comment}\n")
            yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False)
        files[name] = path
    return files["calibration.yaml"], files["camera_rig.yaml"], calibration["cam0"]


# --------------------------------------------------------- config files --
def write_python_config(cfg, size, path):
    """config/config_euroc.yaml with the test settings (the original is not modified)."""
    with open(REPO / "config" / "config_euroc.yaml") as f:
        c = yaml.safe_load(f)
    name = PYTHON_FEATURES[cfg["features"]]
    c["general"]["frames_range"] = [0, -1]  # all frames, as C++ and ROS
    c["general"]["min_solver"] = bool(cfg["python"]["min_solver"])
    lf = c["local_features"]
    lf["features_name"] = name
    lf["resize_width"], lf["resize_height"] = size["width"], size["height"]
    lf.setdefault(name, {})["top_k"] = int(cfg["num_features"])
    if name == "aliked":
        lf[name]["n_limit"] = int(cfg["num_features"])
    lf["matcher"] = "smnn" if name == "orb" else "lightglue"  # LightGlue has no ORB model
    with open(path, "w") as f:
        f.write("# Generated by tests/run_tests.py from config/config_euroc.yaml\n")
        yaml.safe_dump(c, f, sort_keys=False)


def write_ros_params(cfg, path):
    """ros/cslam_ros/config/slam.yaml with the test settings."""
    with open(REPO / "ros" / "cslam_ros" / "config" / "slam.yaml") as f:
        c = yaml.safe_load(f)
    p = c["/**"]["ros__parameters"]
    p["detector"] = cfg["features"]
    p["num_features"] = int(cfg["num_features"])
    p["pnp"] = cfg["cpp_ros"]["pnp"]
    with open(path, "w") as f:
        f.write("# Generated by tests/run_tests.py from ros/cslam_ros/config/slam.yaml\n")
        yaml.safe_dump(c, f, sort_keys=False)


# ------------------------------------------------------------- datasets --
def find_mav0(folder):
    if (folder / "mav0").is_dir():
        return folder / "mav0"
    found = sorted(folder.glob("*/mav0"))
    if not found:
        raise RuntimeError(f"No mav0/ in {folder} or its subfolders")
    return found[0]


def find_bag(folder):
    """ROS 2 bag folder (with metadata.yaml) or ROS 1 .bag in the dataset folder."""
    for d in sorted(folder.glob("*_ros2")):
        if (d / "metadata.yaml").is_file():
            return d
    bags = sorted(folder.glob("*.bag"))
    return bags[0] if bags else None


# ------------------------------------------------------------------ runs --
def run_python(ds, mode, cfg, run_dir):
    if mode == "slam":
        return {"status": "n/a", "note": "no loop closure in the Python version"}
    if cfg["features"] not in PYTHON_FEATURES:
        return {"status": "n/a", "note": f"{cfg['features']} not in the Python version"}
    if not PYTHON.is_file():
        return {"status": "fail", "note": f"{PYTHON} not found (see python/README.md)"}
    images = ds["out"] / "python_images"  # camX/ -> mav0/camX/data/ (layout expected by colmap-odometry)
    images.mkdir(parents=True, exist_ok=True)
    for cam in ("cam0", "cam1"):
        link = images / cam
        if link.is_symlink() or link.exists():
            link.unlink()
        link.symlink_to(ds["mav0"] / cam / "data")
    ok = run([PYTHON, REPO / "python" / "cslam.py", "-i", images, "-c", ds["python_config"],
              "-a", ds["calibration"], "-r", ds["rig"], "-w", run_dir],
             run_dir / "log.txt", cwd=REPO / "python")
    return {"status": "ok" if ok else "fail", "trajectory": run_dir / "trajectory.txt"}


def run_cpp(ds, mode, cfg, run_dir):
    if cfg["features"] not in CPP_FEATURES:
        return {"status": "n/a", "note": f"{cfg['features']} not in the C++ version"}
    exe = "colmap_slam" if mode == "slam" else "cslam_odometry"
    c = lambda p: container_path(ds, p)
    command = (f"./build/{exe} {ds['mav0_c']} {c(ds['calibration'])} {c(ds['rig'])} "
               f"--detector {cfg['features']} --features {cfg['num_features']} "
               f"--pnp {cfg['cpp_ros']['pnp']} --report -o {c(run_dir)}")
    run_dir.mkdir(parents=True, exist_ok=True)
    ok = run(docker_cmd(CPP_IMAGE, command, ds["mounts"], "/workspace/c++"), run_dir / "log.txt")
    name = "trajectory_optimized.txt" if mode == "slam" else "trajectory.txt"
    return {"status": "ok" if ok else "fail", "trajectory": run_dir / name}


def run_ros(ds, mode, cfg, run_dir):
    if cfg["features"] not in CPP_FEATURES:
        return {"status": "n/a", "note": f"{cfg['features']} not in the ROS version"}
    c = lambda p: container_path(ds, p)
    run_dir.mkdir(parents=True, exist_ok=True)
    bag = find_bag(ds["folder"])
    if bag is None:  # no bag: one from the images, once
        bag = ds["bag_dir"]
        if not (bag / "metadata.yaml").is_file():
            log(f"  {ds['name']}: no bag, writing one from the images")
            shutil.rmtree(bag, ignore_errors=True)
            command = (f"source install/setup.bash && ros2 run cslam_ros images_to_bag.py "
                       f"{ds['mav0_c']}/cam0/data --right {ds['mav0_c']}/cam1/data -o {c(bag)}")
            if not run(docker_cmd(ROS_IMAGE, command, ds["mounts"], "/workspace/ros", ros=True),
                       bag.parent / f"{bag.name}_log.txt"):
                return {"status": "fail", "note": "bag not written (bag_log.txt)"}
    rate = ros_rate(ds, cfg)
    duration = len(list((ds["mav0"] / "cam0" / "data").iterdir())) / 20.0 / rate  # EuRoC: 20 Hz
    command = (f"source install/setup.bash && ros2 launch cslam_ros slam.launch.py "
               f"loop_closure:={'true' if mode == 'slam' else 'false'} mode:=stereo "
               f"calibration_file:={c(ds['calibration'])} rig_file:={c(ds['rig'])} "
               f"params_file:={c(ds['ros_params'])} bag:={c(bag)} rate:={rate} "
               f"rviz:=false shutdown_at_end:=true output_dir:={c(run_dir)}")
    # Generous timeout: a ROS 1 bag is converted first (minutes).
    ok = run(docker_cmd(ROS_IMAGE, command, ds["mounts"], "/workspace/ros", ros=True),
             run_dir / "log.txt", timeout=int(2 * duration + 1200))
    name = "trajectory_optimized.txt" if mode == "slam" else "trajectory.txt"
    result = {"status": "ok" if ok and (run_dir / name).is_file() else "fail",
              "trajectory": run_dir / name, "note": f"bag rate {rate}"}
    # Frames dropped (odometry slower than the bag): not comparable with C++
    dropped = re.findall(r"frames processed, (\d+) dropped", (run_dir / "log.txt").read_text(errors="ignore"))
    if dropped and int(dropped[-1]) > 0:
        result.update(status="fail", note=f"bag rate {rate}: {dropped[-1]} frames dropped, lower ros_rate")
    return result


def ros_rate(ds, cfg):
    """Bag playback rate. auto: from the speed of the C++ odometry on the same
    dataset + features (0.7 x its frame rate / 20 Hz, at most 1), so the ROS
    odometry keeps up with the bag (with SLAM, NetVLAD shares the GPU); 0.5
    if there is no C++ result yet."""
    rate = cfg["cpp_ros"].get("ros_rate", "auto")
    if rate != "auto":
        return float(rate)
    status = ds["out"] / "cpp_odometry" / "status.json"
    if not status.is_file():
        return 0.5
    r = json.loads(status.read_text())
    if r["status"] != "ok" or not r.get("seconds"):
        return 0.5
    frames = len(list((ds["mav0"] / "cam0" / "data").iterdir()))
    return min(1.0, round(0.7 * frames / r["seconds"] / 20.0, 2))  # EuRoC: 20 Hz


RUNNERS = {"python": run_python, "cpp": run_cpp, "ros": run_ros}


def container_path(ds, path):
    """Path in the containers: dataset folder at /data, output folder at /out."""
    path = Path(path)
    for host, container in ds["mounts"]:
        try:
            return f"{container}/{path.relative_to(host)}"
        except ValueError:
            pass
    raise RuntimeError(f"{path} is not in a mounted folder")


# ------------------------------------------------------------------ main --
def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-c", "--config", type=Path, default=TESTS / "test_config.yaml")
    parser.add_argument("--force", action="store_true",
                        help="run everything again, also the runs that already have a result")
    parser.add_argument("--report-only", action="store_true",
                        help="do not run the code: ATE and report from the last run")
    args = parser.parse_args()
    with open(args.config) as f:
        cfg = yaml.safe_load(f)
    out = (args.config.resolve().parent / cfg.get("output_dir", "results")).resolve()
    out.mkdir(parents=True, exist_ok=True)
    manifest_path = out / "manifest.json"

    if not args.report_only:
        impls = [i for i in IMPLEMENTATIONS if i in cfg["implementations"]]
        modes = [m for m in MODES if m in cfg["modes"]]
        features = cfg["features"] if isinstance(cfg["features"], list) else [cfg["features"]]
        unknown = (set(cfg["implementations"]) - set(IMPLEMENTATIONS) | set(cfg["modes"]) - set(MODES)
                   | set(features) - set(CPP_FEATURES))
        if unknown:
            sys.exit(f"Unknown implementations / modes / features in the config: {sorted(unknown)}")

        # Builds (incremental), only before the first run that needs them:
        # C++ executables, ROS package (it builds the C++ modules too)
        builds = {"cpp": ("C++ version (c++/build)", CPP_IMAGE, "/workspace/c++",
                          "cmake -S . -B build > /dev/null && cmake --build build -j$(nproc)"),
                  "ros": ("ROS version (ros/)", ROS_IMAGE, "/workspace/ros", "colcon build")}
        built = set()

        def build(impl):
            if impl not in builds or impl in built:
                return
            what, image, workdir, command = builds[impl]
            log(f"Building the {what}")
            if not run(docker_cmd(image, command, [], workdir), out / f"build_{impl}.log"):
                sys.exit(f"Build failed, see {out / f'build_{impl}.log'}")
            built.add(impl)

        results = []
        for folder in cfg["datasets"]:
            folder = Path(folder).resolve()
            mav0 = find_mav0(folder)
            for feature in features:
                fcfg = dict(cfg, features=feature)  # settings of this combination
                name = f"{folder.name}_{feature}"
                ds = {"folder": folder, "dataset": folder.name, "name": name, "mav0": mav0,
                      "out": out / name, "bag_dir": out / "bags" / folder.name,
                      "mounts": [(folder, "/data"), (out, "/out")]}
                ds["out"].mkdir(parents=True, exist_ok=True)
                ds["mav0_c"] = container_path(ds, mav0)
                ds["calibration"], ds["rig"], size = write_calibration(mav0, ds["out"])
                ds["python_config"] = ds["out"] / "python_config.yaml"
                if feature in PYTHON_FEATURES:
                    write_python_config(fcfg, size, ds["python_config"])
                ds["ros_params"] = ds["out"] / "ros_params.yaml"
                write_ros_params(fcfg, ds["ros_params"])

                runs = {}
                for impl in IMPLEMENTATIONS:
                    for mode in MODES:
                        key = f"{impl}_{mode}"
                        if impl not in impls or mode not in modes:
                            runs[key] = {"status": "n/a", "note": "not selected"}
                            continue
                        run_dir = ds["out"] / key
                        status_file = run_dir / "status.json"
                        previous = json.loads(status_file.read_text()) if status_file.is_file() else None
                        if (not args.force and previous and previous["status"] in ("ok", "n/a")
                                and (previous["status"] == "n/a" or (run_dir / previous["trajectory"]).is_file())):
                            log(f"{name}: {impl} {mode}: result found, skipped (--force to run it again)")
                            r = previous
                        else:
                            log(f"{name}: {impl} {mode}")
                            build(impl)
                            t0 = time.time()
                            r = RUNNERS[impl](ds, mode, fcfg, run_dir)
                            r["seconds"] = round(time.time() - t0, 1)
                            log(f"  -> {r['status']} ({r['seconds']} s)"
                                + (f"  {r['note']}" if r.get("note") else ""))
                            if "trajectory" in r:
                                r["trajectory"] = Path(r["trajectory"]).name  # relative to run_dir
                            run_dir.mkdir(parents=True, exist_ok=True)
                            status_file.write_text(json.dumps(r, indent=2))
                        r = dict(r)
                        if "trajectory" in r:
                            r["trajectory"] = container_path(ds, run_dir / r["trajectory"])
                        runs[key] = r
                results.append({"name": name, "dataset": ds["dataset"], "feature": feature,
                                "mav0": ds["mav0_c"], "out": container_path(ds, ds["out"]),
                                "folder": str(folder), "runs": runs})
        manifest = {"settings": {"features": features, "num_features": cfg["num_features"],
                                 "python": cfg["python"], "cpp_ros": cfg["cpp_ros"]},
                    "date": time.strftime("%Y-%m-%d %H:%M"), "datasets": results}
        with open(manifest_path, "w") as f:
            json.dump(manifest, f, indent=2)
    elif not manifest_path.is_file():
        sys.exit(f"{manifest_path} not found: run the tests first")

    # ATE + report, in the evaluation image (evo, LaTeX)
    if subprocess.run(["docker", "image", "inspect", EVAL_IMAGE], capture_output=True).returncode != 0:
        log(f"Building {EVAL_IMAGE}")
        subprocess.run(["docker", "build", "-t", EVAL_IMAGE, "-f", REPO / "c++/test/Dockerfile.eval",
                        REPO / "c++/test"], check=True)
    log("ATE and report")
    # One container per dataset, with its folder at /data (ground truth in mav0/),
    # then one for the report.
    ok = True
    with open(manifest_path) as f:
        folders = [d["folder"] for d in json.load(f)["datasets"]]
    for i, folder in enumerate(folders):
        ok &= run(docker_cmd(EVAL_IMAGE, f"python /workspace/tests/tools/evaluate.py /out/manifest.json {i}",
                             [(folder, "/data"), (out, "/out")], "/out"), out / f"eval_{i}.log")
    ok &= run(docker_cmd(EVAL_IMAGE, "python /workspace/tests/tools/evaluate.py /out/manifest.json report",
                         [(out, "/out")], "/out"), out / "report.log")
    if not ok:
        sys.exit(f"Evaluation failed, see {out}/eval_*.log and report.log")
    print((out / "ate_table.txt").read_text())
    log(f"Report: {out / 'report.pdf'}")


if __name__ == "__main__":
    main()
