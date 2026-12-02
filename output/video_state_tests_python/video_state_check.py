"""Run the archived Python model and record the video-state verification data."""

import argparse
import csv
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2 as cv
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / "python_origin"))
import Const
import main as tracker
from filter import RobustDistanceFilter
import PnP.image_process as pnp

REFERENCE_FPS = 119.997728
PLATES = {"mid": "middle", "middle": "middle", "minus": "minus", "plus": "plus"}
REASONS = {
    -1: "未检测到候选",
    1: "PnP 求解失败",
    2: "重投影误差过大",
    3: "深度非正",
    4: "深度与粗估值量级不符",
}
CORNER_FIELDS = [f"corner{i}_{axis}_px" for i in range(4) for axis in "uv"]
OBS_FIELDS = [
    "frame_id", "time_s", "candidate_id", *CORNER_FIELDS, "center_u_px",
    "center_v_px", "plate_id", "pnp_valid", "tvec_x_m", "tvec_y_m", "tvec_z_m",
    "reprojection_error_px", "used_for_state", "used_for_distance_filter",
    "distance_raw_m", "distance_filtered_m", "reason",
]
STATE_FIELDS = [
    "frame_id", "time_s", "state_status", "segment_id", "primary_plate_id",
    "rotation_center_x_m", "rotation_center_y_m", "rotation_center_z_m",
    "axis_x", "axis_y", "axis_z", "theta_rad", "omega_rad_s",
]
MODEL_FIELDS = [
    "frame_id", "candidate_id", "mode", "px_m", "py_m", "pz_m",
    "projected_u_px", "projected_v_px",
]


class PnPRecorder:
    """Capture diagnostics from the original PnP pipeline once per frame."""

    def __init__(self):
        detect = pnp.Find_Aim.Dispose_image_inRange
        solve = pnp.Solve_PnP.PnP_img
        project = pnp.projectPoints.project_points_img

        def record_candidates(image):
            self.candidates = detect(image)
            return self.candidates

        def record_poses(candidates):
            self.poses = solve(candidates)
            return self.poses

        def record_projections(*args):
            self.projections = project(*args)
            return self.projections

        pnp.Find_Aim.Dispose_image_inRange = record_candidates
        pnp.Solve_PnP.PnP_img = record_poses
        pnp.projectPoints.project_points_img = record_projections

    def observe(self, frame, fields):
        result = pnp.image_process(frame)
        if not self.candidates:
            return result, [], None

        successes, _, translations = self.poses
        rows = []
        primary = None
        centers = [np.mean(corners, axis=0) for corners in self.candidates]
        order = sorted(range(len(centers)), key=lambda i: tuple(centers[i]))
        for candidate_id, index in enumerate(order):
            corners = self.candidates[index]
            u, v = centers[index]
            row = dict(
                fields, candidate_id=candidate_id, center_u_px=u, center_v_px=v,
                plate_id="unknown", pnp_valid=0, used_for_state=0,
                used_for_distance_filter=0,
            )
            row.update(zip(CORNER_FIELDS, corners.reshape(-1)))
            if not successes[index] or not np.isfinite(translations[index]).all():
                row["reason"] = REASONS[1]
            else:
                tx, ty, tz = translations[index].reshape(3)
                if tz <= 0:
                    row["reason"] = REASONS[3]
                else:
                    error = pnp.tools.Get_reprojection_error(corners, self.projections[index])
                    row.update(
                        pnp_valid=1, tvec_x_m=tx, tvec_y_m=ty, tvec_z_m=tz,
                        reprojection_error_px=error, distance_raw_m=math.hypot(tx, ty, tz),
                    )
                    quality = pnp.tools.check_PnP(corners, self.projections[index], tz)
                    if quality:
                        row["reason"] = REASONS[quality]
                    elif index:
                        row["reason"] = "原状态估计只使用检测顺序中的首个候选"
            if index == 0 and isinstance(result, tuple) and row["pnp_valid"]:
                primary = row
            rows.append(row)
        return (result if primary is not None else -1), rows, primary


def step(frame_id, time_s, frame, result):
    tracker.PnP.result = result
    tracker.primary_plate_id = None

    # The archive compares an ndarray with None after a long gap. Carry out
    # its intended reset in this test entry point before that comparison.
    reset = (
        not isinstance(result, tuple)
        and tracker.last_center is not None
        and (tracker.None_aim_frame + 1) / tracker.fps > 0.5
    )
    if reset:
        tracker.model = tracker.fitting.model()
        tracker.last_center = None

    previous_model = tracker.model
    previously_tracked = tracker.last_center is not None
    tracker.frame_process(frame_id, time_s, frame)
    fit_failed = previously_tracked and previous_model is not tracker.model and not reset
    return reset, fit_failed


def writer(handle, fields):
    output = csv.DictWriter(handle, fieldnames=fields)
    output.writeheader()
    return output


def run(video, destination, mask):
    recorder = PnPRecorder()
    tracker.PnP = SimpleNamespace(image_process=lambda _frame: tracker.PnP.result)
    tracker.model = tracker.fitting.model()
    tracker.last_center = None
    tracker.None_aim_frame = 0
    tracker.segment_id = 0
    cv.setNumThreads(2)
    cap = cv.VideoCapture(str(video))
    if not cap.isOpened():
        raise RuntimeError(f"无法打开 {video}")
    fps = cap.get(cv.CAP_PROP_FPS)
    tracker.fps = fps if math.isfinite(fps) and fps > 0 else REFERENCE_FPS
    filters = {}
    segments = {}
    frame_id = 0
    destination.mkdir(parents=True, exist_ok=True)

    def open_csv(name):
        return (destination / name).open("w", encoding="utf-8-sig", newline="")

    try:
        with (
            open_csv("states.csv") as state_file,
            open_csv("observations.csv") as obs_file,
            open_csv("model.csv") as model_file,
            open_csv("trace.csv") as trace_file,
        ):
            states = writer(state_file, STATE_FIELDS)
            observations = writer(obs_file, OBS_FIELDS)
            models = writer(model_file, MODEL_FIELDS)
            trace = writer(trace_file, ["frame_id", "candidate_count", "reset"])
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                time_s = frame_id / tracker.fps
                fields = dict(frame_id=frame_id, time_s=time_s)
                masked = mask and 1200 <= frame_id < 1260
                result, rows, primary = (
                    (-1, [], None) if masked else recorder.observe(frame, fields)
                )
                reset, fit_failed = step(frame_id, time_s, frame, result)
                trace.writerow(dict(frame_id=frame_id, candidate_count=len(rows), reset=int(reset)))

                state = dict(fields, state_status="masked" if masked else "no_observation")
                if primary is not None:
                    current = tracker.model
                    plate = PLATES.get(tracker.primary_plate_id)
                    if fit_failed or (current.status and plate is None):
                        state["state_status"] = "association_uncertain"
                    elif not current.status:
                        state["state_status"] = "initializing"
                        primary["reason"] = "正在收集初始化观测"
                    else:
                        state.update(
                            state_status="valid",
                            segment_id=segments.setdefault(tracker.segment_id, len(segments)),
                            primary_plate_id=plate,
                            theta_rad=current.Get_theta_mid(time_s),
                            omega_rad_s=current.omega,
                        )
                        state.update(zip(STATE_FIELDS[5:11], [*current.C, *current.a]))
                        primary.update(
                            plate_id=plate, used_for_state=1, used_for_distance_filter=1,
                            distance_filtered_m=filters.setdefault(plate, RobustDistanceFilter())
                            .update(time_s, primary["distance_raw_m"]),
                        )
                        prediction = current.Predict_position(plate, time_s)
                        zeros = np.zeros(3, dtype=np.float64)
                        u, v = tracker.tools.projectPoints(prediction, zeros, zeros)
                        models.writerow(dict(
                            frame_id=frame_id, candidate_id=primary["candidate_id"],
                            mode=current.mode, px_m=prediction[0], py_m=prediction[1],
                            pz_m=prediction[2], projected_u_px=u, projected_v_px=v,
                        ))
                elif not masked and not rows:
                    rows.append(dict(
                        fields, plate_id="unknown", pnp_valid=0,
                        used_for_state=0, used_for_distance_filter=0, reason=REASONS[-1],
                    ))
                observations.writerows(rows)
                states.writerow(state)
                frame_id += 1
                if frame_id % 500 == 0:
                    print(f"{destination.name}: {frame_id} frames", flush=True)
    finally:
        cap.release()
    print(f"{destination.name}: decoded {frame_id} frames at {tracker.fps} FPS", flush=True)
    if frame_id == 0:
        raise RuntimeError("视频没有解码出任何帧")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("normal", "masked"))
    parser.add_argument("--video", type=Path, default=Path("input/video.avi"))
    parser.add_argument("--output", type=Path, default=Path("python_runs"))
    args = parser.parse_args()
    run(args.video, args.output / args.mode, args.mode == "masked")
