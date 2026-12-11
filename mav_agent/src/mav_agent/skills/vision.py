from __future__ import annotations

from mav_agent.qwen_bbox import describe_frame_with_qwen
from mav_agent.session import DroneSession
from mav_agent.skills.helpers import bool_arg, query_from_args
from mav_agent.skills.registry import register_skill


def _rtsp(session: DroneSession, args: dict[str, str]) -> str:
    url = (args.get("url") or args.get("_positional") or "").strip()
    if not url:
        return "Usage: rtsp url=<rtsp_url>"
    return session.start_rtsp(url)


def _describe(session: DroneSession, args: dict[str, str]) -> str:
    prompt = (args.get("prompt") or args.get("q") or args.get("_positional") or "").strip()
    if not prompt:
        prompt = None
    frame = session.capture_frame(timeout=12.0)
    if frame is None:
        return (
            "No video frame available. Use --video-port 5600 (do not run a separate gst-launch "
            "on the same port), ensure Gazebo/SITL camera is streaming, wait a few seconds, retry."
        )
    try:
        vision = session.vision_config
        text = describe_frame_with_qwen(
            frame,
            prompt,
            api_key=vision.api_key,
            model_name=vision.model,
            base_url=vision.base_url,
            qwen_api=vision.qwen_api,
        )
    except Exception as e:
        return f"Vision inference failed: {e}"
    if not text:
        return "Vision model returned an empty response."
    return text


def _follow(session: DroneSession, args: dict[str, str]) -> str:
    query = query_from_args(args, "person")
    duration_s = (args.get("duration") or "").strip() or "0"
    try:
        duration = float(duration_s)
    except ValueError:
        return "Invalid duration (expected a number)."
    size_s = (args.get("target_size") or "").strip()
    try:
        target_size = float(size_s) if size_s else None
    except ValueError:
        return "Invalid target_size (expected a number, box height / frame height)."
    return session.get_tracker().track(
        query=query,
        duration=duration,
        keep_distance=bool_arg(args, "keep_distance", False),
        target_size=target_size,
        confirm=bool_arg(args, "confirm", True),
    )


def register_vision_skills() -> None:
    register_skill(
        "rtsp",
        "Start RTSP video stream before follow or tracking",
        _rtsp,
        for_openai={"url": "RTSP URL (e.g. rtsp://host:8554/stream)"},
    )
    register_skill(
        "describe",
        "Capture one camera frame and describe the scene with Qwen-VL (what the drone sees)",
        _describe,
        for_openai={
            "prompt": "Optional question about the image (default: general scene description)",
        },
    )
    register_skill(
        "follow",
        "Start visual follow: Qwen bbox + CSRT tracker. Holds altitude and yaws to keep the "
        "target centered; with keep_distance=true also moves forward/back to hold its distance "
        "(forward camera: box size; tilted camera, mav-cli --camera-pitch: the target's feet on "
        "the centre row, i.e. ground distance ~ altitude at -45 deg; fly higher to follow farther). "
        "By default it only LOCKS ON and waits: the operator checks the box on the follow "
        "video, then follow_confirm starts motion (stop cancels; expires after 20 s). "
        "Never call follow_confirm yourself unless the user confirms the target.",
        _follow,
        for_openai={
            "query": "What to detect and track (e.g. person, car)",
            "duration": "Seconds to run after confirmation; 0 means until stop",
            "confirm": "true/false, default true (wait for follow_confirm before moving)",
            "keep_distance": "true/false, default false (yaw only, no forward/back motion)",
            "target_size": "With keep_distance and a forward camera: target box height / frame "
            "height to hold (0.05-0.95, default 0.5; bigger = closer). Not used with a tilted camera",
        },
    )
    register_skill(
        "follow_confirm",
        "Start motion for the target that follow locked on (only after the user has checked "
        "the box on the follow video and confirmed it)",
        lambda session, args: session.get_tracker().confirm(),
    )
    register_skill(
        "stop",
        "Stop visual tracking",
        lambda session, args: session.get_tracker().stop(),
    )
