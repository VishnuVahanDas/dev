import ast
import base64
import json
import os

import cv2
from openai import OpenAI

from mav_agent.defaults import (
    ALIBABA_BASE_URL,
    ALIBABA_QWEN_MODEL,
    DEFAULT_QWEN_MODEL,
    QWEN_API,
    QWEN_DEFAULT_API_KEY,
    QWEN_DEFAULT_BASE_URL,
)


def _rgb_to_jpeg_b64(frame):
    bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    _, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])

    return base64.b64encode(buf.tobytes()).decode("ascii")


def _qwen_vision_chat(
    frame,
    prompt: str,
    *,
    api_key=None,
    model_name=None,
    base_url=None,
    qwen_api: str = QWEN_API,
) -> str:
    mode = qwen_api.lower()
    if mode == "remote":
        key = api_key or os.getenv("ALIBABA_API_KEY")
        if not key:
            raise ValueError("ALIBABA_API_KEY required when --qwen-api remote")
        resolved_base = base_url or ALIBABA_BASE_URL
        resolved_model = (
            model_name if model_name and model_name != DEFAULT_QWEN_MODEL else ALIBABA_QWEN_MODEL
        )
    else:
        key = api_key or QWEN_DEFAULT_API_KEY
        resolved_base = base_url or QWEN_DEFAULT_BASE_URL
        resolved_model = model_name or DEFAULT_QWEN_MODEL
    b64 = _rgb_to_jpeg_b64(frame)
    client = OpenAI(base_url=resolved_base, api_key=key)
    resp = client.chat.completions.create(
        model=resolved_model,
        messages=[
            {
                "role": "user",
                "content": [
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    {"type": "text", "text": prompt},
                ],
            }
        ],
        max_tokens=1024,
    )
    content = resp.choices[0].message.content
    if not content:
        return ""
    return content if isinstance(content, str) else str(content)


def describe_frame_with_qwen(
    frame,
    prompt: str | None = None,
    *,
    api_key=None,
    model_name=None,
    base_url=None,
    qwen_api: str = QWEN_API,
) -> str:
    """General VLM caption / scene description for one RGB frame."""
    text = (
        prompt
        or "Describe what you see in this image. Include objects, terrain, motion, and anything "
        "relevant for drone operation. Be concise but specific."
    )
    return _qwen_vision_chat(
        frame,
        text,
        api_key=api_key,
        model_name=model_name,
        base_url=base_url,
        qwen_api=qwen_api,
    ).strip()


def get_bbox_from_qwen_frame(
    frame,
    object_name=None,
    api_key=None,
    model_name=None,
    base_url=None,
    qwen_api: str = QWEN_API,
):
    # Qwen2.5-VL's native grounding prompt. It answers with [{"bbox_2d": [x1, y1, x2, y2], ...}]
    # in pixels of the image sent, or plain text ("There are none.") when the object is absent.
    # The older "return {'bbox': ...} or None" prompt made the 3B model answer None even for an
    # obvious object.
    prompt = (
        f"Locate the {object_name or 'most prominent object'} in the image, "
        "output its bbox coordinates using JSON format."
    )
    text = _qwen_vision_chat(
        frame,
        prompt,
        api_key=api_key,
        model_name=model_name,
        base_url=base_url,
        qwen_api=qwen_api,
    )
    if not text:
        return None
    return _parse_bbox_json(text)


def _parse_bbox_json(response):
    """First box in a Qwen reply, as (x1, y1, x2, y2), or None.

    Accepts the native Qwen2.5-VL list ([{"bbox_2d": [...], "label": ...}], often in a ```json
    fence), a single {"bbox": [...]} / {"bbox_2d": [...]} object, and Python-style single quotes.
    """
    if not response:
        return None
    for open_ch, close_ch in (("[", "]"), ("{", "}")):
        start, end = response.find(open_ch), response.rfind(close_ch) + 1
        if start < 0 or end <= start:
            continue
        snippet = response[start:end]
        try:
            data = json.loads(snippet)
        except ValueError:
            try:
                data = ast.literal_eval(snippet)
            except (ValueError, SyntaxError):
                continue
        items = data if isinstance(data, list) else [data]
        for item in items:
            if not isinstance(item, dict):
                continue
            bb = item.get("bbox_2d", item.get("bbox"))
            if isinstance(bb, (list, tuple)) and len(bb) == 4:
                try:
                    return tuple(float(v) for v in bb)
                except (TypeError, ValueError):
                    continue
    return None
