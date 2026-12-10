"""Parse the work screen commands before any ROS call or approval dialog."""
import os
from pathlib import Path
import re
import shlex

COLOR_WORDS = {"BLUE": ("파랑", "파란", "청색"), "RED": ("빨강", "빨간", "적색"),
               "GREEN": ("초록", "녹색"), "YELLOW": ("노랑", "노란", "황색")}
COLOR = "|".join(word for words in COLOR_WORDS.values() for word in words)
FETCH = re.compile(
    rf"({COLOR})\s*(?:상자|팔레트)?\s*(?:를|을)?\s*(?:전체|전부|다)\s*"
    r"(?:반출|출고|가져와)\s*(?:해\s*줘|해\s*주세요|해|줘|주세요)?[.!]?"
)
CANCEL = re.compile(r"(?:지금\s*)?(?:반출|출고)\s*(?:을\s*)?취소\s*(?:해\s*줘|해|줘|해주세요|해 주세요)?[.!]?")


def query_credentials():
    model = os.getenv("SORTING_AGENT_MODEL", "claude-haiku-5-5")
    key = os.getenv("ANTHROPIC_API_KEY")
    if key:
        return model, key
    # Installed scripts live under install/. Search up to the checkout root.
    for start in (Path(__file__).resolve().parent, Path.cwd()):
        root = next((path for path in (start, *start.parents) if (path / ".git").exists()), None)
        if root is None:
            continue
        try:
            lines = (root / ".env").read_text().splitlines()
        except OSError:
            continue
        for line in lines:
            name, sep, value = line.strip().removeprefix("export ").partition("=")
            if sep and name.strip() == "ANTHROPIC_API_KEY":
                try:
                    values = shlex.split(value, comments=True)
                except ValueError:
                    continue
                if len(values) == 1 and values[0]:
                    return model, values[0]
    return model, None


def parse_command(text):
    text = text.strip()
    colors = [color for color, words in COLOR_WORDS.items() if any(word in text for word in words)]
    color = colors[0] if len(colors) == 1 else None
    if CANCEL.fullmatch(text):
        return "cancel_fetch", None
    if any(word in text for word in ("반출", "출고")) and any(
        word in text for word in ("어디까지", "상태", "진행")
    ):
        if len(colors) > 1 or any(word in text for word in ("취소", "가져와", "전체")):
            return "reject", None
        return "get_fetch_status", color
    if any(word in text for word in ("반출", "출고", "가져와", "취소")):
        if color and FETCH.fullmatch(text):
            return "request_fetch", color
        return "reject", None
    if len(colors) > 1:
        return "reject", None
    if "팔레트" in text or "총무게" in text or "합계" in text:
        return ("pallet_weight", color) if color else ("reject", None)
    if "무게" in text or "kg" in text:
        return ("visual_carton_weight" if any(word in text for word in ("화면", "카메라", "보이는"))
                else "carton_weight"), color
    if "재고" in text or (color and ("몇 개" in text or "몇개" in text)):
        return "get_inventory", color
    return "reject", None


def classify_read_only(text, model, api_key):
    """Translate a free-form query into an existing read-only ROS operation."""
    import json
    from urllib.request import Request, urlopen

    options = ["get_inventory", "carton_weight", "pallet_weight", "get_fetch_status", "reject"]
    request = Request(
        "https://api.anthropic.com/v1/messages",
        headers={"x-api-key": api_key, "anthropic-version": "2023-06-01",
                 "content-type": "application/json"},
        data=json.dumps({
            "model": model,
            "max_tokens": 128,
            "system": "Classify Korean factory operator questions. Use reject for commands or unclear requests. "
                      "Never infer a color when the operator did not identify one.",
            "messages": [{"role": "user", "content": text}],
            "tools": [{"name": "classify_query", "description": "Select a read-only query.",
                       "input_schema": {"type": "object", "properties": {
                           "intent": {"type": "string", "enum": options},
                           "color": {"type": "string", "enum": [*COLOR_WORDS, "NONE"]},
                       }, "required": ["intent", "color"], "additionalProperties": False}}],
            "tool_choice": {"type": "tool", "name": "classify_query"},
        }).encode(),
    )
    try:
        with urlopen(request, timeout=4.0) as response:
            blocks = json.load(response)["content"]
        tool = next(block["input"] for block in blocks
                    if block.get("type") == "tool_use" and block.get("name") == "classify_query")
        intent, color = tool["intent"], tool["color"]
        if intent in options and color in [*COLOR_WORDS, "NONE"]:
            return intent, None if color == "NONE" else color
    except (OSError, ValueError, KeyError, TypeError, StopIteration):
        pass
    return "reject", None
