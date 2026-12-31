"""Fixed grammar for the offline demonstration. Consume the entire command."""

import re
from dataclasses import dataclass

_CATEGORIES = {
    "背包": "背包", "双肩包": "背包", "书包": "背包",
    "椅子": "椅子", "座椅": "椅子",
    "桌子": "桌子", "雨伞": "雨伞", "箱子": "箱子", "落地箱": "箱子",
}
_ACTIONS = {"拍照": "capture", "capture": "capture", "返回": "return_home",
            "return_home": "return_home"}
_CATEGORY = "|".join(_CATEGORIES)
_TARGET = re.compile(
    rf"(?:请)?(?:找到|寻找|找|搜索)?"
    rf"(?:(?:(?P<beside>{_CATEGORY})(?:旁边|附近|旁)|靠近(?P<near>{_CATEGORY}))的?)?"
    rf"(?:(?P<color>[红蓝黑白黄绿灰])色?的?)?"
    rf"(?P<category>{_CATEGORY})"
)
_ACTION = re.compile(r"(?:靠近)?(拍照|capture)|(返回|return_home)")


@dataclass(frozen=True)
class ParsedInstruction:
    category: str
    color: str | None
    near_category: str | None
    actions: tuple[str, ...]


def parse_instruction(instruction: str) -> ParsedInstruction:
    text = re.sub(r"\s+", "", instruction).removesuffix("。")
    target = _TARGET.match(text)
    if not target:
        raise ValueError("unsupported target or spatial constraint")

    tail = text[target.end():]
    actions = []
    while tail:
        tail = re.sub(r"^[，,、]?(?:然后|并且|并|后|再)?", "", tail, count=1)
        action = _ACTION.match(tail)
        if not action:
            raise ValueError("unsupported constraint or action")
        actions.append(_ACTIONS[action[1] or action[2]])
        tail = tail[action.end():]

    reference = target["beside"] or target["near"]
    return ParsedInstruction(
        _CATEGORIES[target["category"]],
        target["color"] + "色" if target["color"] else None,
        _CATEGORIES[reference] if reference else None,
        tuple(actions),
    )
