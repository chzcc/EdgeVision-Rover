"""Fixed grammar for the offline demonstration. Consume the entire command."""

import re
from dataclasses import dataclass

_CATEGORIES = {
    "背包": "背包", "双肩包": "背包", "书包": "背包",
    "椅子": "椅子", "座椅": "椅子",
    "桌子": "桌子", "雨伞": "雨伞", "箱子": "箱子", "落地箱": "箱子",
}
_ACTIONS = {
    "拍照": "capture", "拍张照": "capture", "拍个照": "capture",
    "靠近拍照": "capture", "capture": "capture",
    "返回起点": "return_home", "返回": "return_home", "回到起点": "return_home",
    "回起点": "return_home", "回去": "return_home", "return_home": "return_home",
}
_CATEGORY = "|".join(_CATEGORIES)
_TARGET = re.compile(
    rf"(?:请|帮我|麻烦)?(?:帮忙)?(?:去找|找一下|找到|寻找|找|搜索)?(?:一个|一只|那个|这个)?"
    rf"(?:(?:(?:在)?(?P<beside>{_CATEGORY})(?:旁边|附近|旁|边上)|靠近(?P<near>{_CATEGORY}))的?)?"
    rf"(?:(?P<color>[红蓝黑白黄绿灰])色?的?)?"
    rf"(?P<category>{_CATEGORY})"
)
_ACTION = re.compile(r"[，,、]?(?:然后|并且|并|后|再|接着)?(" + "|".join(_ACTIONS) + ")")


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

    offset = target.end()
    actions = []
    while offset < len(text):
        action = _ACTION.match(text, offset)
        if not action:
            raise ValueError("unsupported constraint or action")
        actions.append(_ACTIONS[action[1]])
        offset = action.end()

    reference = target["beside"] or target["near"]
    return ParsedInstruction(
        _CATEGORIES[target["category"]],
        target["color"] + "色" if target["color"] else None,
        _CATEGORIES[reference] if reference else None,
        tuple(actions),
    )
