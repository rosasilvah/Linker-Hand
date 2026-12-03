# -*- coding: utf-8 -*-
"""
English names for strings that come from the upstream SDK.

The official linkerhand-python-sdk (third_party/, kept unmodified) defines joint names,
preset gesture names and preset groups in Chinese (example/gui_control/config/constants.py).
These tables map those upstream strings to the English labels shown in the GUI.
The Chinese keys below are data copied from the SDK, not UI text; unknown names are
passed through unchanged.
"""
import re


_JOINT_EN = {
    "大拇指弯曲": "Thumb flex", "拇指弯曲": "Thumb flex", "大拇指横摆": "Thumb abduction", "拇指侧摆": "Thumb abduction",
    "食指弯曲": "Index", "中指弯曲": "Middle", "无名指弯曲": "Ring", "小拇指弯曲": "Pinky",
    "拇指": "Thumb", "食指": "Index", "中指": "Middle", "无名指": "Ring", "小指": "Pinky", "小拇指": "Pinky",
    "拇指根部": "Thumb base", "大拇指根部": "Thumb base", "食指根部": "Index base", "中指根部": "Middle base",
    "无名指根部": "Ring base", "小指根部": "Pinky base", "小拇指根部": "Pinky base",
    "大拇指侧摆": "Thumb abduction", "食指侧摆": "Index abduction", "中指侧摆": "Middle abduction",
    "无名指侧摆": "Ring abduction", "小指侧摆": "Pinky abduction", "小拇指侧摆": "Pinky abduction",
    "拇指横摆": "Thumb roll", "大拇指横滚": "Thumb roll", "拇指旋转": "Thumb rotation",
    "拇指尖部": "Thumb tip", "大拇指指尖": "Thumb tip", "食指指尖": "Index tip", "中指指尖": "Middle tip",
    "无名指指尖": "Ring tip", "小拇指指尖": "Pinky tip",
    "食指末端": "Index tip", "中指末端": "Middle tip", "无名指末端": "Ring tip", "小指末端": "Pinky tip",
    "大拇指中部": "Thumb middle", "食指中部": "Index middle", "中指中部": "Middle middle",
    "无名指中部": "Ring middle", "小拇指中部": "Pinky middle",
    "预留": "Reserved",
}

_PRESET_EN = {
    "张开": "Open", "握拳": "Fist", "OK": "OK", "点赞": "Thumbs up", "赞2": "Thumbs up 2", "默认": "Default", "准备1": "Ready 1",
    "壹": "One", "贰": "Two", "叁": "Three", "肆": "Four", "伍": "Five", "陆": "Six", "柒": "Seven", "漆": "Seven",
    "捌": "Eight", "玖": "Nine", "壹1": "One (alt)", "柒1": "Seven 1", "柒2": "Seven 2",
    "拇指对中指": "Thumb to middle", "拇指对无名指": "Thumb to ring", "拇指对小指": "Thumb to pinky",
}
_FINGER_EN = {"拇指": "Thumb", "食指": "Index", "中指": "Middle", "无名指": "Ring", "小拇指": "Pinky", "小指": "Pinky"}
_PRESET_PATTERNS = [
    (re.compile(r"^序列动作(\d+)$"), r"Sequence \1"),
    (re.compile(r"^动作(\d+)$"), r"Motion \1"),
    (re.compile(r"^根部(\d+)$"), r"Base \1"),
    (re.compile(r"^末端(\d+)$"), r"Tip \1"),
    (re.compile(r"^侧摆(\d+)$"), r"Abduction \1"),
    (re.compile(r"^弯曲(\d+)$"), r"Flex \1"),
    (re.compile(r"^(拇指|食指|中指|无名指|小拇指|小指)压感准备(\d+)$"), "touch prep"),
    (re.compile(r"^(拇指|食指|中指|无名指|小拇指|小指)压感测试$"), "touch test"),
    (re.compile(r"^(拇指|食指|中指|无名指|小拇指|小指)压感(\d*)$"), "touch"),
]
_GROUP_EN = {"基本手势": "Basic gestures", "数字手势": "Number gestures", "序列动作": "Sequences",
             "压感测试": "Touch tests", "其他": "Other"}


def joint_en(name: str) -> str:
    return _JOINT_EN.get(name, name)


def preset_en(name: str) -> str:
    if name in _PRESET_EN:
        return _PRESET_EN[name]
    for pat, rep in _PRESET_PATTERNS:
        m = pat.match(name)
        if not m:
            continue
        if rep in ("touch prep", "touch test", "touch"):
            finger = _FINGER_EN[m.group(1)]
            num = m.group(2) if m.lastindex and m.lastindex >= 2 else ""
            return f"{finger} {rep} {num}".strip()
        return pat.sub(rep, name)
    return name


def group_en(name: str) -> str:
    return _GROUP_EN.get(name, name)
