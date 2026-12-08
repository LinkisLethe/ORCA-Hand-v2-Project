"""Display-only MediaPipe canned classes; never motor targets."""
import math

LABELS = {
    'Closed_Fist': '握拳 / 石头', 'Open_Palm': '张掌 / 布',
    'Pointing_Up': '食指朝上', 'Thumb_Down': '拇指朝下',
    'Thumb_Up': '拇指朝上 / 点赞', 'Victory': '剪刀手 / V',
    'ILoveYou': '我爱你手势',
}


def validated_gesture(label, score):
    if (not isinstance(label, str) or label not in LABELS
            or isinstance(score, bool) or not isinstance(score, (int, float))
            or not math.isfinite(score) or not .6 <= score <= 1):
        return None, 0.0
    return label, float(score)
