"""Display-only MediaPipe canned classes; never motor targets."""
import math

LABELS = {
    'Closed_Fist': 'Closed fist / Rock', 'Open_Palm': 'Open palm / Paper',
    'Pointing_Up': 'Index finger up', 'Thumb_Down': 'Thumb down',
    'Thumb_Up': 'Thumb Up', 'Victory': 'Victory / V',
    'ILoveYou': 'I love you',
}


def validated_gesture(label, score):
    if (not isinstance(label, str) or label not in LABELS
            or isinstance(score, bool) or not isinstance(score, (int, float))
            or not math.isfinite(score) or not .6 <= score <= 1):
        return None, 0.0
    return label, float(score)
