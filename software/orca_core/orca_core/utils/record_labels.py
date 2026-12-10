"""English display names for the unchanged, original measurement records."""

# Recognize legacy record identifiers while saving new records in English.
_LEGACY_DIRECTIONS = {
    'Inward': '\u5411\u5185',
    'Outward': '\u5411\u5916',
    'Left': '\u5411\u5de6',
    'Right': '\u5411\u53f3',
    'Unspecified': '\u672a\u786e\u5b9a',
}


DIRECTIONS = {label: label for label in _LEGACY_DIRECTIONS}

def direction_key(value):
    return direction_label(value)


def direction_label(value):
    return next((label for label, key in _LEGACY_DIRECTIONS.items() if key == value), value)


def joint_label(value):
    """Translate known source labels; do not rewrite operator-authored notes."""
    if not value:
        return 'Unlabelled'
    parts = {
        '\u98df\u6307': 'Index', '\u4e2d\u6307': 'Middle',
        '\u65e0\u540d\u6307': 'Ring', '\u5c0f\u62c7\u6307': 'Little',
        '\u5927\u62c7\u6307': 'Thumb', '\u5927\u62c7\u6307\u6839\u90e8': 'Thumb base',
        '\u5c0f\u6307': 'Little', '\u62c7\u6307': 'Thumb',
        '\u6307\u5c16': ' tip', '\u6839\u90e8': ' base',
        '\u624b\u8155': 'Wrist', '\u7b2c\u4e8c\u8282': ' middle',
        '\u5185\u8282': ' inner joint', '\u4e2d\u8282': ' middle joint',
    }
    for source in sorted(parts, key=len, reverse=True):
        value = value.replace(source, parts[source])
    return value
