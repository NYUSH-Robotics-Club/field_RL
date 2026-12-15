"""Read-only UC scenery, derived from the displayed frame (including replay)."""

# A decorative light sequence shared by the two faces of the field model.
_SCENES = ("10100", "11100", "01001", "01011", "11111", "00110", "10101", "10010")


def rune_display(field, profile, seconds):
    if field != 'uc' or profile not in ('sample', 'heavy'):
        return None
    scene = _SCENES[int(seconds / 1.5) % len(_SCENES)]
    return {"panels": [lamp == "1" for lamp in scene]}
