def overlay_is_current(last_overlay, now):
    """Prefer the detector's rendered boxes until its stream stalls."""
    if last_overlay is None:
        return False
    age = (now - last_overlay).nanoseconds
    return 0 <= age <= 2_000_000_000
