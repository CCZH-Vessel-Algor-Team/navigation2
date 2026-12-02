"""Which latched path displays belong to the autonomy mode being left."""

SURVEY_PATHS = (
    'line_follow/reference_path',
    'line_follow/execution_path',
    'line_follow/planned_path',
    'line_follow/smoothed_path',
    'line_follow/history_path',
)


def paths_to_clear(previous_mode):
    """Return relative topics whose last path must disappear with this mode."""
    if previous_mode == 'SURVEY':
        return ('plan',) + SURVEY_PATHS
    if previous_mode == 'NAVIGATION':
        return ('plan',)
    return ()


def clear_rejoin_marker(previous_mode):
    return previous_mode == 'SURVEY'
