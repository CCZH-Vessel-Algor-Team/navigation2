from usv_autonomy.display_clear import clear_rejoin_marker, paths_to_clear


def test_leaving_navigation_clears_only_the_global_plan():
    assert paths_to_clear('NAVIGATION') == ('plan',)
    assert clear_rejoin_marker('NAVIGATION') is False


def test_leaving_survey_clears_plan_and_line_follow_paths():
    topics = paths_to_clear('SURVEY')
    assert topics[0] == 'plan'
    assert 'line_follow/reference_path' in topics
    assert 'line_follow/history_path' in topics
    assert 'line_follow/execution_path' in topics
    assert clear_rejoin_marker('SURVEY') is True


def test_hold_has_no_latched_path_topics():
    assert paths_to_clear('HOLD') == ()
    assert paths_to_clear('') == ()
    assert clear_rejoin_marker('HOLD') is False
