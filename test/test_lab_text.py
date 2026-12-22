"""The lab apps and the map viewer keep the wording the text audit removed out of their pages."""

from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parent.parent / 'scripts'
GONE = {
    'dashboards/webteleop/teleop.html': (
        'Web teleop',
        "'STOPPED'",
        "'TIMED OUT'",
        'Driving zero',
        'Is the detector running?',
        'inference is off at boot',
        'detection(s)',
        'then Send',
        'WASD<br>',
        "'No battery reading'",
        "toast('Loaded.')",
        "'m/s2'",
        "'uT'",
        '>Tune<',
    ),
    'dashboards/linefollow/linefollow.html': (
        'Line follow',
        "'LINE FOUND'",
        "'LINE LOST'",
        'Holding the last command',
        'Drag both thumbs',
        'Low above high wraps',
        "toast('Loaded.')",
        '>Tune<',
    ),
    'dashboards/wallfollow/wallfollow.html': (
        'Wall follow',
        'Distances are capped here',
        "label: 'speed'",
        "toast('Loaded.')",
        '>Tune<',
    ),
    'dashboards/camlabel/camlabel.html': (
        'Camera label',
        'Spacebar also snaps',
        '>Prev<',
        'None yet',
        'Snap failed',
        'Saved u',
        'Pick an unlabeled image',
        'click a corner, move',
    ),
    'dashboards/smartfollow/smartfollow.html': (
        'Smart follow',
        "'CAR FOLLOWING'",
        "'WALL FOLLOWING'",
        '>WALL FOLLOWING<',
        'Distances are capped here',
        "label: 'speed (0 to 1",
        'detection(s)',
        "toast('Loaded.')",
        '>Tune<',
    ),
    'dashboards/pursuit/pursuit.html': (
        'Pure pursuit',
        'detection(s)',
        "toast('Loaded.')",
        '>Tune<',
    ),
    'dashboards/eps/eps.html': ("toast('Loaded.')",),
    'mapview.html': (
        'Checks are running',
        "'Checking...'",
        'Saving...',
        'Stopping...',
        'Working...',
        'Failed: ',
        'Use Keep in Maps',
        'Speed limited for mapping',
        'to prevent map blur',
        'Where is the car',
        'Set pose: Tap',
        'is open. Close it',
        'Drive slowly until it shows',
        'exists. Replace it?',
        'Cannot read',
        'No maps yet',
        'Mapping can start',
        "'done'",
    ),
    'web/logs.js': ("toast('Log saved.')",),
    'web/charts.js': ("'No data.'",),
}


@pytest.mark.parametrize('name', sorted(GONE))
def test_removed_wordings_stay_out(name):
    text = (SCRIPTS / name).read_text()
    for gone in GONE[name]:
        assert gone not in text, (name, gone)


@pytest.mark.parametrize(
    'name, labels',
    [
        ('dashboards/linefollow/linefollow.html', ('Angle kp', 'Crop top', 'Min area')),
        ('dashboards/wallfollow/wallfollow.html', ('Kp', 'Look angle', 'Side weight')),
        ('dashboards/webteleop/teleop.html', ("label: 'Speed'", "label: 'Angle'")),
        (
            'dashboards/smartfollow/smartfollow.html',
            ("label: 'Side weight'", "label: 'Safety area'"),
        ),
        ('dashboards/pursuit/pursuit.html', ("label: 'Angle kp'", "label: 'Max detections'")),
    ],
)
def test_sliders_have_readable_labels(name, labels):
    text = (SCRIPTS / name).read_text()
    for label in labels:
        assert label in text, (name, label)
