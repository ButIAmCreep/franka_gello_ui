from collections import defaultdict
from types import SimpleNamespace

import pytest
from std_msgs.msg import Header

from teleop_data_collector.archive_relays import ArchiveRelays
from teleop_data_collector.bag_validation import _inspect_message_content
from teleop_data_collector.collector_contract import ARCHIVE_ARM_STATUS_TOPIC


def relay_status(accepted, faults=()):
    output = []
    relay = SimpleNamespace(diagnostics_publisher=SimpleNamespace(publish=output.append))
    message = SimpleNamespace(header=Header(), source='gello', accepted_sides=accepted, faults=faults)
    ArchiveRelays._arm_status(relay, message)
    assert len(output) == 1
    return output[0]


def validate(message):
    engagement = defaultdict(list)
    _inspect_message_content(ARCHIVE_ARM_STATUS_TOPIC, message, 100, 99,
                             defaultdict(), defaultdict(), engagement)
    return engagement


def test_diagnostic_preserves_engagement():
    message = relay_status(['left'])
    assert message.status[0].level in (0, b"\x00")
    assert validate(message) == {'arm:left': [(99, True)], 'arm:right': [(99, False)]}


def test_diagnostic_rejects_faults_and_unknown_sides():
    for message in (relay_status(['left'], ['collision']), relay_status(['wrong'])):
        with pytest.raises(ValueError, match='faults'):
            validate(message)


def test_diagnostic_rejects_missing_or_invalid_acceptance():
    message = relay_status(['right'])
    message.status[0].values.pop()
    with pytest.raises(ValueError, match='invalid right acceptance'):
        validate(message)
