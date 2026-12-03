"""Tests for sensor registry transport in the UI ROS adapter."""

import math
import os
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt5.QtWidgets import QApplication

from fault_detector_spot.ui.ros.sensor_registry_client import (
    SensorRegistryClient,
)


@pytest.fixture(scope="module", autouse=True)
def application():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def registry(application):
    node, services = Mock(), {}
    node.create_client.side_effect = lambda _type, name: services.setdefault(
        name, Mock(service_is_ready=Mock(return_value=True)),
    )
    client = SensorRegistryClient(node)
    yield client, services
    client.destroy()


@pytest.mark.parametrize("operation,service", [
    ("create_sensor", SensorRegistryClient.ADD_SENSOR_SERVICE),
    ("update_sensor", SensorRegistryClient.UPDATE_SENSOR_SERVICE),
])
def test_mount_save_transports_transform_and_channels_and_decodes_edit_view(registry, operation, service):
    client, services = registry
    future = getattr(client, operation)(
        "test",
        "Test sensor",
        (0.20, -0.01, 0.03),
        (0.0, 0.0, 90.0),
        (
            SimpleNamespace(
                channel_id="magnetic_field",
                topic="/sensors/bmm150_probe/magnetic_field",
                message_type="sensor_msgs/msg/MagneticField",
            ),
        ),
    )

    assert future is not None
    request = services[service].call_async.call_args.args[0]
    assert request.sensor.sensor_id == "test"
    assert request.sensor.display_name == "Test sensor"
    assert request.sensor.hand_to_probe.position.x == pytest.approx(0.20)
    assert request.sensor.hand_to_probe.position.y == pytest.approx(-0.01)
    assert request.sensor.hand_to_probe.position.z == pytest.approx(0.03)
    assert request.sensor.hand_to_probe.orientation.x == pytest.approx(0.0)
    assert request.sensor.hand_to_probe.orientation.y == pytest.approx(0.0)
    assert request.sensor.hand_to_probe.orientation.z == pytest.approx(
        math.sqrt(0.5)
    )
    assert request.sensor.hand_to_probe.orientation.w == pytest.approx(
        math.sqrt(0.5)
    )
    assert len(request.sensor.channels) == 1
    assert request.sensor.channels[0].channel_id == "magnetic_field"
    assert request.sensor.channels[0].topic == (
        "/sensors/bmm150_probe/magnetic_field"
    )
    assert request.sensor.channels[0].message_type == (
        "sensor_msgs/msg/MagneticField"
    )
    assert request.sensor.channels[0].source_kind == "ros_topic"
    view = client._definition_view(request.sensor)
    assert view.sensor_id == "test"
    assert view.probe_frame == "test_probe"
    assert view.position == pytest.approx((0.20, -0.01, 0.03))
    assert view.rotation_degrees == pytest.approx((0.0, 0.0, 90.0))
    assert view.channels[0].channel_id == "magnetic_field"
    assert view.channels[0].topic == "/sensors/bmm150_probe/magnetic_field"
    assert view.channels[0].source_kind == "ros_topic"


def test_delete_sensor_uses_existing_registry_delete_transport(registry):
    client, services = registry

    future = client.delete_sensor("test")

    assert future is not None
    request = services[client.DELETE_SENSOR_SERVICE].call_async.call_args.args[0]
    assert request.sensor_id == "test"


def test_create_sensor_rejects_incomplete_transform(registry):
    client, _ = registry

    with pytest.raises(ValueError, match="exactly three"):
        client.create_sensor(
            "test",
            "Test sensor",
            (0.20, 0.0),
            (0.0, 0.0, 0.0),
        )


def test_unavailable_registry_reports_creation_failure(registry):
    client, services = registry
    services[client.ADD_SENSOR_SERVICE].service_is_ready.return_value = False
    results = []
    client.creation_finished.connect(
        lambda success, message: results.append((success, message))
    )

    future = client.create_sensor(
        "test",
        "Test sensor",
        (0.20, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    )

    assert future is None
    assert results == [
        (False, "Sensor registry service is unavailable"),
    ]
