"""Attachment reservations shared by inspection workflow fixtures."""

from types import SimpleNamespace

from fault_detector_spot.shared.geometry.models import PoseData


class FakeSensorAttachmentController:
    def __init__(self, sensor_id="hall_probe", attachment_revision=3):
        self.sensor_id = sensor_id
        self.attachment_revision = attachment_revision
        self.active_reservations = 0

    def require_motion_attachment(self):
        return SimpleNamespace(
            sensor_id=self.sensor_id,
            motion_sensor_id=self.sensor_id,
            attachment_revision=self.attachment_revision,
            hand_to_probe=lambda: PoseData.identity(),
        )

    def acquire_motion_attachment(self):
        controller = self
        attachment = self.require_motion_attachment()
        self.active_reservations += 1

        class Reservation:
            released = False

            def __init__(self):
                self.attachment = attachment

            def release(self):
                if self.released:
                    return False
                self.released = True
                controller.active_reservations -= 1
                return True

        return Reservation()

