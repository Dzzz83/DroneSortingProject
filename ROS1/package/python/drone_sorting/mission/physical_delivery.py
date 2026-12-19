"""Physical delivery safeguards with explicit event times and no transport dependencies.

The ROS adapter serializes calls with action publication. Guidance alone owns
mission phases and latches the first failure returned by these rules.
"""
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class CourseFeedback:
    reset_sequence: int
    package_attached: Optional[bool]
    delivered: Optional[bool]
    collision_observed: bool

    @classmethod
    def decode(cls, data, *, require_confirmation):
        sequence = data['reset_sequence']
        if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
            raise ValueError('invalid reset sequence')
        if require_confirmation and any(type(data.get(field)) is not bool
                for field in ('package_attached', 'delivered', 'collision_observed')):
            raise ValueError('invalid physical feedback')
        attached = data.get('package_attached')
        delivered = data.get('delivered')
        return cls(sequence, attached if type(attached) is bool else None,
                   delivered if type(delivered) is bool else None,
                   data.get('collision_observed') is True)


@dataclass(frozen=True)
class DeliveryPhase:
    stage: str
    pickup_phase: str
    dropoff_phase: str
    pickup_timeout: float
    drop_timeout: float


class PhysicalDelivery:
    def __init__(self):
        self.course_run_number = None
        self.package_attached = False
        self.package_received_time = None
        self.course_received_time = None
        self.collision_observed = False
        self.delivered = False
        self.delivery_confirmed = False
        self.mission_started = False
        self.startup_ready_since = None
        self.mission_course_run_number = None
        self.rejected_course_run_number = None
        self.pickup_request_time = None
        self.pickup_acknowledged_time = None
        self.drop_request_time = None

    def invalidate_feedback(self):
        self.course_received_time = None
        self.startup_ready_since = None
        self.delivery_confirmed = False
        return 'course_feedback_unavailable' if self.mission_started else None

    def receive_course(self, feedback, now, phase, *, require_confirmation):
        previous = self.course_run_number
        sequence = feedback.reset_sequence
        self.course_run_number = sequence
        self.course_received_time = now
        if require_confirmation:
            if previous != sequence:
                self.collision_observed = False
            self.collision_observed |= feedback.collision_observed
            self.delivered = feedback.delivered
            if not self.mission_started and (
                    feedback.package_attached or self.delivered or self.collision_observed):
                self.rejected_course_run_number = sequence
            # Ordered callbacks, rather than strictly increasing ROS time, prove
            # that feedback followed release even within the same clock tick.
            self.delivery_confirmed = (
                self.drop_request_time is not None and now >= self.drop_request_time
                and sequence == self.mission_course_run_number
                and not feedback.package_attached and self.delivered)
        changed = previous is not None and previous != sequence
        if changed:
            self.startup_ready_since = None
        self.package_attached = feedback.package_attached is True
        self.package_received_time = now if feedback.package_attached is not None else None
        if changed and (not require_confirmation or self.mission_started):
            return 'course_reset_during_mission'
        if require_confirmation and self.mission_started:
            if self.collision_observed:
                return 'contact_detected'
            if self.requires_attachment(phase) and not self.package_attached:
                return 'attached_package_feedback_unavailable'
        return None

    def accept_status(self, status, now, phase):
        """Defer pickup acknowledgement until physical attachment; allow valid drop ack."""
        if (not self.mission_started or self.course_received_time is None
                or not 0 <= now-self.course_received_time <= .5
                or self.course_run_number != self.mission_course_run_number):
            return False
        if (status == 'PICKUP_DONE' and phase.stage == 'PICKUP'
                and phase.pickup_phase == 'WAIT_FOR_PICKUP'
                and self.pickup_request_time is not None
                and 0 <= now-self.pickup_request_time <= phase.pickup_timeout):
            if self.pickup_acknowledged_time is None:
                self.pickup_acknowledged_time = now
            return False
        return (status == 'DROP_DONE' and phase.stage == 'DROPOFF'
                and phase.dropoff_phase == 'WAIT_FOR_DROP'
                and self.drop_request_time is not None
                and 0 <= now-self.drop_request_time <= phase.drop_timeout)

    def action_published(self, action, now):
        if action == 'PICKUP':
            self.pickup_request_time = now
        elif action == 'DROP':
            self.drop_request_time = now
            self.delivery_confirmed = False

    def startup_reason(self, now, position_received_time, position_timeout):
        if self.mission_started:
            return None
        fresh_position = (position_received_time is not None
                          and 0 <= now-position_received_time <= position_timeout)
        if not self.fresh_course(now) or not fresh_position:
            reason = 'awaiting_fresh_position_and_course'
        elif (self.package_attached or self.delivered or self.collision_observed
              or self.course_run_number == self.rejected_course_run_number):
            self.rejected_course_run_number = self.course_run_number
            reason = 'physical_reset_required'
        else:
            reason = None
        if reason:
            self.startup_ready_since = None
        else:
            if self.startup_ready_since is None:
                self.startup_ready_since = now
            if now-self.startup_ready_since < 1.0:
                reason = 'awaiting_stable_startup_feedback'
        if reason is None:
            self.mission_started = True
            self.mission_course_run_number = self.course_run_number
        return reason

    def fresh_course(self, now):
        return self.course_received_time is not None and 0 <= now-self.course_received_time <= .5

    def feedback_failure(self, now):
        if not self.fresh_course(now):
            return 'course_feedback_unavailable'
        if self.course_run_number != self.mission_course_run_number:
            return 'course_reset_during_mission'
        if self.collision_observed:
            return 'contact_detected'
        return None

    def pickup_decision(self, now, phase):
        if (phase.stage == 'PICKUP' and phase.pickup_phase == 'WAIT_FOR_PICKUP'
                and self.pickup_acknowledged_time is not None):
            if (self.pickup_request_time is None
                    or not 0 <= now-self.pickup_request_time <= phase.pickup_timeout):
                return 'pickup_attachment_timeout', False
            return None, self.package_attached
        return None, False

    def requires_attachment(self, phase):
        """Release ends this requirement; lowering still carries a load."""
        return ((phase.stage == 'PICKUP' and phase.pickup_phase in ('LIFT', 'VERIFIED'))
                or phase.stage == 'TRAVEL_TO_DROPOFF'
                or (phase.stage == 'DROPOFF' and self.drop_request_time is None))
