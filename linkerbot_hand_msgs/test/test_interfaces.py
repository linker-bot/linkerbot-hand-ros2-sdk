from builtin_interfaces.msg import Time
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import Header

from linkerbot_hand_msgs.msg import (
    ForceSensorValue,
    HandCommandStatus,
    HandCommandStatusBatch,
    HandDeviceDescription,
    HandDeviceInfo,
    HandForceField,
    HandJointCommand,
    HandJointState,
    HandStallProtectionState,
    HandStateTelemetry,
    RawCommandSpec,
    SensorInfo,
)
from linkerbot_hand_msgs.srv import (
    ForceSetAngles,
    GetRawValues,
    GetStallProtection,
    Recover,
    SetRawValues,
    SubmitCommand,
)


def test_private_description_roundtrips_control_and_feedback_metadata():
    message = HandDeviceDescription(
        model="O6",
        angle_command_feedback=True,
        commands=[RawCommandSpec(semantic="speeds")],
    )
    assert (
        deserialize_message(serialize_message(message), HandDeviceDescription)
        == message
    )
    assert message.angle_command_feedback
    assert "identity" not in message.get_fields_and_field_types()
    assert "revision" not in message.get_fields_and_field_types()


def test_joint_command_requires_an_explicit_value_representation():
    command = HandJointCommand(
        client_id=17,
        user_sequence=7,
        publisher_stamp=Time(sec=12, nanosec=34),
        representation=HandJointCommand.REPRESENTATION_PERCENT,
        values=[100.0, 50.0],
    )

    assert command.representation == HandJointCommand.REPRESENTATION_PERCENT
    assert HandJointCommand.REPRESENTATION_RAW != command.representation
    assert command.client_id == 17
    assert command.user_sequence == 7
    assert command.publisher_stamp == Time(sec=12, nanosec=34)


def test_command_status_does_not_conflate_dispatch_with_acknowledgement():
    status = HandCommandStatus(
        client_id=17,
        user_sequence=7,
        publisher_stamp=Time(sec=12, nanosec=34),
        driver_received_stamp=Time(sec=12, nanosec=35),
        command_id=11,
        family="angle_target",
        stage=HandCommandStatus.STAGE_DISPATCHED,
        ack_support=HandCommandStatus.ACK_UNSUPPORTED,
        sent_frames=1,
    )

    assert status.stage == HandCommandStatus.STAGE_DISPATCHED
    assert status.stage != HandCommandStatus.STAGE_ACKNOWLEDGED
    assert status.ack_support == HandCommandStatus.ACK_UNSUPPORTED
    assert status.client_id == 17
    assert status.user_sequence == 7
    assert status.driver_received_stamp.nanosec == 35

    batch = HandCommandStatusBatch(statuses=[status])
    assert batch.statuses == [status]


def test_admin_services_return_structured_acceptance_and_errors():
    submit = SubmitCommand.Response(accepted=True, command_id=5)
    set_values = SetRawValues.Request(user_sequence=9, raw=[1.0, 2.0])
    recover = Recover.Response(success=False, error_code="timeout")

    assert submit.accepted and submit.command_id == 5
    assert set_values.user_sequence == 9
    assert recover.error_code == "timeout"


def test_force_set_angles_roundtrips_joint_representation_and_correlation():
    request = ForceSetAngles.Request(
        user_sequence=15,
        representation=ForceSetAngles.Request.REPRESENTATION_RAW,
        values=[float(i) for i in range(20)],
    )
    assert request.representation == HandJointCommand.REPRESENTATION_RAW
    assert request.REPRESENTATION_PERCENT == HandJointCommand.REPRESENTATION_PERCENT
    response = ForceSetAngles.Response(accepted=True, command_id=18)
    for message in (request, response):
        assert deserialize_message(serialize_message(message), type(message)) == message


def test_read_services_roundtrip_headers_and_raw_arrays_without_metadata():
    header = Header(stamp=Time(sec=7, nanosec=123))
    raw = GetRawValues.Response(success=True, header=header, raw=[1.0, 2.0])
    stall = GetStallProtection.Response(
        success=True, header=header, detection_times=[72.0], hold_currents=[255.0]
    )
    common = {"success", "header", "error_code", "message"}
    assert set(raw.get_fields_and_field_types()) == common | {"raw", "unit"}
    assert set(stall.get_fields_and_field_types()) == common | {
        "detection_times",
        "thresholds",
        "hold_currents",
        "detection_times_unit",
        "thresholds_unit",
        "hold_currents_unit",
    }
    for response in (raw, stall):
        assert (
            deserialize_message(serialize_message(response), type(response)) == response
        )
    assert not stall.thresholds


def test_private_description_tracks_temporarily_blocked_queries():
    message = HandDeviceDescription(tactile_state="undiscovered", enable=True)
    assert message.tactile_state == "undiscovered" and message.enable


def test_stall_snapshot_roundtrips_flat_values_without_public_sample_metadata():
    message = HandStallProtectionState(
        header=Header(stamp=Time(sec=0)),
        detection_times=[1.0],
        thresholds=[2.0],
        hold_currents=[3.0],
    )
    assert deserialize_message(serialize_message(message), type(message)) == message
    assert list(message.get_fields_and_field_types()) == [
        "header",
        "detection_times",
        "detection_times_unit",
        "thresholds",
        "thresholds_unit",
        "hold_currents",
        "hold_currents_unit",
    ]


def test_sensor_info_roundtrips_static_layout_separately_from_values():
    message = SensorInfo(
        sensor_name="thumb",
        sensor_type="TSSP_YC",
        rows=2,
        columns=3,
        layout=[0, 1, 0, 1, 0, 1],
        fields=["xyz"],
        units=["0.01N"],
    )
    assert deserialize_message(serialize_message(message), type(message)) == message
    assert "sensor_type" not in ForceSensorValue.get_fields_and_field_types()


def test_force_sensor_roundtrip_keeps_slots_and_zero():
    msg = HandForceField(sensors=[ForceSensorValue(), ForceSensorValue(raw=[0.0])])
    assert deserialize_message(serialize_message(msg), type(msg)) == msg


def test_migrated_message_fields_are_ordered():
    for cls in (HandJointState, HandStateTelemetry):
        assert list(cls.get_fields_and_field_types()) == ["header", "unit", "raw"]
        assert cls.get_fields_and_field_types()["unit"] == "string"
        msg = cls(raw=[0.0])
        assert msg.unit == ""
        assert deserialize_message(serialize_message(msg), cls) == msg
    assert not {"header", "meta"} & HandDeviceInfo.get_fields_and_field_types().keys()
    assert list(HandForceField.get_fields_and_field_types()) == [
        "header",
        "rows",
        "cols",
        "units",
        "layout",
        "fields",
        "sensors",
    ]
    assert list(ForceSensorValue.get_fields_and_field_types()) == ["raw"]
