from linkerbot_hand_gui.wire import to_wire


def test_wire_uint64_precision_and_unknown_values():
    class Message:
        sequence = 2**64 - 1
        raw = (float("nan"), 0.0, float("inf"))

        @staticmethod
        def get_fields_and_field_types():
            return {"sequence": "uint64", "raw": "sequence<double>"}

    assert to_wire(Message()) == {
        "sequence": "18446744073709551615",
        "raw": [None, 0.0, None],
    }
