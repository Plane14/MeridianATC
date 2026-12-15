"""The BeyondATC protocol bridge: parsing is defensive, labels verbatim,
the busy modes hide the actions exactly as the toolbar treats them."""

from meridianatc.integrations.beyondatc import (
    BeyondATCClient,
    command_for,
    parse_actions,
    parse_frame,
)


def test_parse_frame_splits_on_the_first_colon():
    msg = parse_frame("ATC: Beeline eight Kilo Alpha, taxi via Lima")
    assert msg.kind == "atc"
    assert "taxi via Lima" in msg.payload


def test_parse_frame_tolerates_the_missing_space():
    msg = parse_frame("Facility:Luxembourg Tower|118.100")
    assert msg is not None and msg.kind == "facility"


def test_parse_frame_never_throws_on_noise():
    assert parse_frame("") is None
    assert parse_frame("no colon at all") is None
    assert parse_frame(b"bytes-not-text") is None


def test_parse_frame_decodes_json_payloads():
    msg = parse_frame('CommsState: {"mode":"speaking","text":"ATC Transmitting"}')
    assert msg.json == {"mode": "speaking", "text": "ATC Transmitting"}


def test_parse_frame_repairs_the_trailing_comma_quirk():
    msg = parse_frame('Frequencies: [{"type":"Tower","frequency":"118.100",},]')
    assert isinstance(msg.json, list) and msg.json[0]["type"] == "Tower"


def test_parse_actions_uses_the_not_sign_separator():
    actions = parse_actions("Ready for departure¬Affirm¬Say again¬")
    assert actions == ["Ready for departure", "Affirm", "Say again"]


def test_parse_actions_falls_back_to_commas():
    actions = parse_actions("Affirm,Say again,")
    assert actions == ["Affirm", "Say again"]


def test_parse_actions_drops_the_phantom_empty_tail():
    assert "" not in parse_actions("Affirm¬")


def test_command_for_verbatim_label():
    assert command_for("Ready for departure") == "set_action: Ready for departure"


def _client():
    return BeyondATCClient(host="127.0.0.1")


def test_radio_free_only_in_ready_or_traffic():
    client = _client()
    for busy in ("queued", "awaiting", "speaking", "request", "processing"):
        client.comms_mode = busy
        assert not client.radio_free, busy
    client.comms_mode = "traffic"
    assert client.radio_free


def test_action_available_matches_case_insensitive_fragment():
    client = _client()
    client.actions = ["Ready for departure", "Affirm"]
    assert client.action_available("ready for") == "Ready for departure"
    assert client.action_available("AFFIRM") == "Affirm"
    assert client.action_available("pushback") is None


def test_info_flattens_the_breaks():
    client = _client()
    client.info_boxes = [{"title": "Taxi to Runway", "info": "06<br>via Lima, Bravo"}]
    assert client.info("taxi to") == "06 via Lima, Bravo"
    assert client.info("sid") is None


def test_receive_updates_state_and_wipes():
    client = _client()
    client._receive("Actions: Affirm¬")
    client._receive('CommsState: {"mode":"ready"}')
    client._receive('InfoBoxes: [{"title":"SID","info":"EVX4D"}]')
    assert client.actions == ["Affirm"]
    assert client.info("sid") == "EVX4D"
    client._receive("Wipe:")
    assert client.actions == [] and client.info_boxes == []


def test_receive_ignores_malformed_frames_silently():
    client = _client()
    client._receive("not a frame at all")
    client._receive('CommsState: {broken json')
    assert client.comms_mode == "ready"


def test_send_returns_false_when_disconnected():
    client = _client()
    assert client.send("ping") is False
    assert client.say_action("Affirm") is False
