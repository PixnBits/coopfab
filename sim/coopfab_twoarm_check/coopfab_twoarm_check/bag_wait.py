# SPDX-License-Identifier: Apache-2.0
"""Wait for a rosbag2 recorder before a check moves, and before it stops.

The recorder log line ``Subscribed to topic '/name'`` is the subscription.
A check that only waits for ``/joint_states`` can finish, and stop the
recorder, while another requested topic is still undiscovered. Check S
lost ``/coopfab/print_status`` that way.

``expected_silent`` topics must be subscribed with the others, and must
not be required to carry a message. Check V records the functional-test
topics and asserts that the result count stays 0.

``/joint_states`` has one publisher per arm. One message is not a
span sample. ``wait_for_joint_arms`` stays open until each arm prefix
has been seen, and names the arm that never arrived.

``ros2 topic echo --once`` can exit before the type is known. That one
exit is not a missing message. ``EchoWatch`` restarts it with a bounded
backoff. After the recorder stops, message evidence is the count read
from footered mcap pieces, not the metadata ``message_count`` field.
"""

import os
import re
import shutil

_SUBSCRIBED = re.compile(r"Subscribed to topic '([^']+)'")

SUBSCRIBE_TIMEOUT_S = 30.0
MESSAGE_TIMEOUT_S = 30.0
# Two joint_state_broadcasters. A span bag needs one sample from each.
JOINT_SPAN_ARMS = ("left", "right")
ECHO_BACKOFF_START_S = 0.2
ECHO_BACKOFF_CAP_S = 2.0
CLI_ATTEMPTS = 5
_MCAP_FOOTER = b"\x89MCAP0\r\n"
_UNKNOWN_TYPE = "Could not determine the type for the passed topic"
_NOT_PUBLISHED = "does not appear to be published yet"


class BagWaitError(RuntimeError):
    """The recorder missed a topic. ``missing`` names every topic still outstanding."""

    def __init__(self, missing, reason, log_text=""):
        self.missing = tuple(missing)
        self.reason = reason
        names = ", ".join(self.missing) if self.missing else "(none)"
        if reason == "exited":
            text = f"bag recorder exited before subscribing to {names}"
        elif reason == "message":
            text = f"bag recorder has no message on {names}"
        elif reason == "exited-message":
            text = f"bag recorder exited before a message on {names}"
        elif reason == "closed":
            text = f"closed bag has no message on {names}"
        else:
            text = f"bag recorder did not subscribe to {names}"
        tail = (log_text or "").strip()
        if tail:
            text = f"{text}: {tail[-500:]}"
        super().__init__(text)


def recorder_command(argv):
    """Line-buffer the recorder so a subscription log is visible before the process exits."""
    command = list(argv)
    if shutil.which("stdbuf"):
        return ["stdbuf", "-oL", "-eL", *command]
    return command


def subscribed_topics(log_text):
    return set(_SUBSCRIBED.findall(log_text or ""))


def missing_subscriptions(log_text, topics):
    present = subscribed_topics(log_text)
    return [topic for topic in topics if topic not in present]


def topics_awaiting_message(counts, required, expected_silent=()):
    """Topics that still need one message. ``expected_silent`` is never waited on."""
    silent = set(expected_silent or ())
    counts = counts or {}
    waiting = []
    for topic in required:
        if topic in silent:
            continue
        try:
            count = int(counts.get(topic, 0) or 0)
        except (TypeError, ValueError):
            count = 0
        if count < 1:
            waiting.append(topic)
    return waiting


def wait_for_subscriptions(
    topics,
    read_log,
    *,
    now,
    sleep,
    poll_exited,
    timeout_s=SUBSCRIBE_TIMEOUT_S,
):
    """Block until every topic has a subscription line, or raise ``BagWaitError``."""
    topics = tuple(topics)
    deadline = now() + float(timeout_s)
    text = ""
    while True:
        text = read_log() or ""
        missing = missing_subscriptions(text, topics)
        if not missing:
            return text
        if poll_exited():
            raise BagWaitError(missing, "exited", text)
        if now() >= deadline:
            raise BagWaitError(missing, "subscribe", text)
        sleep(min(0.2, max(0.0, deadline - now())))


def wait_for_messages(
    required,
    read_counts,
    *,
    now,
    sleep,
    poll_exited,
    timeout_s=MESSAGE_TIMEOUT_S,
    expected_silent=(),
):
    """Block until each required topic has a count of at least 1.

    ``expected_silent`` topics are a stated exception: the check wants them
    subscribed and does not want a message.
    """
    required = tuple(required)
    deadline = now() + float(timeout_s)
    while True:
        counts = read_counts() or {}
        missing = topics_awaiting_message(counts, required, expected_silent)
        if not missing:
            return counts
        if poll_exited():
            raise BagWaitError(missing, "exited-message", "")
        if now() >= deadline:
            raise BagWaitError(missing, "message", "")
        sleep(min(0.2, max(0.0, deadline - now())))


def closed_mcap_segments(bag_dir, names):
    """Finished segment filenames. The highest index is still open.

    rosbag2 names each piece ``<directory>_<index>.mcap``. A bag written
    to ``follow_up_bag/`` is ``follow_up_bag_0.mcap``, not ``bag_0.mcap``.
    """
    prefix = os.path.basename(os.path.normpath(bag_dir or "")) + "_"
    numbered = []
    for name in names or ():
        if not (isinstance(name, str) and name.startswith(prefix) and name.endswith(".mcap")):
            continue
        stem = name[len(prefix):-5]
        if stem.isdigit():
            numbered.append((int(stem), name))
    numbered.sort()
    if len(numbered) < 2:
        return []
    return [name for _index, name in numbered[:-1]]


def missing_joint_arms(names, arms=JOINT_SPAN_ARMS):
    """Arm prefixes that have not appeared in any joint name."""
    seen = set()
    for name in names or ():
        if not isinstance(name, str):
            continue
        for arm in arms:
            if name.startswith(arm + "_"):
                seen.add(arm)
    return [arm for arm in arms if arm not in seen]


def _joint_arm_tokens(arms, topic="/joint_states"):
    return tuple(f"{topic} ({arm} arm)" for arm in arms)


def wait_for_joint_arms(
    read_names,
    *,
    now,
    sleep,
    poll_exited,
    timeout_s=MESSAGE_TIMEOUT_S,
    arms=JOINT_SPAN_ARMS,
    topic="/joint_states",
):
    """Block until ``read_names`` has seen every arm, or raise ``BagWaitError``.

    ``read_names`` returns joint names the recorder has already written.
    The node's own subscription is not that source: it can see both arms
    while the bag still holds only one publisher.
    """
    deadline = now() + float(timeout_s)
    while True:
        names = list(read_names() or [])
        missing_arms = missing_joint_arms(names, arms)
        if not missing_arms:
            return names
        missing = _joint_arm_tokens(missing_arms, topic)
        if poll_exited():
            raise BagWaitError(missing, "exited-message")
        if now() >= deadline:
            raise BagWaitError(missing, "message", "")
        sleep(min(0.2, max(0.0, deadline - now())))


def next_echo_backoff(previous):
    """Next delay after an unknown-type echo. The first delay is 0.2 s."""
    if previous <= 0:
        return ECHO_BACKOFF_START_S
    return min(ECHO_BACKOFF_CAP_S, previous * 2)


def echo_failure_is_transient(log_text):
    """True when echo exited because the topic type was not known yet."""
    text = log_text or ""
    return _UNKNOWN_TYPE in text or _NOT_PUBLISHED in text


class EchoWatch:
    """One ``ros2 topic echo --once`` attempt.

    Exit 0 is one message. An unknown type restarts after ``not_before``.
    Any other exit is not retried. A running process is left alone.
    """

    def __init__(self):
        self.backoff = 0.0
        self.not_before = 0.0
        self.seen = 0
        self.restarts = 0

    def observe(self, returncode, log_text, now):
        if self.seen:
            return "seen"
        if returncode is None:
            return "running"
        if returncode == 0:
            self.seen = 1
            return "seen"
        if not echo_failure_is_transient(log_text):
            return "failed"
        if now < self.not_before:
            return "wait"
        self.backoff = next_echo_backoff(self.backoff)
        self.not_before = now + self.backoff
        self.restarts += 1
        return "restart"


def run_retrying(run, sleep, *, attempts=CLI_ATTEMPTS):
    """Call ``run`` until exit 0 or ``attempts`` are spent.

    ``run`` returns ``(returncode, ...)``. The first call is immediate.
    Later calls wait with the echo backoff. The last result is returned
    either way, so a real failure is still visible.
    """
    delay = 0.0
    result = (1,)
    for _attempt in range(int(attempts)):
        if delay:
            sleep(delay)
        result = run()
        if result[0] == 0:
            return result
        delay = next_echo_backoff(delay)
    return result


def mcap_has_footer(path):
    """True when the file ends with the mcap magic footer."""
    try:
        with open(path, "rb") as handle:
            handle.seek(0, os.SEEK_END)
            if handle.tell() < 8:
                return False
            handle.seek(-8, os.SEEK_END)
            return handle.read(8) == _MCAP_FOOTER
    except OSError:
        return False


def footered_segment_names(bag_dir, names, has_footer):
    """Closed piece names after the recorder has exited.

    Includes the last index, and a single ``bag_0.mcap``, when
    ``has_footer`` says that file is closed. ``closed_mcap_segments``
    still hides the highest index while a recording is open.
    """
    prefix = os.path.basename(os.path.normpath(bag_dir or "")) + "_"
    numbered = []
    for name in names or ():
        if not (isinstance(name, str) and name.startswith(prefix) and name.endswith(".mcap")):
            continue
        stem = name[len(prefix):-5]
        if stem.isdigit() and has_footer(name):
            numbered.append((int(stem), name))
    numbered.sort()
    return [name for _index, name in numbered]


def sum_topic_counts(pieces):
    """Add per-topic counts from closed pieces. A missing piece adds nothing."""
    totals = {}
    for piece in pieces or ():
        if not isinstance(piece, dict):
            continue
        for topic, count in piece.items():
            if not isinstance(topic, str):
                continue
            try:
                value = int(count or 0)
            except (TypeError, ValueError):
                value = 0
            totals[topic] = totals.get(topic, 0) + value
    return totals


def require_recorded_messages(counts, required):
    """Raise ``BagWaitError`` naming every required topic whose count is 0."""
    counts = counts or {}
    missing = []
    for topic in required:
        try:
            value = int(counts.get(topic, 0) or 0)
        except (TypeError, ValueError):
            value = 0
        if value < 1:
            missing.append(topic)
    if missing:
        raise BagWaitError(missing, "closed")
    return counts


def _count_directory(bag_dir):
    """Count messages by reading the bag. The metadata count field is ignored."""
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    counts = {}
    while reader.has_next():
        topic, _data, _stamp = reader.read_next()
        counts[topic] = counts.get(topic, 0) + 1
    return counts


def count_closed_topics(bag_dir):
    """Messages per topic in footered pieces of ``bag_dir``.

    A piece without the mcap footer is still open and is not evidence.
    When every piece is closed, the messages are read from those files.
    """
    if not bag_dir or not os.path.isdir(bag_dir):
        return {}
    try:
        names = os.listdir(bag_dir)
    except OSError:
        return {}
    closed = footered_segment_names(
        bag_dir,
        names,
        lambda name: mcap_has_footer(os.path.join(bag_dir, name)),
    )
    if not closed:
        return {}
    prefixed = footered_segment_names(bag_dir, names, lambda _name: True)
    if prefixed != closed:
        return {}
    return _count_directory(bag_dir)
