# SPDX-License-Identifier: Apache-2.0
"""Wait for a rosbag2 recorder before a check moves, and before it stops.

The recorder log line ``Subscribed to topic '/name'`` is the subscription.
A check that only waits for ``/joint_states`` can finish, and stop the
recorder, while another requested topic is still undiscovered. Check S
lost ``/coopfab/print_status`` that way.

``expected_silent`` topics must be subscribed with the others, and must
not be required to carry a message. Check V records the functional-test
topics and asserts that the result count stays 0.
"""

import re
import shutil

_SUBSCRIBED = re.compile(r"Subscribed to topic '([^']+)'")

SUBSCRIBE_TIMEOUT_S = 30.0
MESSAGE_TIMEOUT_S = 30.0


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
